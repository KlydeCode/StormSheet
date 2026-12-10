//! Test helpers shared by the device and circuit tests.

pub(crate) use crate::devices::{BJT_IS, BUCK_DROP, BUCK_ROUT, CRY_C1, GOUT, MOTOR_B, ZENER_IBV};
pub(crate) use crate::{Simulator, implicit_ground};
pub(crate) use circuit::*;
pub(crate) use library::{parse_spice_models, parts};

/// Build a circuit from (kind, net names per pin). Pins go straight up (or down) to a
/// per-net bus so unrelated pins never touch. Net "0" must be used with a Ground part.
pub(crate) fn ckt(parts: &[(Kind, &[&str])]) -> Circuit {
    let mut c = Circuit::default();
    let mut nets: Vec<&str> = vec![];
    let mut ups: Vec<Vec<i32>> = vec![]; // x of pins going up, per net
    let mut downs: Vec<Vec<i32>> = vec![];
    for (i, (k, names)) in parts.iter().enumerate() {
        let comp = Component { kind: k.clone(), pos: (200 * i as i32, 0), rot: 0, label: String::new(), part: None, rating: Default::default(), ref_at: None, value_at: None };
        for (j, (p, name)) in comp.pins().into_iter().zip(names.iter()).enumerate() {
            let ni = nets.iter().position(|n| n == name).unwrap_or_else(|| {
                nets.push(name);
                ups.push(vec![]);
                downs.push(vec![]);
                nets.len() - 1
            });
            let (ybus, list) = if p.1 <= 0 { (-100 - 10 * ni as i32, &mut ups[ni]) } else { (100 + 10 * ni as i32, &mut downs[ni]) };
            // Stub sideways to a column of its own, then up/down to the bus.
            let xc = p.0 + (p.0 - comp.pos.0).signum() * (10 + 2 * j as i32);
            if xc != p.0 {
                c.wires.push(Wire { a: p, b: (xc, p.1) });
            }
            c.wires.push(Wire { a: (xc, p.1), b: (xc, ybus) });
            list.push(xc);
        }
        c.components.push(comp);
    }
    for ni in 0..nets.len() {
        let xl = -5000 - 10 * ni as i32;
        let (yu, yd) = (-100 - 10 * ni as i32, 100 + 10 * ni as i32);
        c.wires.push(Wire { a: (xl, yu), b: (xl, yd) });
        for (list, y) in [(&ups[ni], yu), (&downs[ni], yd)] {
            if let Some(&mx) = list.iter().max() {
                c.wires.push(Wire { a: (xl, y), b: (mx, y) });
            }
        }
    }
    c
}
pub(crate) fn dc(v: f64) -> Kind {
    Kind::VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: v, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
}
pub(crate) fn res(r: f64) -> Kind {
    Kind::Resistor { ohms: r }
}
pub(crate) fn cap(f: f64) -> Kind {
    Kind::Capacitor { farads: f }
}
pub(crate) fn part(name: &str) -> Kind {
    parts().iter().find(|p| p.name == name).unwrap_or_else(|| panic!("{name}")).kind.clone()
}
/// Sine of peak `vpk`.
pub(crate) fn sine(vpk: f64, freq: f64) -> Kind {
    Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0 * vpk, offset: 0.0, freq, duty: 0.5, phase_deg: 0.0 }
}
/// Sine of RMS value `rms`.
pub(crate) fn sine_rms(rms: f64, freq: f64) -> Kind {
    Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0 * rms * std::f64::consts::SQRT_2, offset: 0.0, freq, duty: 0.5, phase_deg: 0.0 }
}
pub(crate) fn run(s: &mut Simulator, dt: f64, n: usize) {
    for _ in 0..n {
        s.step(dt).unwrap();
    }
}
/// Calls of `dt` up to time `t`, the last one shortened to land on it.
pub(crate) fn run_to(s: &mut Simulator, t: f64, dt: f64) {
    while s.time() < t * (1.0 - 1e-12) {
        s.step(dt.min(t - s.time())).unwrap();
    }
}
pub(crate) fn close(x: f64, want: f64, tol: f64) -> bool {
    (x - want).abs() <= tol * want.abs()
}
/// Root of `f` in [lo, hi] (f changes sign there).
pub(crate) fn bisect(mut lo: f64, mut hi: f64, f: impl Fn(f64) -> f64) -> f64 {
    let up = f(hi) > f(lo);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if (f(mid) > 0.0) == up { hi = mid } else { lo = mid }
    }
    0.5 * (lo + hi)
}
pub(crate) fn with_kind(c: &Circuit, i: usize, k: Kind) -> Circuit {
    let mut c2 = c.clone();
    c2.components[i].kind = k;
    c2
}
pub(crate) fn sums_to_zero(s: &Simulator, c: &Circuit) {
    for (i, comp) in c.components.iter().enumerate() {
        let sum: f64 = (0..comp.kind.pin_offsets().len()).map(|p| s.pin_current(i, p)).sum();
        let big = (0..comp.kind.pin_offsets().len()).map(|p| s.pin_current(i, p).abs()).fold(1e-3, f64::max);
        assert!(sum.abs() < 1e-9 * big, "{:?}: pin currents sum to {sum}", comp.kind);
    }
}
pub(crate) fn rail(wave: Waveform, vpp: f64, offset: f64, freq: f64) -> Kind {
    Kind::Rail { wave, vpp, offset, freq, duty: 0.5, phase_deg: 0.0 }
}
pub(crate) fn motor(load: f64) -> Kind {
    Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load }
}
pub(crate) fn astable() -> Circuit {
    ckt(&[
        (dc(5.0), &["vcc", "0"]),
        (res(1e3), &["vcc", "dis"]),
        (res(1e4), &["dis", "thr"]),
        (Kind::Capacitor { farads: 1e-8 }, &["thr", "0"]),
        (Kind::Timer555, &["0", "thr", "out", "vcc", "ctl", "thr", "dis", "vcc"]),
        (Kind::Ground, &["0"]),
    ])
}
pub(crate) fn bridge_rc() -> Circuit {
    let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
    ckt(&[(sine, &["a", "b"]), (Kind::Bridge, &["a", "b", "p", "0"]), (Kind::Capacitor { farads: 1e-6 }, &["p", "0"]), (res(1e4), &["p", "0"]), (Kind::Ground, &["0"])])
}
