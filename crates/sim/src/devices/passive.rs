//! Passive parts: resistors (lamp, buzzer, speaker, LDR, thermistor), switches, fuse, potentiometer,
//! capacitors (electrolytic with ESR), inductor, crystal, varistor.

use super::{Comp, Pins, contact, jn, unring};
use crate::engine::{Mna, junc, volt};

pub(crate) const CRY_C1: f64 = 1e-14; // crystal motional capacitance
const CRY_CP: f64 = 5e-12; // crystal shunt capacitance
/// Fuse melting model: heat θ = (I/In)² low-passed over FUSE_TAU, melts at FUSE_THETA, so it holds
/// forever under 1.8·In and is adiabatic (I²t) far above: 10·In melts in 0.033·τ, i.e. ~10 ms for
/// a fast "F" fuse and ~100 ms for a slow-blow "T" one (IEC 60127 curves).
const FUSE_THETA: f64 = 3.24;
const FUSE_TAU_F: f64 = 0.3;
const FUSE_TAU_T: f64 = 3.0;
const VAR_ALPHA: f64 = 30.0; // varistor nonlinearity: I ∝ V^α around its 1 mA voltage

use circuit::Kind;

/// Resistance of the purely resistive two-pin kinds.
fn resistance(k: &Kind, blown: bool) -> Option<f64> {
    Some(match k {
        Kind::Resistor { ohms } | Kind::Lamp { ohms, .. } | Kind::Buzzer { ohms } | Kind::Speaker { ohms } => ohms.max(1e-6),
        Kind::Fuse { .. } => if blown { 1e9 } else { 1e-2 },
        Kind::Ldr { r_dark, r_light, light } => {
            let l = light.clamp(0.0, 1.0);
            ((1.0 - l) * r_dark.ln() + l * r_light.ln()).exp()
        }
        Kind::Thermistor { r25, beta, temp_c } => r25 * (beta * (1.0 / (temp_c + 273.15) - 1.0 / 298.15)).exp(),
        Kind::Switch { closed: c } | Kind::PushButton { pressed: c } => {
            if *c { 1e-3 } else { 1e9 }
        }
        _ => return None,
    })
}

/// Series resistance of a capacitor (the electrolytic's ESR), 0 for any other kind.
fn esr(k: &Kind) -> f64 {
    if let Kind::Electrolytic { esr, .. } = k { esr.max(0.0) } else { 0.0 }
}

/// Varistor as two antiparallel junctions: (is, vt) with 1 mA at `volts`, ×e every volts/α.
fn varistor(volts: f64) -> (f64, f64) {
    (1e-3 * (-VAR_ALPHA).exp(), volts.abs().max(1.0) / VAR_ALPHA)
}

pub(super) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins, x: &[f64]) -> bool {
    if let Some(r) = resistance(&c.kind, c.q) {
        m.g(n[0], n[1], 1.0 / r);
        return false;
    }
    let mut limited = false;
    match &c.kind {
        Kind::Potentiometer { ohms, pos } => {
            m.g(n[0], n[2], 1.0 / (ohms * pos).max(1e-3));
            m.g(n[1], n[2], 1.0 / (ohms * (1.0 - pos)).max(1e-3));
        }
        Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } => {
            m.g(n[0], n[1], c.g);
            m.src(n[0], n[1], c.ih);
        }
        Kind::Crystal { .. } => {
            m.g(n[0], n[1], c.g + c.s[3]);
            m.src(n[0], n[1], c.ih + c.s[4]);
        }
        Kind::Varistor { volts } => {
            let (is, vt) = varistor(*volts);
            limited |= jn(m, c.nd[0], c.nd[1], x, &mut c.vl[0], is, vt);
            limited |= jn(m, c.nd[1], c.nd[0], x, &mut c.vl[1], is, vt);
        }
        Kind::SwitchSpdt { to_b } => {
            m.g(n[0], n[1], contact(!*to_b));
            m.g(n[0], n[2], contact(*to_b));
        }
        _ => {}
    }
    limited
}

pub(super) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    let v = |k: usize| volt(x, c.nd[k]);
    if let Kind::Fuse { .. } = c.kind {
        (out[0], out[1]) = (c.i, -c.i);
        return;
    }
    if let Some(r) = resistance(&c.kind, c.q) {
        let i = (v(0) - v(1)) / r;
        (out[0], out[1]) = (i, -i);
        return;
    }
    match &c.kind {
        Kind::Potentiometer { ohms, pos } => {
            let ia = (v(0) - v(2)) / (ohms * pos).max(1e-3);
            let ib = (v(1) - v(2)) / (ohms * (1.0 - pos)).max(1e-3);
            out.copy_from_slice(&[ia, ib, -(ia + ib)]);
        }
        Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } => (out[0], out[1]) = (c.i, -c.i),
        Kind::Crystal { .. } => {
            let i = c.i + c.s[2];
            (out[0], out[1]) = (i, -i);
        }
        Kind::Varistor { volts } => {
            let (is, vt) = varistor(*volts);
            let u = v(0) - v(1);
            let i = junc(u, is, vt, 1.0).0 - junc(-u, is, vt, 1.0).0;
            (out[0], out[1]) = (i, -i);
        }
        Kind::SwitchSpdt { to_b } => {
            let (ia, ib) = ((v(0) - v(1)) * contact(!*to_b), (v(0) - v(2)) * contact(*to_b));
            out.copy_from_slice(&[ia + ib, -ia, -ib]);
        }
        _ => {}
    }
}

/// Companion of an inductance `l` (also a transformer's magnetizing inductance).
pub(super) fn inductor_companion(c: &mut Comp, l: f64, h: f64, be: bool) {
    c.g = if be { h / l } else { h / (2.0 * l) };
    c.ih = if be { c.i } else { c.i + c.g * c.v };
}

/// State of an inductance after a solved step.
pub(super) fn inductor_commit(c: &mut Comp, x: &[f64], be: bool) {
    let v0 = c.v;
    c.v = volt(x, c.nd[0]) - volt(x, c.nd[1]);
    c.i = c.g * c.v + c.ih;
    unring(&mut c.v, v0, &mut c.ring, !be);
}

pub(super) fn companion(c: &mut Comp, h: f64, be: bool) {
    match c.kind {
        Kind::Capacitor { farads } | Kind::Electrolytic { farads, .. } => {
            let g = if be { farads / h } else { 2.0 * farads / h };
            let ih = if be { -g * c.v } else { -(g * c.v + c.i) };
            // ESR in series: i = g·(v − esr·i) + ih.
            let d = 1.0 + g * esr(&c.kind);
            (c.g, c.ih) = (g / d, ih / d);
        }
        Kind::Inductor { henries: l } => inductor_companion(c, l, h, be),
        Kind::Crystal { freq, q } => {
            let w0 = std::f64::consts::TAU * freq;
            let l = 1.0 / (w0 * w0 * CRY_C1);
            let r = w0 * l / q;
            let gl = if be { h / l } else { h / (2.0 * l) };
            let ihl = if be { c.i } else { c.i + gl * c.v };
            let gc = if be { CRY_C1 / h } else { 2.0 * CRY_C1 / h };
            let ihc = if be { -gc * c.s[0] } else { -(gc * c.s[0] + c.i) };
            let (rl, rc) = (1.0 / gl, 1.0 / gc);
            let (el, ec) = (-ihl * rl, -ihc * rc);
            let rt = r + rl + rc;
            (c.g, c.ih) = (1.0 / rt, -(el + ec) / rt);
            (c.s[5], c.s[6], c.s[7], c.s[8]) = (rl, el, rc, ec);
            let gp = if be { CRY_CP / h } else { 2.0 * CRY_CP / h };
            c.s[3] = gp;
            c.s[4] = if be { -gp * c.s[1] } else { -(gp * c.s[1] + c.s[2]) };
        }
        _ => {}
    }
}

/// Returns true if a fuse blew.
pub(super) fn commit(c: &mut Comp, x: &[f64], h: f64, be: bool) -> bool {
    let vt = || volt(x, c.nd[0]) - volt(x, c.nd[1]);
    match c.kind {
        Kind::Capacitor { .. } | Kind::Electrolytic { .. } => {
            let i0 = c.i;
            let v = vt();
            c.i = c.g * v + c.ih;
            c.v = v - esr(&c.kind) * c.i;
            unring(&mut c.i, i0, &mut c.ring, !be);
        }
        Kind::Inductor { .. } => inductor_commit(c, x, be),
        Kind::Crystal { .. } => {
            let v = vt();
            c.i = c.g * v + c.ih;
            c.v = c.s[5] * c.i + c.s[6];
            c.s[0] = c.s[7] * c.i + c.s[8];
            c.s[2] = c.s[3] * v + c.s[4];
            c.s[1] = v;
        }
        Kind::Fuse { amps, slow } => {
            if let Some(r) = resistance(&c.kind, c.q) {
                c.i = vt() / r; // with the state this step was solved with, before it may blow
                let heat = (c.i / amps.max(1e-9)).powi(2);
                let tau = if slow { FUSE_TAU_T } else { FUSE_TAU_F };
                c.s[0] += (heat - c.s[0]) * -(-h / tau).exp_m1();
                if !c.q && c.s[0] >= FUSE_THETA {
                    c.q = true;
                    return true;
                }
            }
        }
        _ => {}
    }
    false
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn divider() {
        let c = ckt(&[(dc(10.0), &["a", "0"]), (res(1e3), &["a", "b"]), (res(3e3), &["b", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(2, 0) - 7.5).abs() < 1e-6);
        assert!((s.pin_voltage(1, 0) - 10.0).abs() < 1e-6);
    }

    #[test]
    fn rc_charge() {
        let c = ckt(&[(dc(1.0), &["a", "0"]), (res(1e3), &["a", "b"]), (Kind::Capacitor { farads: 1e-6 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        run(&mut s, 1e-5, 100);
        let want = 1.0 - (-1.0f64).exp();
        assert!((s.pin_voltage(2, 0) - want).abs() / want < 0.02, "{}", s.pin_voltage(2, 0));
    }

    #[test]
    fn rl_rise() {
        let c = ckt(&[(dc(1.0), &["a", "0"]), (res(100.0), &["a", "b"]), (Kind::Inductor { henries: 0.1 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        run(&mut s, 1e-5, 100); // t = tau = 1 ms
        let want = 0.01 * (1.0 - (-1.0f64).exp());
        assert!((s.pin_current(2, 0) - want).abs() / want < 0.02, "{}", s.pin_current(2, 0));
    }

    #[test]
    fn lc_frequency() {
        let c = ckt(&[(dc(1.0), &["a", "0"]), (Kind::Inductor { henries: 1e-3 }, &["a", "b"]), (Kind::Capacitor { farads: 1e-6 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        let t_ideal = std::f64::consts::TAU * (1e-3f64 * 1e-6).sqrt();
        let (mut best, mut tbest) = (0.0, 0.0);
        while s.time() < t_ideal {
            s.step(2e-7).unwrap();
            if s.pin_voltage(2, 0) > best {
                (best, tbest) = (s.pin_voltage(2, 0), s.time());
            }
        }
        assert!((2.0 * tbest - t_ideal).abs() / t_ideal < 0.02, "period {}", 2.0 * tbest);
        assert!((best - 2.0).abs() < 0.05, "peak {best}");
    }

    #[test]
    fn switch_keeps_capacitor_voltage() {
        let sw = |closed| Kind::Switch { closed };
        let c = ckt(&[(dc(5.0), &["a", "0"]), (sw(true), &["a", "b"]), (res(1e3), &["b", "c"]), (Kind::Capacitor { farads: 1e-6 }, &["c", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 100);
        let v = s.pin_voltage(3, 0);
        assert!(v > 4.9);
        let mut c2 = c.clone();
        c2.components[1].kind = sw(false);
        s.update_params(&c2);
        run(&mut s, 1e-4, 100);
        assert!((s.pin_voltage(3, 0) - v).abs() < 0.05, "{}", s.pin_voltage(3, 0));
    }

    #[test]
    fn fuse_blows_and_latches() {
        let fuse = Kind::Fuse { amps: 1.0, slow: false };
        let c = ckt(&[(dc(10.0), &["a", "0"]), (fuse.clone(), &["a", "b"]), (res(100.0), &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 50);
        assert_eq!(s.state(1), 0.0, "0.1 A is fine");
        assert!(s.pin_voltage(2, 0) > 9.9);
        // 10 A: a fast fuse melts in ~10 ms.
        let c2 = with_kind(&c, 2, res(1.0));
        s.update_params(&c2);
        run(&mut s, 1e-4, 50);
        assert_eq!(s.state(1), 0.0, "5 ms is not enough");
        run(&mut s, 1e-4, 100);
        assert_eq!(s.state(1), 1.0);
        assert!(s.pin_voltage(2, 0) < 1e-3, "{}", s.pin_voltage(2, 0));
        s.update_params(&with_kind(&c, 2, res(100.0)));
        run(&mut s, 1e-4, 10);
        assert_eq!(s.state(1), 1.0, "latched");
        assert_eq!(Simulator::new(&c).unwrap().state(1), 0.0, "new simulator = new fuse");
    }

    #[test]
    fn fuse_current_matches_its_circuit_on_the_step_it_blows() {
        // Series loop source -> fuse -> 1 Ω: the fuse reports the current the step was solved with.
        let c = ckt(&[(dc(10.0), &["a", "0"]), (Kind::Fuse { amps: 1.0, slow: false }, &["a", "b"]), (res(1.0), &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        for _ in 0..300 {
            s.step(1e-4).unwrap();
            let (fuse, load) = (s.pin_current(1, 0), s.pin_current(2, 0));
            assert!((fuse - load).abs() <= 1e-6 * load.abs().max(1e-6), "fuse {fuse} vs load {load} (blown: {})", s.state(1));
        }
        assert_eq!(s.state(1), 1.0);
    }

    #[test]
    fn crystal_series_resonance() {
        let (f0, q) = (1e6, 200.0);
        let sweep = |fr: f64| {
            let src = Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0, offset: 0.0, freq: fr, duty: 0.5, phase_deg: 0.0 };
            let c = ckt(&[(src, &["a", "0"]), (res(10.0), &["a", "b"]), (Kind::Crystal { freq: f0, q }, &["b", "0"]), (Kind::Ground, &["0"])]);
            let mut s = Simulator::new(&c).unwrap();
            let dt = 1.0 / (fr * 20.0);
            // In-phase conductance <v·i>/<v²> over whole periods: the shunt capacitance drops out.
            let (mut vi, mut vv) = (0.0, 0.0);
            for k in 0..600 * 20 {
                s.step(dt).unwrap();
                if k >= 400 * 20 {
                    let v = s.pin_voltage(2, 0);
                    vi += v * s.pin_current(2, 0);
                    vv += v * v;
                }
            }
            vi / vv
        };
        let (mut best, mut bf) = (0.0, 0.0);
        for k in -10..=10 {
            let fr = f0 * (1.0 + k as f64 * 0.002);
            let a = sweep(fr);
            if a > best {
                (best, bf) = (a, fr);
            }
        }
        assert!((bf - f0).abs() / f0 < 0.01, "peak at {bf}");
        assert!(best > 20.0 * sweep(f0 * 1.05), "resonance is sharp: {best}");
        assert!((best - 1.0 / (1.0 / (std::f64::consts::TAU * f0 * CRY_C1 * q) + 10.0)).abs() < 0.2 * best, "peak conductance {best}");
    }

    #[test]
    fn ldr_thermistor_buzzer_speaker_values() {
        let ohms = |k: Kind| {
            let c = ckt(&[(dc(1.0), &["a", "0"]), (k, &["a", "0"]), (Kind::Ground, &["0"])]);
            1.0 / Simulator::new(&c).unwrap().pin_current(1, 0)
        };
        let ldr = |light| Kind::Ldr { r_dark: 1e6, r_light: 100.0, light };
        assert!((ohms(ldr(0.0)) - 1e6).abs() < 1.0);
        assert!((ohms(ldr(1.0)) - 100.0).abs() < 1e-3);
        assert!((ohms(ldr(0.5)) - 1e4).abs() < 1.0);
        let ntc = |temp_c| Kind::Thermistor { r25: 1e4, beta: 3950.0, temp_c };
        assert!((ohms(ntc(25.0)) - 1e4).abs() < 1e-3);
        assert!(ohms(ntc(50.0)) < 4.2e3 && ohms(ntc(0.0)) > 3e4);
        assert!((ohms(Kind::Buzzer { ohms: 100.0 }) - 100.0).abs() < 1e-6);
        assert!((ohms(Kind::Speaker { ohms: 8.0 }) - 8.0).abs() < 1e-6);
        // Slider changes are picked up by update_params.
        let c = ckt(&[(dc(1.0), &["a", "0"]), (ldr(0.0), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        s.update_params(&with_kind(&c, 1, ldr(1.0)));
        s.step(1e-6).unwrap();
        assert!((s.pin_current(1, 0) - 0.01).abs() < 1e-6);
    }

    #[test]
    fn net_labels_join_nets_and_electrolytic_charges() {
        let lbl = |n: &str| Kind::NetLabel { name: n.into(), dir: Default::default() };
        let c = ckt(&[(dc(10.0), &["a", "0"]), (res(1e3), &["a", "b1"]), (lbl("X"), &["b1"]), (lbl("X"), &["b2"]), (res(1e3), &["b2", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        assert!((s.pin_voltage(1, 1) - 5.0).abs() < 1e-3 && (s.pin_voltage(4, 0) - 5.0).abs() < 1e-3);
        let c = ckt(&[(dc(1.0), &["a", "0"]), (res(1e3), &["a", "b"]), (Kind::Electrolytic { farads: 1e-6, esr: 0.0 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        run(&mut s, 1e-5, 100);
        assert!((s.pin_voltage(2, 0) - 0.632).abs() < 0.02);
    }

    #[test]
    fn mains_preset_into_100w_lamp() {
        let mains = Kind::catalog().into_iter().find(|k| k.name() == "AC Mains").unwrap();
        let c = ckt(&[(mains, &["l", "0"]), (Kind::Lamp { ohms: 529.0, watts: 100.0 }, &["l", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        let mut e = 0.0;
        for _ in 0..1000 {
            s.step(2e-5).unwrap();
            e += s.pin_voltage(1, 0) * s.pin_current(1, 0) * 2e-5;
        }
        assert!((e / 0.02 - 100.0).abs() < 0.5, "{} W", e / 0.02);
    }

    #[test]
    fn varistor_iv_curve() {
        let v_at = |amps: f64| {
            let c = ckt(&[(Kind::CurrentSource { amps }, &["a", "0"]), (part("S14K275"), &["a", "0"]), (Kind::Ground, &["0"])]);
            Simulator::new(&c).unwrap().pin_voltage(1, 0)
        };
        // Within Newton's reltol (1e-4 of the node voltage).
        let close = |v: f64, want: f64| (v - want).abs() < 1e-4 * want.abs();
        assert!(close(v_at(1e-3), 430.0), "{}", v_at(1e-3));
        assert!(close(v_at(-1e-3), -430.0), "symmetric");
        // 10 A: α = 30 ⇒ V = 430·(1 + ln(1e4)/30).
        assert!(close(v_at(10.0), 430.0 * (1.0 + 1e4f64.ln() / 30.0)), "{}", v_at(10.0));
        // At mains peak (325 V) it leaks only microamps.
        let c = ckt(&[(dc(325.0), &["a", "0"]), (part("S14K275"), &["a", "0"]), (Kind::Ground, &["0"])]);
        assert!(Simulator::new(&c).unwrap().pin_current(1, 0) < 1e-5);
    }

    #[test]
    fn electrolytic_esr_is_in_series() {
        // 10 V through 9 Ω into 1 mF with 1 Ω ESR: at t = 0+ the ESR takes 1 V; then it charges (τ = 10 ms).
        let c = ckt(&[(dc(10.0), &["a", "0"]), (res(9.0), &["a", "b"]), (Kind::Electrolytic { farads: 1e-3, esr: 1.0 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        assert!((s.pin_voltage(2, 0) - 1.0).abs() < 0.01, "ESR step {}", s.pin_voltage(2, 0));
        assert!((s.pin_current(2, 0) - 1.0).abs() < 0.01, "{}", s.pin_current(2, 0));
        for _ in 0..100 {
            s.step(1e-4).unwrap(); // 10 ms = τ
        }
        // Capacitor at 10·(1 − 1/e), plus the ESR drop of the remaining current.
        let vc = 10.0 * (1.0 - (-1.0f64).exp());
        let want = vc + (10.0 - vc) / 10.0;
        assert!((s.pin_voltage(2, 0) - want).abs() < 0.02, "{} vs {want}", s.pin_voltage(2, 0));
        sums_to_zero(&s, &c);
    }

    /// Time a fuse rated 1 A takes to blow at `amps` (None: not within `tmax`).
    fn blow_time(slow: bool, amps: f64, dt: f64, tmax: f64) -> Option<f64> {
        let c = ckt(&[(Kind::CurrentSource { amps }, &["0", "a"]), (Kind::Fuse { amps: 1.0, slow }, &["a", "0"]), (res(1e3), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        while s.time() < tmax {
            s.step(dt).unwrap();
            if s.state(1) == 1.0 {
                return Some(s.time());
            }
        }
        None
    }

    #[test]
    fn fuse_fast_and_slow_curves() {
        // Neither blows at 1×In, even after 20 s.
        assert_eq!(blow_time(false, 1.0, 1e-2, 20.0), None);
        assert_eq!(blow_time(true, 1.0, 1e-2, 20.0), None);
        // 10×In: F ~10 ms, T ~100 ms.
        let f = blow_time(false, 10.0, 1e-4, 1.0).unwrap();
        let t = blow_time(true, 10.0, 1e-4, 1.0).unwrap();
        assert!((0.007..0.014).contains(&f) && (0.07..0.14).contains(&t), "F {f} s, T {t} s");
        // 2×In: F within a second, T within ten.
        let f2 = blow_time(false, 2.0, 1e-3, 5.0).unwrap();
        let t2 = blow_time(true, 2.0, 1e-3, 20.0).unwrap();
        assert!((0.2..1.0).contains(&f2) && (2.0..10.0).contains(&t2), "F {f2} s, T {t2} s");
    }
}
