//! Power and switching circuits against hand calculations: MOSFET switches, PWM drivers, boost,
//! buck, inverting buck-boost, charge pumps, regulators, H-bridge. Each test states the expected
//! value, how it is derived and its tolerance, and runs at UI-like caller steps (the app calls
//! `step` in chunks of ~1 µs to 100 µs): the internal step control must make the result
//! independent of them. Switching waveforms are measured with calls of T/100 or T/200 after the
//! circuit has been brought to steady state at the UI step under test.
use super::*;
use library::parts;
use std::f64::consts::{LN_2, TAU};
use tests::ckt;

/// UI-like caller steps.
const DTS: [f64; 4] = [1e-6, 8.3e-6, 3.3e-5, 1e-4];
/// The same for the 50 kHz converters, which are sampled at the caller step itself: 200 calls of
/// each cover the period's phases on a uniform grid (1/20 or 1/200, through 0 and the duty), so the
/// sample mean is the period mean and max − min the ripple. 1.03e-4 rather than 1e-4, which is
/// 5 periods and would always land on the same phase. (Changing the step size of a running
/// converter moves its operating point by its truncation error, ≈ 0.04 % at 1e-4, which rings for
/// milliseconds in the high-Q output LC: measuring at another step would see that transient.)
const CONV_DTS: [f64; 4] = [1e-6, 8.3e-6, 3.3e-5, 1.03e-4];

fn dc(v: f64) -> Kind {
    Kind::VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: v, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
}
/// Square wave between `lo` and `hi`, at `hi` for `duty` of the period from t = 0.
fn sq(lo: f64, hi: f64, freq: f64, duty: f64) -> Kind {
    Kind::VoltageSource { wave: Waveform::Square, vpp: hi - lo, offset: (hi + lo) / 2.0, freq, duty, phase_deg: 0.0 }
}
fn res(r: f64) -> Kind {
    Kind::Resistor { ohms: r }
}
fn cap(f: f64) -> Kind {
    Kind::Capacitor { farads: f }
}
fn ind(h: f64) -> Kind {
    Kind::Inductor { henries: h }
}
fn part(name: &str) -> Kind {
    parts().iter().find(|p| p.name == name).unwrap_or_else(|| panic!("{name}")).kind.clone()
}
/// (vth, k, lambda) of a bank MOSFET, vth in the N-channel frame (positive for P too).
fn mos(name: &str) -> (f64, f64, f64) {
    match part(name) {
        Kind::NMos { vth, k, lambda } | Kind::PMos { vth, k, lambda } => (vth.abs(), k, lambda),
        k => panic!("{k:?}"),
    }
}
/// (is, n·VT, rs) of a bank diode.
fn diode(name: &str) -> (f64, f64, f64) {
    match part(name) {
        Kind::Diode { is, n, rs, .. } | Kind::Schottky { is, n, rs } => (is, n * VT, rs),
        k => panic!("{k:?}"),
    }
}

fn run_to(s: &mut Simulator, t: f64, dt: f64) {
    while s.time() < t * (1.0 - 1e-12) {
        s.step(dt.min(t - s.time())).unwrap();
    }
}
/// `count` calls of `dt`, each followed by a sample of `f`.
fn samples<const N: usize>(s: &mut Simulator, dt: f64, count: usize, f: impl Fn(&Simulator) -> [f64; N]) -> Vec<[f64; N]> {
    (0..count).map(|_| { s.step(dt).unwrap(); f(s) }).collect()
}
/// (mean, min, max) of column `k`.
fn stats<const N: usize>(v: &[[f64; N]], k: usize) -> (f64, f64, f64) {
    let m = v.iter().map(|x| x[k]).sum::<f64>() / v.len() as f64;
    v.iter().fold((m, f64::MAX, f64::MIN), |(m, lo, hi), x| (m, lo.min(x[k]), hi.max(x[k])))
}
fn close(x: f64, want: f64, tol: f64) -> bool {
    (x - want).abs() <= tol * want.abs()
}
/// Root of `f` in [lo, hi] (f changes sign there).
fn bisect(mut lo: f64, mut hi: f64, f: impl Fn(f64) -> f64) -> f64 {
    let up = f(hi) > f(lo);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if (f(mid) > 0.0) == up { hi = mid } else { lo = mid }
    }
    0.5 * (lo + hi)
}
/// Square-law channel (SPICE level 1, N frame, vds ≥ 0): drain current.
fn id_sq(k: f64, vth: f64, lambda: f64, vgs: f64, vds: f64) -> f64 {
    let vov = vgs - vth;
    let i = if vov <= 0.0 { 0.0 } else if vds < vov { k * (vov * vds - vds * vds / 2.0) } else { k / 2.0 * vov * vov };
    i * (1.0 + lambda * vds)
}
/// Triode V(DS) of a switch carrying `i` at overdrive `vov`: the smaller root of k·(vov·v − v²/2) = i.
fn vds_on(k: f64, vov: f64, i: f64) -> f64 {
    vov - (vov * vov - 2.0 * i / k).sqrt()
}
/// SPICE diode drop at forward current `i`.
fn vf((is, nvt, rs): (f64, f64, f64), i: f64) -> f64 {
    nvt * (i / is).ln_1p() + rs * i
}
/// Mean of `g` over a current ramping linearly between `a` and `b` (Simpson, 64 intervals): the
/// time average of a drop during one slope of a triangular ripple.
fn ramp_mean(a: f64, b: f64, g: impl Fn(f64) -> f64) -> f64 {
    if (b - a).abs() < 1e-15 {
        return g(a);
    }
    let n = 64;
    let h = (b - a) / n as f64;
    (0..=n).map(|j| g(a + j as f64 * h) * if j == 0 || j == n { 1.0 } else if j % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0 / (b - a)
}
/// Current of a diode (is, n·VT, rs) at terminal voltage `u`: w + rs·I(w) = u, safeguarded Newton.
fn diode_i((is, nvt, rs): (f64, f64, f64), u: f64) -> f64 {
    let i = |w: f64| is * (w / nvt).exp_m1();
    if rs == 0.0 {
        return i(u);
    }
    let (mut lo, mut hi) = if u > 0.0 { (0.0, u) } else { (u, 0.0) };
    let mut w = (nvt * (u.max(0.0) / rs / is).ln_1p()).clamp(lo, hi);
    for _ in 0..100 {
        let r = w + rs * i(w) - u;
        if r.abs() < 1e-13 {
            break;
        }
        if r > 0.0 { hi = w } else { lo = w }
        let wn = w - r / (1.0 + rs * is / nvt * (w / nvt).exp());
        w = if wn > lo && wn < hi { wn } else { 0.5 * (lo + hi) };
    }
    i(w)
}

// ---------------------------------------------------------------------------------------------
// 1. MOSFET basics
// ---------------------------------------------------------------------------------------------

/// N-channel low-side switch, 12 V into a 12 V / 12 W lamp (12 Ω), gate from a DC source.
/// On: the triode drop solves k·((Vg − Vth)·V − V²/2) = (12 − V)/12 (bisection). IRFZ44N at 10 V:
/// 1 A × 17.5 mΩ = 17.5 mV; at 5 V (not a logic-level part, 61 mV); IRLZ44N at 5 V: 25 mV; 2N7000
/// at 10 V with 120 Ω: 99 mA × 1.2 Ω = 119 mV. Within 1e-6 (DC: the model equations exactly).
/// Off (gate 0 V): the full 12 V across the switch, within 1 µV.
#[test]
fn nmos_low_side_switch_on_and_off() {
    for (name, vg, rl) in [("IRFZ44N", 10.0, 12.0), ("IRFZ44N", 5.0, 12.0), ("IRLZ44N", 5.0, 12.0), ("2N7000", 10.0, 120.0), ("IRFZ44N", 0.0, 12.0)] {
        let (vth, k, _) = mos(name);
        let c = ckt(&[(dc(12.0), &["v", "0"]), (Kind::Lamp { ohms: rl, watts: 144.0 / rl }, &["v", "d"]), (part(name), &["d", "g", "0"]), (dc(vg), &["g", "0"]), (Kind::Ground, &["0"])]);
        let want = if vg > vth { bisect(0.0, vg - vth, |v| id_sq(k, vth, 0.0, vg, v) - (12.0 - v) / rl) } else { 12.0 };
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 3.0 * dt, dt);
            let v = s.pin_voltage(2, 0);
            println!("{name} Vg {vg} V: V(DS) {v:.6} V, expected {want:.6} V");
            assert!((v - want).abs() <= 1e-6 * want + 1e-6, "{name} Vg {vg}: {v} vs {want}");
            assert!((s.pin_current(1, 0) - (12.0 - v) / rl).abs() < 1e-9);
        }
    }
}

/// Square law of the channel (SPICE level 1, λ = 0.02 V⁻¹ on 2N7000 parameters; IRF9540 with
/// λ = 0.01 for the P channel), V(GS) and V(DS) forced by sources: cut-off (no current but the body
/// diode's reverse IS = 1e-14 A), saturation k/2·Vov²·(1 + λ·Vds), triode k·(Vov·Vds − Vds²/2)·(1 + λ·Vds),
/// and the saturation edge Vds = Vov. Drain current within 1e-9 relative + 1e-13 A.
#[test]
fn mosfet_square_law_cutoff_saturation_triode() {
    let n = Kind::NMos { vth: 2.1, k: 0.105, lambda: 0.02 };
    let p = Kind::PMos { vth: -3.0, k: 0.71, lambda: 0.01 };
    let pts = [(1.5, 10.0), (3.0, 10.0), (4.0, 10.0), (5.0, 10.0), (5.0, 2.0), (5.0, 0.5), (3.0, 0.5), (3.0, 0.9), (10.0, 0.05)];
    for (kind, s, vth, k, lambda) in [(n, 1.0, 2.1, 0.105, 0.02), (p, -1.0, 3.0, 0.71, 0.01)] {
        for &(vgs, vds) in &pts {
            let c = ckt(&[(dc(s * vds), &["d", "0"]), (dc(s * vgs), &["g", "0"]), (kind.clone(), &["d", "g", "0"]), (Kind::Ground, &["0"])]);
            let want = s * (id_sq(k, vth, lambda, vgs, vds) + 1e-14);
            for dt in DTS {
                let mut sim = Simulator::new(&c).unwrap();
                sim.step(dt).unwrap();
                let i = sim.pin_current(2, 0);
                assert!((i - want).abs() <= 1e-9 * want.abs() + 1e-13, "s {s} Vgs {vgs} Vds {vds}: {i} vs {want}");
            }
        }
    }
}

/// Body diode (the bulk-drain junction of a level-1 MOSFET with its bulk tied to the source,
/// IS = 1e-14 A, n = 1) and reverse conduction, 1 A forced backwards through the switch:
/// - IRFZ44N off (gate 0 V): V(S − D) = VT·ln(1 + 1 A / 1e-14 A) = 0.8355 V, within 1e-6;
/// - IRFZ44N on (gate 10 V, synchronous rectification): the channel conducts backwards, drain and
///   source swapped: k·((10 + x − Vth)·x − x²/2) + IS·(e^(x/VT) − 1) = 1 A, x = 17.5 mV, within 1e-6;
/// - IRF4905 (P) off, gate at its source: V(D − S) = 0.8355 V, within 1e-6.
#[test]
fn body_diode_and_reverse_conduction() {
    let vbody = VT * (1.0 / BJT_IS).ln_1p();
    let (vth, k, _) = mos("IRFZ44N");
    let x_on = bisect(0.0, 1.0, |x| id_sq(k, vth, 0.0, 10.0 + x, x) + BJT_IS * (x / VT).exp_m1() - 1.0);
    for dt in DTS {
        for (vg, want) in [(0.0, vbody), (10.0, x_on)] {
            let c = ckt(&[(Kind::CurrentSource { amps: 1.0 }, &["0", "d"]), (part("IRFZ44N"), &["d", "g", "0"]), (dc(vg), &["g", "0"]), (Kind::Ground, &["0"])]);
            let mut s = Simulator::new(&c).unwrap();
            s.step(dt).unwrap();
            let v = -s.pin_voltage(1, 0);
            println!("IRFZ44N gate {vg} V, 1 A reverse: V(S − D) {v:.6} V, expected {want:.6} V");
            assert!(close(v, want, 1e-6), "gate {vg}: {v} vs {want}");
        }
        let c = ckt(&[(dc(12.0), &["v", "0"]), (part("IRF4905"), &["d", "v", "v"]), (Kind::CurrentSource { amps: 1.0 }, &["d", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        s.step(dt).unwrap();
        let v = s.pin_voltage(1, 0) - 12.0;
        assert!(close(v, vbody, 1e-6), "IRF4905 body diode {v} vs {vbody}");
    }
}

/// P-channel high-side switch: source at 12 V, drain into a 12 Ω lamp. Gate at 2 V (V(GS) = −10 V):
/// IRF4905 drops k·((10 − 3)·V − V²/2) = (12 − V)/12 → 20 mV; IRF9540 (0.2 Ω) → 0.19 V; within 1e-6.
/// Gate at 12 V: off, the lamp sees under 1 µV.
#[test]
fn pmos_high_side_switch() {
    for (name, vg) in [("IRF4905", 2.0), ("IRF9540", 2.0), ("IRF4905", 12.0)] {
        let (vth, k, _) = mos(name);
        let vgs = 12.0 - vg;
        let want = if vgs > vth { 12.0 - bisect(0.0, vgs - vth, |v| id_sq(k, vth, 0.0, vgs, v) - (12.0 - v) / 12.0) } else { 0.0 };
        let c = ckt(&[(dc(12.0), &["v", "0"]), (part(name), &["d", "g", "v"]), (dc(vg), &["g", "0"]), (Kind::Lamp { ohms: 12.0, watts: 12.0 }, &["d", "0"]), (Kind::Ground, &["0"])]);
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 3.0 * dt, dt);
            let v = s.pin_voltage(1, 0);
            println!("{name} gate {vg} V: lamp {v:.6} V, expected {want:.6} V");
            assert!((v - want).abs() <= 1e-6 * want + 1e-6, "{name} gate {vg}: {v} vs {want}");
        }
    }
}

/// PWM from a square source (0/5 V, 1 kHz, duty 0.3) on an IRLZ44N gate, 12 V lamp of 12 Ω. On, the
/// lamp current is I_on = (12 − V_on)/12 with the triode drop at Vov = 3.5 V (bisection); off, 0.
/// Sampled with calls of T/200 over 10 periods (edges land on samples, which show the value before
/// the edge): mean D·I_on, max I_on, min 0, within 1e-6.
#[test]
fn square_wave_pwm_on_a_lamp() {
    let (vth, k, _) = mos("IRLZ44N");
    let (f, d) = (1e3, 0.3);
    let von = bisect(0.0, 5.0 - vth, |v| id_sq(k, vth, 0.0, 5.0, v) - (12.0 - v) / 12.0);
    let ion = (12.0 - von) / 12.0;
    let c = ckt(&[(dc(12.0), &["v", "0"]), (Kind::Lamp { ohms: 12.0, watts: 12.0 }, &["v", "d"]), (part("IRLZ44N"), &["d", "g", "0"]), (sq(0.0, 5.0, f, d), &["g", "0"]), (Kind::Ground, &["0"])]);
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 3e-3, dt);
        let v = samples(&mut s, 1.0 / (200.0 * f), 2000, |s| [s.pin_current(1, 0)]);
        let (mean, lo, hi) = stats(&v, 0);
        println!("PWM lamp dt {dt:e}: mean {mean:.6} A (want {:.6}), on {hi:.6} A, off {lo:.2e} A", d * ion);
        assert!(close(mean, d * ion, 1e-6) && close(hi, ion, 1e-6) && lo.abs() < 1e-9, "dt {dt}: {mean} {hi} {lo}");
    }
}

/// NE555 astable at 12 V (Ra 1 kΩ, Rb 10 kΩ, C 10 nF) driving an IRFZ44N gate, 12 Ω lamp on the
/// drain. The timing capacitor charges from Vcc/3 to 2Vcc/3 through Ra + Rb: t_high = ln 2·(Ra + Rb)·C;
/// it discharges through Rb and the model's 10 Ω discharge switch, which also takes Ra's current:
/// t_low = (Rb + Ra∥10)·C·ln((2Vcc/3 − Vd)/(Vcc/3 − Vd)), Vd = Vcc·10/(Ra + 10). f = 1/(t_high + t_low)
/// = 6.93 kHz within 0.5 % and the lamp's on-fraction t_high·f = 0.528 within 1 % (crossings of the
/// drain at 6 V, interpolated, over 200 periods). Gate high = Vcc − 1.5 V (the 555's output
/// stage): on-level of the drain = triode drop at Vov = 7.5 V, within 1e-5.
#[test]
fn timer555_drives_a_mosfet() {
    let (ra, rb, cf, rd, vcc) = (1e3, 1e4, 1e-8, 10.0, 12.0);
    let vd = vcc * rd / (ra + rd);
    let t_high = LN_2 * (ra + rb) * cf;
    let t_low = (rb + ra * rd / (ra + rd)) * cf * ((2.0 * vcc / 3.0 - vd) / (vcc / 3.0 - vd)).ln();
    let (f, duty) = (1.0 / (t_high + t_low), t_high / (t_high + t_low));
    let (vth, k, _) = mos("IRFZ44N");
    let von = bisect(0.0, 7.5, |v| id_sq(k, vth, 0.0, vcc - 1.5, v) - (12.0 - v) / 12.0);
    let c = ckt(&[
        (dc(vcc), &["vcc", "0"]),
        (res(ra), &["vcc", "dis"]),
        (res(rb), &["dis", "thr"]),
        (cap(cf), &["thr", "0"]),
        (Kind::Timer555, &["0", "thr", "out", "vcc", "ctl", "thr", "dis", "vcc"]),
        (part("IRFZ44N"), &["d", "out", "0"]),
        (Kind::Lamp { ohms: 12.0, watts: 12.0 }, &["vcc", "d"]),
        (Kind::Ground, &["0"]),
    ]);
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 3e-3, dt);
        // Measured at the UI step while it resolves the period (T/4), else with calls of T/100.
        let h = if dt <= 0.25 / f { dt } else { 0.01 / f };
        let v = samples(&mut s, h, (200.0 / (f * h)) as usize, |s| [s.time(), s.pin_voltage(5, 0) - 6.0]);
        let cross = |rise: bool| -> Vec<f64> { v.windows(2).filter(|w| (w[0][1] < 0.0) == rise && (w[1][1] < 0.0) != rise).map(|w| w[0][0] - w[0][1] * (w[1][0] - w[0][0]) / (w[1][1] - w[0][1])).collect() };
        let (on, off) = (cross(false), cross(true));
        let fm = (on.len() - 1) as f64 / (on[on.len() - 1] - on[0]);
        // On-time: from each turn-on (drain falling) to the next turn-off (drain rising).
        let ton: Vec<f64> = on.iter().filter_map(|&t| off.iter().find(|&&u| u > t).map(|u| u - t)).collect();
        let dm = ton.iter().sum::<f64>() / ton.len() as f64 * fm;
        let low = stats(&v, 1).1 + 6.0;
        println!("555 → MOSFET dt {dt:e}: f {fm:.1} Hz (want {f:.1}), duty {dm:.4} (want {duty:.4}), on-level {low:.6} V (want {von:.6})");
        assert!(close(fm, f, 0.005) && close(dm, duty, 0.01), "dt {dt}: f {fm} duty {dm}");
        assert!(close(low, von, 1e-5), "dt {dt}: on-level {low} vs {von}");
    }
}

// ---------------------------------------------------------------------------------------------
// 2.–4. Switching converters built from discrete parts
// ---------------------------------------------------------------------------------------------

/// CCM boost (`boost`) or inverting buck-boost, whose diode feeds the output capacitor only while
/// the switch is off. Volt-second balance on L, with the switch's triode drop and the diode's drop
/// each averaged over its slope of the triangular inductor current, and U = |Vout|:
/// boost D·(Vin − V̄sw) + (1 − D)·(Vin − Ū_off − V̄f) = 0, buck-boost D·(Vin − V̄sw) − (1 − D)·(Ū_off + V̄f) = 0;
/// ΔI = (Vin − V̄sw)·D/(L·f); charge balance I_L·(1 − D) = Ū/R. The inductor sees the output only
/// while off: Ū_off, its mean then, exceeds the period mean Ū by D·(mean off − mean on) of the
/// output ripple (C discharged by Ū/R while on, charged by I_L − Ū/R while off): 2 to 5 mV here.
/// Returns (Ū, I_L, ΔI).
#[allow(clippy::too_many_arguments)]
fn flyback_ccm(boost: bool, vin: f64, d: f64, f: f64, l: f64, c: f64, r: f64, (vth, k, _): (f64, f64, f64), vg: f64, dio: (f64, f64, f64)) -> (f64, f64, f64) {
    let (toff, mut u, mut di) = ((1.0 - d) / f, vin * d / (1.0 - d), vin * d / (l * f));
    for _ in 0..100 {
        let (io, il) = (u / r, u / (r * (1.0 - d)));
        let (lo, hi) = (il - di / 2.0, il + di / 2.0);
        let vsw = ramp_mean(lo, hi, |i| vds_on(k, vg - vth, i));
        let vd = ramp_mean(lo, hi, |i| vf(dio, i));
        di = (vin - vsw) * d / (l * f);
        // Ripple of U from its value at turn-on: means over the on- and the off-phase.
        let on = -io * d / f / (2.0 * c);
        let off = 2.0 * on + ((hi - io) * toff / 2.0 - di * toff / 6.0) / c;
        let u_off = if boost { vin } else { 0.0 } + d * (vin - vsw) / (1.0 - d) - vd;
        u = u_off - d * (off - on);
    }
    (u, u / (r * (1.0 - d)), di)
}

/// Settles `c` for `t` (whole periods) at `dt`, then samples (V out, I L) after 200 more calls of
/// `dt` (see `CONV_DTS`): (mean Vout, mean I_L, peak-to-peak I_L).
fn converter(c: &Circuit, t: f64, dt: f64, f: f64, vout: (usize, usize), il: usize) -> (f64, f64, f64) {
    assert!(((200.0 * dt * f) - (200.0 * dt * f).round()).abs() < 1e-6, "200 calls of {dt} are not whole periods");
    let mut s = Simulator::new(c).unwrap();
    run_to(&mut s, t, dt);
    let v = samples(&mut s, dt, 200, |s| [s.pin_voltage(vout.0, vout.1), s.pin_current(il, 0)]);
    let (i, lo, hi) = stats(&v, 1);
    (stats(&v, 0).0, i, hi - lo)
}

fn check(name: &str, dt: f64, got: (f64, f64, f64), want: (f64, f64, f64), tol: (f64, f64, f64)) {
    println!("{name} dt {dt:e}: Vout {:.4} V (want {:.4}), I_L {:.4} A (want {:.4}), ΔI {:.4} A (want {:.4})", got.0, want.0, got.1, want.1, got.2, want.2);
    assert!(close(got.0, want.0, tol.0), "{name} dt {dt}: Vout {} vs {}", got.0, want.0);
    assert!(close(got.1, want.1, tol.1), "{name} dt {dt}: I_L {} vs {}", got.1, want.1);
    assert!(close(got.2, want.2, tol.2), "{name} dt {dt}: ΔI {} vs {}", got.2, want.2);
}

/// Boost from discrete parts: 5 V, L 100 µH, IRFZ44N driven 0/10 V at 50 kHz, 1N5819, C 100 µF,
/// in continuous conduction: D = 0.5 into 25 Ω (ideal 10 V; with losses 9.59 V, I_L 0.767 A,
/// ΔI = Vin·D/(L·f) = 0.499 A) and D = 0.7 into 50 Ω (ideal 16.7 V; 16.20 V, I_L 1.08 A,
/// ΔI 0.698 A); see `flyback_ccm`. Vout within 0.03 %, I_L within 0.05 %, ΔI within 0.5 % (the model
/// takes the slopes as straight), after 8 time constants of the output LC at each UI step.
#[test]
fn boost_converter_ccm() {
    let (vin, l, f, cf) = (5.0, 100e-6, 50e3, 100e-6);
    for (d, r, t) in [(0.5, 25.0, 40e-3), (0.7, 50.0, 80e-3)] {
        let c = ckt(&[
            (dc(vin), &["in", "0"]),
            (ind(l), &["in", "sw"]),
            (part("IRFZ44N"), &["sw", "g", "0"]),
            (sq(0.0, 10.0, f, d), &["g", "0"]),
            (part("1N5819"), &["sw", "out"]),
            (cap(cf), &["out", "0"]),
            (res(r), &["out", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        let want = flyback_ccm(true, vin, d, f, l, cf, r, mos("IRFZ44N"), 10.0, diode("1N5819"));
        for dt in CONV_DTS {
            check(&format!("boost D {d}"), dt, converter(&c, t, dt, f, (5, 0), 1), want, (3e-4, 5e-4, 5e-3));
        }
    }
}

/// Boost in discontinuous conduction: D = 0.5 into 200 Ω (critical load 2L·f/(D(1−D)²) = 80 Ω),
/// C 47 µF. The inductor reaches I_pk = Vin/r·(1 − e^(−r·D·T/L)) (r = 1/(k·Vov), the switch), then
/// empties into the output through the diode: t2 = ∫₀^I_pk L di/(Vout + Vf(i) − Vin) and the charge
/// ∫₀^I_pk L·i di/(Vout + Vf(i) − Vin) per period carries Vout/R (Simpson, Vout by bisection): 13.74 V
/// within 0.05 % (the model ignores the 29 mV output ripple) (ideal-diode closed form Vin·(1 + √(1 + 4D²/K))/2, K = 2L·f/R: 13.96 V), I_pk within
/// 0.2 %, and the inductor idle (|I| < 1 mA) from D + t2·f = 0.776 of the period to its end: every
/// sample more than 0.01 of a period away from the edges conducts or idles as that predicts.
#[test]
fn boost_converter_dcm() {
    let (vin, l, f, cf, d, r) = (5.0, 100e-6, 50e3, 47e-6, 0.5, 200.0);
    let (vth, k, _) = mos("IRFZ44N");
    let dio = diode("1N5819");
    let rs = 1.0 / (k * (10.0 - vth));
    let ipk = vin / rs * -(-rs * d / (f * l)).exp_m1();
    let integral = |vout: f64, g: &dyn Fn(f64) -> f64| ramp_mean(0.0, ipk, |i| g(i) * l / (vout + vf(dio, i) - vin)) * ipk;
    // The Schottky's reverse leakage IS (31.7 µA) also drains the output whenever it blocks.
    let vout = bisect(vin + 1.0, 50.0, |vo| integral(vo, &|i| i) * f - dio.0 * (1.0 - integral(vo, &|_| 1.0) * f) - vo / r);
    let idle = 1.0 - d - integral(vout, &|_| 1.0) * f;
    let c = ckt(&[
        (dc(vin), &["in", "0"]),
        (ind(l), &["in", "sw"]),
        (part("IRFZ44N"), &["sw", "g", "0"]),
        (sq(0.0, 10.0, f, d), &["g", "0"]),
        (part("1N5819"), &["sw", "out"]),
        (cap(cf), &["out", "0"]),
        (res(r), &["out", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    let end = 1.0 - idle;
    for dt in CONV_DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 60e-3, dt);
        let v = samples(&mut s, dt, 200, |s| [s.time(), s.pin_voltage(5, 0), s.pin_current(1, 0)]);
        let (vo, (_, _, pk)) = (stats(&v, 1).0, stats(&v, 2));
        println!("boost DCM dt {dt:e}: Vout {vo:.4} V (want {vout:.4}), I_pk {pk:.4} A (want {ipk:.4}), conduction ends at {end:.3} T");
        assert!(close(vo, vout, 5e-4) && close(pk, ipk, 2e-3), "dt {dt}: {vo} {pk}");
        for x in &v {
            let ph = (x[0] * f).fract();
            if ph > 0.01 && ph < 0.99 && (ph - end).abs() > 0.01 {
                assert_eq!(x[2].abs() > 1e-3, ph < end, "dt {dt}: I_L {} A at phase {ph}", x[2]);
            }
        }
    }
}

/// CCM buck: D·(Vin − V̄sw − Vout) = (1 − D)·(Vout + V̄f), I_L = Vout/R, ΔI = (Vin − V̄sw − Vout)·D/(L·f).
#[allow(clippy::too_many_arguments)]
fn buck_ccm(vin: f64, d: f64, f: f64, l: f64, r: f64, (vth, k, _): (f64, f64, f64), vgs: f64, dio: (f64, f64, f64)) -> (f64, f64, f64) {
    let (mut vout, mut di) = (d * vin, 0.0);
    for _ in 0..100 {
        let il = vout / r;
        let (lo, hi) = (il - di / 2.0, il + di / 2.0);
        let vsw = ramp_mean(lo, hi, |i| vds_on(k, vgs - vth, i));
        let vd = ramp_mean(lo, hi, |i| vf(dio, i));
        vout = d * (vin - vsw) - (1.0 - d) * vd;
        di = (vin - vsw - vout) * d / (l * f);
    }
    (vout, vout / r, di)
}

/// Buck from discrete parts, 12 V, 50 kHz, 1N5819 freewheeling diode, L 100 µH, C 100 µF:
/// - IRFZ44N high side with a floating 0/10 V gate drive (bootstrap-like, between gate and switch
///   node), D = 0.5 into 5 Ω: ideal D·Vin = 6 V; with losses 5.77 V, ΔI = (Vin − Vout)·D/(L·f) = 0.62 A;
/// - IRF9540 high side (0.2 Ω) with its gate driven 12 V (off) / 2 V (on), D = 0.25 into 5 Ω:
///   ideal 3 V; with losses 2.69 V, ΔI 0.69 A.
/// See `buck_ccm` (exact for the output ripple: the inductor sees Vout in both phases, so their
/// weighted means are the period mean). Vout within 0.03 %, I_L within 0.05 %, ΔI within 0.5 % (the
/// model takes the slopes as straight and the on-phase mean of Vout as its period mean), after 15
/// time constants of the LC (τ = 2RC = 1 ms) at each UI step.
#[test]
fn buck_converter_nmos_and_pmos() {
    let (vin, l, f, cf, r) = (12.0, 100e-6, 50e3, 100e-6, 5.0);
    let nmos = ckt(&[
        (dc(vin), &["in", "0"]),
        (part("IRFZ44N"), &["in", "g", "sw"]),
        (sq(0.0, 10.0, f, 0.5), &["g", "sw"]),
        (part("1N5819"), &["0", "sw"]),
        (ind(l), &["sw", "out"]),
        (cap(cf), &["out", "0"]),
        (res(r), &["out", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    // The P switch is on while its gate is low: the source's high part is the off-time.
    let pmos = ckt(&[
        (dc(vin), &["in", "0"]),
        (part("IRF9540"), &["sw", "g", "in"]),
        (sq(2.0, 12.0, f, 0.75), &["g", "0"]),
        (part("1N5819"), &["0", "sw"]),
        (ind(l), &["sw", "out"]),
        (cap(cf), &["out", "0"]),
        (res(r), &["out", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    for (name, c, d, sw) in [("buck NMOS", nmos, 0.5, "IRFZ44N"), ("buck PMOS", pmos, 0.25, "IRF9540")] {
        let want = buck_ccm(vin, d, f, l, r, mos(sw), 10.0, diode("1N5819"));
        for dt in CONV_DTS {
            check(name, dt, converter(&c, 15e-3, dt, f, (5, 0), 4), want, (3e-4, 5e-4, 5e-3));
        }
    }
}

/// Inverting buck-boost: 12 V, IRFZ44N with a floating 0/10 V gate drive, L 100 µH to ground,
/// 1N5819 from the output (anode) to the switch node, C 100 µF, 24 Ω, D = 0.5, 50 kHz.
/// See `flyback_ccm`: ideal −D/(1 − D)·Vin = −12 V; with losses −11.565 V, I_L 0.964 A, ΔI 1.198 A.
/// Vout within 0.03 %, I_L within 0.05 %, ΔI within 0.5 %, after 40 ms.
#[test]
fn inverting_buck_boost() {
    let (vin, l, f, cf, r, d) = (12.0, 100e-6, 50e3, 100e-6, 24.0, 0.5);
    let (u, il, di) = flyback_ccm(false, vin, d, f, l, cf, r, mos("IRFZ44N"), 10.0, diode("1N5819"));
    let want = (-u, il, di);
    let c = ckt(&[
        (dc(vin), &["in", "0"]),
        (part("IRFZ44N"), &["in", "g", "sw"]),
        (sq(0.0, 10.0, f, d), &["g", "sw"]),
        (ind(l), &["sw", "0"]),
        (part("1N5819"), &["out", "sw"]),
        (cap(cf), &["out", "0"]),
        (res(r), &["out", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    for dt in CONV_DTS {
        check("buck-boost", dt, converter(&c, 40e-3, dt, f, (5, 0), 3), want, (3e-4, 5e-4, 5e-3));
    }
}

/// RK4 of a two-capacitor diode pump from all capacitors at 0 V: x' = rhs(t, tm, x), tm the middle
/// of the step (for square sources, whose edges fall between steps), steps of `h` up to `t_end`,
/// then `n` samples of `probe` per period of `f` over the last period.
fn rk4(rhs: impl Fn(f64, f64, [f64; 2]) -> [f64; 2], h: f64, t_end: f64, f: f64, n: usize, probe: impl Fn([f64; 2]) -> f64) -> Vec<f64> {
    let steps = (t_end / h).round() as usize;
    let every = ((1.0 / (f * h)).round() as usize / n).max(1);
    let mut x = [0.0; 2];
    let mut out = vec![];
    let add = |x: [f64; 2], k: [f64; 2], c: f64| [x[0] + c * k[0], x[1] + c * k[1]];
    for j in 0..steps {
        let (t, tm) = (j as f64 * h, (j as f64 + 0.5) * h);
        let k1 = rhs(t, tm, x);
        let k2 = rhs(tm, tm, add(x, k1, h / 2.0));
        let k3 = rhs(tm, tm, add(x, k2, h / 2.0));
        let k4 = rhs(t + h, tm, add(x, k3, h));
        x = [x[0] + h / 6.0 * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]), x[1] + h / 6.0 * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1])];
        if t + h > t_end - 1.0 / f + h / 2.0 && (j + 1) % every == 0 {
            out.push(probe(x));
        }
    }
    out
}

/// Charge-pump voltage doubler: a 0/5 V clock (10 Ω output) at 10 kHz into C1 = 1 µF; D1 (1N5819)
/// from the 5 V rail to the pump node, D2 (1N5819) from it to the output, C2 = 10 µF, 1 kΩ load.
/// Clock low: C1 charges to 5 V − Vf1; clock high: the pump node rises to ≈ 10 V − Vf1 and tops up
/// C2 through D2. By hand, Vout ≈ 2·Vcc − 2·Vf − I_out/(f·C1): C1 settles well within each half-period
/// (10 Ω·1 µF = 10 µs ≪ 50 µs), so the pump's output resistance is its slow-switching limit
/// 1/(f·C1) = 100 Ω; with Vf(8.7 mA) = 0.20 V that is 8.73 V, within 0.1 V. Checked
/// against an independent RK4 integration of the same circuit from 0 V (the clock's 10 Ω, both
/// SPICE diodes with their RS, which bounds the power-on inrush through D1–D2 into C2 for the
/// explicit integration; the pump node solved by Newton at each evaluation), over the 20th ms: mean
/// Vout within 0.1 %, its ripple within 2 %; and charge balance: mean D1 current = mean D2 current
/// = mean Vout/R within 1 %.
#[test]
fn charge_pump_voltage_doubler() {
    let (f, c1, c2, rl, vcc) = (10e3, 1e-6, 10e-6, 1e3, 5.0);
    let dio = diode("1N5819");
    let i = |u: f64| diode_i(dio, u);
    // dI/dU: the junction's conductance in series with RS.
    let gi = |u: f64| {
        let gj = (i(u) + dio.0) / dio.1;
        gj / (1.0 + dio.2 * gj)
    };
    // Pump node voltage for clock target `vk`, C1 voltage (clock pin − pump) `v1`, output `vo`.
    let pump = |vk: f64, v1: f64, vo: f64| {
        let g = |p: f64| GOUT * (vk - p - v1) + i(vcc - p) - i(p - vo);
        // Between the three voltages pulling on it, ± 1 V: no diode exponent overflows there.
        let (mut lo, mut hi) = (vcc.min(vo).min(vk - v1) - 1.0, vcc.max(vo).max(vk - v1) + 1.0);
        let mut p = vo.clamp(lo, hi);
        for _ in 0..200 {
            let r = g(p);
            if r.abs() < 1e-12 {
                break;
            }
            if r > 0.0 { lo = p } else { hi = p }
            let pn = p + r / (GOUT + gi(vcc - p) + gi(p - vo));
            p = if pn > lo && pn < hi { pn } else { 0.5 * (lo + hi) };
        }
        p
    };
    let clk = |t: f64| if (f * t).fract() < 0.5 { vcc } else { 0.0 };
    let t_end = 20e-3;
    let rhs = |_: f64, tm: f64, x: [f64; 2]| {
        let p = pump(clk(tm), x[0], x[1]);
        [GOUT * (clk(tm) - p - x[0]) / c1, (i(p - x[1]) - x[1] / rl) / c2]
    };
    let reference = rk4(rhs, 1.0 / (f * 2000.0), t_end, f, 200, |x| x[1]);
    let (rm, rr) = (reference.iter().sum::<f64>() / reference.len() as f64, reference.iter().fold(f64::MIN, |a, &b| a.max(b)) - reference.iter().fold(f64::MAX, |a, &b| a.min(b)));
    let c = ckt(&[
        (dc(vcc), &["vcc", "0"]),
        (Kind::Clock { freq: f, vhigh: vcc }, &["a"]),
        (cap(c1), &["a", "p"]),
        (part("1N5819"), &["vcc", "p"]),
        (part("1N5819"), &["p", "out"]),
        (cap(c2), &["out", "0"]),
        (res(rl), &["out", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, t_end - 1.0 / f, dt);
        // T/2000: the diode currents are pulses that jump at the clock edges, which the sample mean
        // misses by half a sample interval each.
        let v = samples(&mut s, 0.0005 / f, 2000, |s| [s.pin_voltage(5, 0), s.pin_current(3, 0), s.pin_current(4, 0)]);
        let ((vm, lo, hi), d1, d2) = (stats(&v, 0), stats(&v, 1).0, stats(&v, 2).0);
        println!("charge pump dt {dt:e}: Vout {vm:.4} V ripple {:.4} V, reference {rm:.4} V ripple {rr:.4} V; I(D1) {d1:.5} I(D2) {d2:.5} Vout/R {:.5} A", hi - lo, vm / rl);
        assert!(close(vm, rm, 1e-3) && close(hi - lo, rr, 0.02), "dt {dt}: {vm} {} vs {rm} {rr}", hi - lo);
        assert!(close(d1, vm / rl, 0.01) && close(d2, vm / rl, 0.01), "dt {dt}: {d1} {d2} vs {}", vm / rl);
        let hand = 2.0 * vcc - 2.0 * vf(dio, vm / rl) - vm / rl / (f * c1);
        assert!((vm - hand).abs() < 0.1, "{vm} vs {hand} by hand");
    }
}

/// Cockcroft–Walton ×2 (Greinacher doubler) from a 12 V peak, 50 Hz sine: C1 = 100 µF in series,
/// 1N4007 clamping the node to −Vf (D1 from ground), 1N4007 into C2 = 100 µF, 10 kΩ load: Vout ≈
/// 2·12 V − 2·Vf ≈ 22.5 V. Against an independent RK4 integration of the same circuit from 0 V at
/// T/10000 (both SPICE diodes with their RS), over the 25th period: peak and mean within 0.1 %,
/// ripple within 2 %.
#[test]
fn cockcroft_walton_doubler() {
    let (vpk, f, cf, rl) = (12.0, 50.0, 100e-6, 10e3);
    let dio = diode("1N4007");
    let i = |u: f64| diode_i(dio, u);
    let vs = |t: f64| vpk * (TAU * f * t).sin();
    let rhs = |t: f64, _: f64, x: [f64; 2]| {
        let p = vs(t) - x[0];
        let (i1, i2) = (i(-p), i(p - x[1]));
        [(i2 - i1) / cf, (i2 - x[1] / rl) / cf]
    };
    let t_end = 25.0 / f;
    let reference = rk4(rhs, 1.0 / (f * 10_000.0), t_end, f, 400, |x| x[1]);
    let rstat = (reference.iter().sum::<f64>() / reference.len() as f64, reference.iter().fold(f64::MAX, |a, &b| a.min(b)), reference.iter().fold(f64::MIN, |a, &b| a.max(b)));
    let c = ckt(&[
        (Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0 * vpk, offset: 0.0, freq: f, duty: 0.5, phase_deg: 0.0 }, &["a", "0"]),
        (cap(cf), &["a", "p"]),
        (part("1N4007"), &["0", "p"]),
        (part("1N4007"), &["p", "out"]),
        (cap(cf), &["out", "0"]),
        (res(rl), &["out", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    for dt in [1e-5, 1e-4, 4e-4] {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, t_end - 1.0 / f, dt);
        let v = samples(&mut s, 0.0025 / f, 400, |s| [s.pin_voltage(4, 0)]);
        let (m, lo, hi) = stats(&v, 0);
        println!("CW ×2 dt {dt:e}: Vout mean {m:.4} peak {hi:.4} ripple {:.4}; reference mean {:.4} peak {:.4} ripple {:.4}", hi - lo, rstat.0, rstat.2, rstat.2 - rstat.1);
        assert!(close(m, rstat.0, 1e-3) && close(hi, rstat.2, 1e-3) && close(hi - lo, rstat.2 - rstat.1, 0.02), "dt {dt}: {m} {hi} {}", hi - lo);
    }
}

// ---------------------------------------------------------------------------------------------
// 5. Regulators
// ---------------------------------------------------------------------------------------------

/// LM2596 (averaged buck block): OUT = min(vout, Vin − 1.5 V) less 20 mΩ × I_out (load regulation),
/// input current = target·I_out/(η·Vin) (the 20 mΩ drop counted as a loss of the converter).
/// LM2596-5.0 (η 0.80) into 2.5 Ω: at 12 V, Vout = 5/(1 + 0.02/2.5) = 4.960 V, I_in = 1.033 A; at
/// 24 V half that current; in dropout at 6 V, Vout = 4.5/1.008 = 4.464 V; at 4 V, 2.480 V.
/// LM2596-12 (η 0.90) at 15 V into 12 Ω. All within 1e-6.
#[test]
fn lm2596_under_load_and_in_dropout() {
    for (name, vin, rl) in [("LM2596-5.0", 12.0, 2.5), ("LM2596-5.0", 24.0, 2.5), ("LM2596-5.0", 6.0, 2.5), ("LM2596-5.0", 4.0, 2.5), ("LM2596-12", 15.0, 12.0)] {
        let Kind::BuckRegulator { vout: vset, eff: eta } = part(name) else { panic!("{name}") };
        let target: f64 = vset.min(vin - BUCK_DROP);
        let vout = target / (1.0 + BUCK_ROUT / rl);
        let iin = target * vout / rl / (eta * vin);
        let c = ckt(&[(dc(vin), &["in", "0"]), (part(name), &["in", "0", "out"]), (res(rl), &["out", "0"]), (Kind::Ground, &["0"])]);
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 3.0 * dt, dt);
            let (vo, ii) = (s.pin_voltage(1, 2), s.pin_current(1, 0));
            println!("{name} at {vin} V into {rl} Ω: Vout {vo:.6} V (want {vout:.6}), I_in {ii:.6} A (want {iin:.6})");
            assert!(close(vo, vout, 1e-6) && close(ii, iin, 1e-6), "{name} {vin} V: {vo} {ii}");
        }
    }
}

/// Linear regulators under load and in dropout (Regulator: OUT − GND = min(vout, IN − GND − 2 V),
/// IQ from IN out of GND). LM7805 into 10 Ω: 5.000 V, I_in = 0.5 A + 4.2 mA at 12 V; at 6.5 V in
/// dropout 4.5 V. LM317 with 240 Ω (OUT–ADJ) and 720 Ω (ADJ–GND), 10 Ω load: Vout = 1.25·(1 + 720/240)
/// + 50 µA·720 Ω = 5.036 V at 12 V; at 6 V in dropout, OUT = IN − 2 V = 4.0 V whatever ADJ. Within 1e-6.
#[test]
fn linear_regulators_under_load_and_in_dropout() {
    for (vin, vout) in [(12.0, 5.0), (6.5, 4.5)] {
        let c = ckt(&[(dc(vin), &["in", "0"]), (part("LM7805"), &["in", "0", "out"]), (res(10.0), &["out", "0"]), (Kind::Ground, &["0"])]);
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 3.0 * dt, dt);
            let (vo, ii) = (s.pin_voltage(1, 2), s.pin_current(1, 0));
            assert!(close(vo, vout, 1e-6) && close(ii, vout / 10.0 + 4.2e-3, 1e-6), "7805 at {vin}: {vo} {ii}");
        }
    }
    for (vin, vout) in [(12.0, 1.25 * 4.0 + 50e-6 * 720.0), (6.0, 4.0)] {
        let c = ckt(&[(dc(vin), &["in", "0"]), (part("LM317"), &["in", "adj", "out"]), (res(240.0), &["out", "adj"]), (res(720.0), &["adj", "0"]), (res(10.0), &["out", "0"]), (Kind::Ground, &["0"])]);
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 3.0 * dt, dt);
            let vo = s.pin_voltage(1, 2);
            println!("LM317 at {vin} V: {vo:.6} V (want {vout:.6})");
            assert!(close(vo, vout, 1e-6), "LM317 at {vin}: {vo} vs {vout}");
        }
    }
}

/// Reverse current of the `Kind::Zener` model at reverse voltage `v`: 1 mA at vz, ×e per VT, plus
/// the forward junction's −IS.
fn zener_i(vz: f64, v: f64) -> f64 {
    ZENER_IBV * (((v - vz) / VT).exp() - (-vz / VT).exp()) - BJT_IS * (-v / VT).exp_m1()
}

/// Zener shunt regulator: Vin → 220 Ω → BZX55C5V1 ∥ load. KCL (Vin − V)/220 = V/R_L + I_z(V), I_z
/// the model's breakdown (1 mA at 5.1 V, ×e per VT): 5.18 V at 12 V with 1 kΩ (I_z 26 mA). Line
/// regulation 12 → 15 V: ΔV = VT·ln(I_z2/I_z1) = +17.6 mV; load 1 kΩ → 330 Ω: −11 mV. Within 1e-6.
#[test]
fn zener_shunt_regulator() {
    let Kind::Zener { vz } = part("BZX55C5V1") else { panic!() };
    for (vin, rl) in [(12.0, 1e3), (15.0, 1e3), (12.0, 330.0)] {
        let want = bisect(0.0, vin, |v| (vin - v) / 220.0 - v / rl - zener_i(vz, v));
        let c = ckt(&[(dc(vin), &["in", "0"]), (res(220.0), &["in", "z"]), (part("BZX55C5V1"), &["0", "z"]), (res(rl), &["z", "0"]), (Kind::Ground, &["0"])]);
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 3.0 * dt, dt);
            let v = s.pin_voltage(2, 1);
            println!("zener at {vin} V, {rl} Ω: {v:.6} V (want {want:.6})");
            assert!(close(v, want, 1e-6) && (v - 5.15).abs() < 0.1, "{vin} {rl}: {v} vs {want}");
        }
    }
}

/// Series-pass regulator: 12 V → 470 Ω → BZX55C6V2 at the base of a BD139 (collector at 12 V),
/// 10 Ω load on the emitter. Expected from the model equations (Ebers-Moll with Early effect, the
/// Zener's breakdown): emitter KCL (I_C + I_B)(V_B − V_E) = V_E/R_L solved in V_E, base KCL
/// (12 − V_B)/470 = I_z(V_B) + I_B in V_B (nested bisection): Vout ≈ 6.2 − 0.76 = 5.45 V, I_L 0.545 A.
/// Within 1e-6.
#[test]
fn series_pass_regulator_zener_and_npn() {
    let Kind::Npn { beta, is, br, vaf } = part("BD139") else { panic!() };
    let Kind::Zener { vz } = part("BZX55C6V2") else { panic!() };
    let (vcc, rb, rl) = (12.0, 470.0, 10.0);
    let bjt = |vb: f64, ve: f64| {
        let (f, rr) = (is * ((vb - ve) / VT).exp_m1(), is * ((vb - vcc) / VT).exp_m1());
        let ic = (f - rr) * if vaf > 0.0 { 1.0 - (vb - vcc) / vaf } else { 1.0 } - rr / br;
        (ic, f / beta + rr / br)
    };
    let ve_of = |vb: f64| bisect(0.0, vb, |ve| { let (ic, ib) = bjt(vb, ve); ic + ib - ve / rl });
    let vb = bisect(0.0, vcc, |vb| (vcc - vb) / rb - zener_i(vz, vb) - bjt(vb, ve_of(vb)).1);
    let want = ve_of(vb);
    let c = ckt(&[(dc(vcc), &["v", "0"]), (res(rb), &["v", "b"]), (part("BZX55C6V2"), &["0", "b"]), (part("BD139"), &["v", "b", "e"]), (res(rl), &["e", "0"]), (Kind::Ground, &["0"])]);
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 3.0 * dt, dt);
        let v = s.pin_voltage(4, 0);
        println!("series regulator: Vout {v:.6} V (want {want:.6}), V(B) {:.6} (want {vb:.6})", s.pin_voltage(3, 1));
        assert!(close(v, want, 1e-6) && (v - (vz - 0.76)).abs() < 0.1, "{v} vs {want}");
    }
}

// ---------------------------------------------------------------------------------------------
// 6. Motors
// ---------------------------------------------------------------------------------------------

/// H-bridge (IRF4905 high sides, IRFZ44N low sides, gates from DC sources switched like the UI does,
/// `update_params`) driving a DC motor (2 Ω, 1 mH, k 0.01 V·s/rad, J 1e-6 kg·m², load 2 mN·m).
/// Forward for 0.25 s (12 mechanical time constants J·R/k², so no acceleration torque is left in I): I = (T_load + B·ω)/k, the motor sees
/// 12 V − I·(r_P + r_N) (triode drops at |V(GS)| = 12 V), ω = (V − I·R)/k = 1153 rad/s within 1e-3.
/// Then 200 µs of dead time (all four off): the coil's current freewheels through the body diodes,
/// V(A) = −VT·ln(1 + I/IS) and V(B) = 12 V + the same, within 1 mV, 1 µs in; it is gone (< 1 µA)
/// at the end. Then reverse for 0.3 s: ω = −1153 rad/s within 1e-3, current −I.
#[test]
fn h_bridge_drives_a_motor_both_ways() {
    let (r, k, j, load, b) = (2.0, 0.01, 1e-6, 0.002, MOTOR_B);
    let ((vp, kp, _), (vn, kn, _)) = (mos("IRF4905"), mos("IRFZ44N"));
    let i0 = load / k;
    let mut w = 0.0;
    for _ in 0..50 {
        let i = (load + b * w) / k;
        w = (12.0 - vds_on(kp, 12.0 - vp, i) - vds_on(kn, 12.0 - vn, i) - i * r) / k;
    }
    let motor = Kind::DcMotor { ohms: r, henries: 1e-3, k, inertia: j, load };
    let bridge = |gates: [f64; 4]| {
        ckt(&[
            (dc(12.0), &["v", "0"]),
            (part("IRF4905"), &["a", "gpa", "v"]),
            (part("IRFZ44N"), &["a", "gna", "0"]),
            (part("IRF4905"), &["b", "gpb", "v"]),
            (part("IRFZ44N"), &["b", "gnb", "0"]),
            (motor.clone(), &["a", "b"]),
            (dc(gates[0]), &["gpa", "0"]),
            (dc(gates[1]), &["gna", "0"]),
            (dc(gates[2]), &["gpb", "0"]),
            (dc(gates[3]), &["gnb", "0"]),
            (Kind::Ground, &["0"]),
        ])
    };
    let (fwd, off, rev) = (bridge([0.0, 0.0, 12.0, 12.0]), bridge([12.0, 0.0, 12.0, 0.0]), bridge([12.0, 12.0, 0.0, 0.0]));
    for dt in [1e-5f64, 3.3e-5, 1e-4] {
        let mut s = Simulator::new(&fwd).unwrap();
        run_to(&mut s, 0.25, dt);
        let (wf, im) = (s.state(5), s.pin_current(5, 0));
        println!("H-bridge dt {dt:e}: forward ω {wf:.3} rad/s (want {w:.3}), I {im:.5} A (want ≈ {i0:.5})");
        assert!(close(wf, w, 1e-3) && close(im, (load + b * w) / k, 1e-3), "forward: {wf} {im}");
        s.update_params(&off);
        s.step(1e-6).unwrap();
        let i = s.pin_current(5, 0);
        let vbody = VT * (i / BJT_IS).ln_1p();
        let (va, vb) = (s.pin_voltage(1, 0), s.pin_voltage(3, 0));
        println!("  dead time 1 µs: I {i:.4} A, V(A) {va:.4} V, V(B) {vb:.4} V (body diodes ±{vbody:.4} V)");
        assert!(i > 0.5 * i0 && (va + vbody).abs() < 1e-3 && (vb - 12.0 - vbody).abs() < 1e-3, "dead time: {i} {va} {vb}");
        run_to(&mut s, 0.25 + 200e-6, dt.min(1e-5));
        assert!(s.pin_current(5, 0).abs() < 1e-6, "freewheel current left: {}", s.pin_current(5, 0));
        s.update_params(&rev);
        run_to(&mut s, 0.55 + 200e-6, dt);
        let (wr, ir) = (s.state(5), s.pin_current(5, 0));
        println!("  reverse ω {wr:.3} rad/s, I {ir:.5} A");
        assert!(close(wr, -w, 1e-3) && close(ir, -(load + b * w) / k, 1e-3), "reverse: {wr} {ir}");
    }
}

/// Low-side PWM speed control (the `moteur_pwm` example): 12 V, motor (2 Ω, 20 mH, k 0.01, J 1e-6,
/// load 5 mN·m), IRFZ44N driven 0/10 V at 500 Hz, D = 0.6, 1N4007 flyback diode. The motor current
/// stays continuous (L/R = 10 ms ≫ T): its mean voltage is D·(12 − V̄ds) − (1 − D)·V̄f, so
/// ω = (V̄ − I·R)/k with I = (T_load + B·ω)/k = 0.5 A: 588 rad/s within 0.2 % (sampled over 10 periods
/// after 0.2 s = 10 J·R/k²).
#[test]
fn pwm_motor_speed_with_flyback_diode() {
    let (r, l, k, j, load, b, d, f) = (2.0, 20e-3, 0.01, 1e-6, 0.005, MOTOR_B, 0.6, 500.0);
    let (vth, km, _) = mos("IRFZ44N");
    let dio = diode("1N4007");
    let mut w = 0.0;
    for _ in 0..50 {
        let i = (load + b * w) / k;
        let di = (12.0 - k * w - i * r) * d / (l * f); // ripple, ≈ 0.29 A peak to peak
        let (lo, hi) = (i - di / 2.0, i + di / 2.0);
        let v = d * (12.0 - ramp_mean(lo, hi, |x| vds_on(km, 10.0 - vth, x))) - (1.0 - d) * ramp_mean(lo, hi, |x| vf(dio, x));
        w = (v - i * r) / k;
    }
    let c = ckt(&[
        (dc(12.0), &["v", "0"]),
        (Kind::DcMotor { ohms: r, henries: l, k, inertia: j, load }, &["v", "d"]),
        (part("IRFZ44N"), &["d", "g", "0"]),
        (sq(0.0, 10.0, f, d), &["g", "0"]),
        (part("1N4007"), &["d", "v"]),
        (Kind::Ground, &["0"]),
    ]);
    for dt in [8.3e-6, 3.3e-5, 1e-4] {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 0.2, dt);
        let v = samples(&mut s, 0.01 / f, 1000, |s| [s.state(1)]);
        let wm = stats(&v, 0).0;
        println!("PWM motor dt {dt:e}: ω {wm:.3} rad/s (want {w:.3})");
        assert!(close(wm, w, 2e-3), "dt {dt}: {wm} vs {w}");
    }
}

// ---------------------------------------------------------------------------------------------
// Regressions of the bugs found
// ---------------------------------------------------------------------------------------------

/// A coil switched off by a MOSFET without a flyback diode: its current must drop to zero at the
/// edge (in reality the MOSFET avalanches; the model has no breakdown, so it takes one micro-step),
/// after which the drain sits at 12 V − back-EMF and no current flows. Before the fixes, the
/// trapezoidal rule restarted from the GMIN-limited impulse voltage still decaying (τ = L·GMIN) and
/// rang: the drain swung to −3 V (the channel turned on backwards) 1 µs after every edge, and when
/// a call of the app ended exactly on the edge (the next call a sliver of 2ε), −41 V with −6000 A
/// in a 12 V / 2 Ω motor. Checked at UI steps over 20 periods (samples every 1 µs in the off-phase)
/// and for the sliver call, on a motor (1 mH) and on a 1 H coil with 100 Ω (L·GMIN = 1e-12 s):
/// drain never below −1 mV, current under 1 µA, the drain at 12 V − e within 10 mV (the
/// trapezoidal rule keeps a ±4 mV alternation in the 1 H coil's stiff mode, worth 4 nA per µs step
/// in its current, far inside the step control's tolerance).
#[test]
fn inductive_kick_without_flyback_leaves_no_artifact() {
    let loads = [(Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 }, false), (ind(1.0), true)];
    for (load, coil) in loads {
        let c = if coil {
            ckt(&[(dc(12.0), &["v", "0"]), (load.clone(), &["v", "x"]), (part("IRFZ44N"), &["d", "g", "0"]), (sq(0.0, 10.0, 1e3, 0.5), &["g", "0"]), (res(100.0), &["x", "d"]), (Kind::Ground, &["0"])])
        } else {
            ckt(&[(dc(12.0), &["v", "0"]), (load.clone(), &["v", "d"]), (part("IRFZ44N"), &["d", "g", "0"]), (sq(0.0, 10.0, 1e3, 0.5), &["g", "0"]), (Kind::Ground, &["0"])])
        };
        let off_ok = |s: &Simulator, what: &str| {
            let (vd, i) = (s.pin_voltage(2, 0), s.pin_current(1, 0));
            let emf = if coil { 0.0 } else { 0.01 * s.state(1) };
            assert!(vd > -1e-3 && i.abs() < 1e-6 && (vd - (12.0 - emf)).abs() < 1e-2, "{what}: V(D) {vd} V, I {i} A, e {emf} V");
        };
        for dt in [1e-6, 1e-5, 1e-4, 3.7e-5] {
            let mut s = Simulator::new(&c).unwrap();
            for p in 0..20 {
                // Even periods: a call ends on the turn-off edge; odd: a call crosses it.
                let t_off = p as f64 * 1e-3 + 0.5e-3;
                run_to(&mut s, if p % 2 == 0 { t_off } else { t_off - 0.4e-6 }, dt);
                while s.time() < t_off + 0.45e-3 {
                    s.step(1e-6).unwrap();
                    off_ok(&s, &format!("coil {coil} dt {dt} t {}", s.time()));
                }
            }
        }
        // A call ending on the edge (stops at edge − ε), then a sliver call across it.
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 20.49e-3, 1e-5);
        s.step(20.5e-3 - s.time()).unwrap();
        for _ in 0..5 {
            s.step(1e-6).unwrap();
            off_ok(&s, &format!("coil {coil} after sliver call, t {}", s.time()));
        }
    }
}

/// `n` random switching converters (name, circuit, UI step), fixed seed: boost, N buck with a
/// floating drive, P buck, inverting buck-boost; bank MOSFETs and diodes, 10–200 kHz, any duty, L,
/// C, load, supply and gate drive.
fn random_converters(n: usize) -> Vec<(String, Circuit, f64)> {
    let mut cases = vec![];
    let mut z: u64 = 0x2545_f491_4f6c_dd1d;
    let mut rnd = |n: usize| {
        (z ^= z << 13, z ^= z >> 7, z ^= z << 17);
        (z % n as u64) as usize
    };
    for _ in 0..n {
        let nmos = ["IRFZ44N", "IRLZ44N", "IRF540N", "IRF3205", "2N7000", "BS170"][rnd(6)];
        let pmos = ["IRF9540", "IRF4905"][rnd(2)];
        let dio = ["1N5819", "1N4148", "1N4007", "UF4007"][rnd(4)];
        let (f, d) = ([10e3, 20e3, 50e3, 100e3, 200e3][rnd(5)], [0.05, 0.11, 0.3, 0.5, 0.53, 0.7, 0.9, 0.95][rnd(8)]);
        let (l, cf, r) = ([10e-6, 47e-6, 100e-6, 470e-6, 1e-3][rnd(5)], [1e-6, 10e-6, 100e-6, 470e-6][rnd(4)], [1.0, 10.0, 100.0, 1e3, 1e4][rnd(5)]);
        let (vin, vg, dt) = ([3.3, 5.0, 12.0, 24.0][rnd(4)], [5.0, 10.0, 12.0][rnd(3)], DTS[rnd(4)]);
        let topo = rnd(4);
        let mut parts: Vec<(Kind, &[&str])> = vec![(dc(vin), &["in", "0"]), (cap(cf), &["out", "0"]), (res(r), &["out", "0"]), (Kind::Ground, &["0"])];
        parts.extend(match topo {
            0 => [(ind(l), &["in", "sw"][..]), (part(nmos), &["sw", "g", "0"]), (sq(0.0, vg, f, d), &["g", "0"]), (part(dio), &["sw", "out"])],
            1 => [(part(nmos), &["in", "g", "sw"][..]), (sq(0.0, vg, f, d), &["g", "sw"]), (part(dio), &["0", "sw"]), (ind(l), &["sw", "out"])],
            2 => [(part(pmos), &["sw", "g", "in"][..]), (sq(vin - vg, vin, f, 1.0 - d), &["g", "0"]), (part(dio), &["0", "sw"]), (ind(l), &["sw", "out"])],
            _ => [(part(nmos), &["in", "g", "sw"][..]), (sq(0.0, vg, f, d), &["g", "sw"]), (ind(l), &["sw", "0"]), (part(dio), &["out", "sw"])],
        });
        let name = format!("{} {nmos}/{pmos} {dio} {f} Hz D {d} L {l} C {cf} R {r} Vin {vin} Vg {vg} dt {dt}", ["boost", "N buck", "P buck", "buck-boost"][topo]);
        cases.push((name, ckt(&parts), dt));
    }
    cases
}

/// Hard-switched converters must never stop the simulation. The IRF3205 buck at 200 kHz below
/// aborted with "Matrice singulière" (no Newton limiting of V(GS) / V(DS): the iterate after a gate
/// edge evaluated k/2·Vov² far out); a P buck of this set hit the zero-length step at an edge.
/// That case, then 48 random converters (`random_converters`), each run 3 ms at a UI step: none may
/// fail or leave a non-finite voltage.
#[test]
fn hard_switched_converters_never_diverge() {
    let found = ckt(&[(dc(3.3), &["in", "0"]), (part("IRF3205"), &["in", "g", "sw"]), (sq(0.0, 10.0, 200e3, 0.53), &["g", "sw"]), (part("1N4148"), &["0", "sw"]), (ind(10e-6), &["sw", "out"]), (cap(470e-6), &["out", "0"]), (res(1e4), &["out", "0"]), (Kind::Ground, &["0"])]);
    let mut cases = vec![("IRF3205 buck, 200 kHz".to_string(), found, 1e-4)];
    cases.extend(random_converters(48));
    let mut fails = vec![];
    for (name, c, dt) in &cases {
        let mut s = Simulator::new(c).unwrap();
        while s.time() < 3e-3 * (1.0 - 1e-12) {
            if let Err(e) = s.step(dt.min(3e-3 - s.time())) {
                fails.push(format!("{name}: {e:?} at {} s", s.time()));
                break;
            }
        }
        if (0..c.components.len()).any(|i| (0..3).any(|p| !s.pin_voltage(i, p).is_finite())) {
            fails.push(format!("{name}: non-finite voltage"));
        }
    }
    assert!(fails.is_empty(), "{}", fails.join("\n"));
}


/// Two square sources whose edges fall 1 to 100 ns apart, one charging a 1 pF node through 1 kΩ
/// (τ = 1 ns): the first edge's micro-steps are still settling that node when the second edge
/// comes. The step was then clamped to land at edge − ε, where it already was: a zero-length step,
/// C/h = ∞, "Matrice singulière" at every UI step but 1e-6. (The same zero step followed any failed
/// solve on the first micro-step across an edge: its halved retry was clamped the same way.) Now
/// the second edge restarts the micro-steps; it must run 2.9 ms, the node at each checkpoint
/// at its source's level within 1 µV (the RC settles in nanoseconds).
#[test]
fn edges_close_together_inside_micro_steps() {
    for delta in [1e-9, 3e-9, 1e-8, 3e-8, 1e-7] {
        let v2 = Kind::VoltageSource { wave: Waveform::Square, vpp: 5.0, offset: 2.5, freq: 1e3, duty: 0.5, phase_deg: -delta * 1e3 * 360.0 };
        let c = ckt(&[(sq(0.0, 5.0, 1e3, 0.5), &["a", "0"]), (res(1e3), &["a", "n"]), (cap(1e-12), &["n", "0"]), (v2, &["b", "0"]), (res(1e3), &["b", "0"]), (Kind::Ground, &["0"])]);
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            for t in [0.25e-3, 0.75e-3, 1.25e-3, 1.75e-3, 2.25e-3, 2.9e-3] {
                while s.time() < t * (1.0 - 1e-12) {
                    s.step(dt.min(t - s.time())).unwrap_or_else(|e| panic!("δ {delta} dt {dt}: {e:?} at {} s", s.time()));
                }
                let want = if (t * 1e3).fract() < 0.5 { 5.0 } else { 0.0 };
                assert!((s.pin_voltage(2, 0) - want).abs() < 1e-6, "δ {delta} dt {dt} t {t}: {}", s.pin_voltage(2, 0));
            }
        }
    }
}

/// Wall time of `SS_N` random converters (default 400) from `SS_FROM`. Open item: case 247 (N buck,
/// IRLZ44N, UF4007, 50 kHz, 10 µH, 1 µF, 10 kΩ, 3.3 V, dt 3.3e-5) never ends: at 0.49 ms the step
/// sits at `hmin` and is rejected forever (see the delivery notes). Ignored: minutes long.
/// Fuzz case 247 (N buck, IRLZ44N, UF4007, 50 kHz, 10 µH, 1 µF, 10 kΩ, 3.3 V, call dt 3.3e-5):
/// step() looped forever at t = 0.49 ms, re-rejecting a step a rounding hair above hmin.
#[test]
fn step_at_hmin_terminates() {
    let (name, c, dt) = random_converters(248).swap_remove(247);
    let (mut s, t0) = (Simulator::new(&c).unwrap(), std::time::Instant::now());
    while s.time() < 1e-3 * (1.0 - 1e-12) {
        s.step(dt.min(1e-3 - s.time())).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        assert!(t0.elapsed().as_secs_f64() < 20.0, "{name}: stuck at {} s", s.time());
    }
}

#[test]
#[ignore]
fn explore_fuzz_timing() {
    let n: usize = std::env::var("SS_N").ok().and_then(|v| v.parse().ok()).unwrap_or(400);
    let mut total = 0.0;
    let from: usize = std::env::var("SS_FROM").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    for (j, (name, c, dt)) in random_converters(n).iter().enumerate().skip(from) {
        eprintln!("start {j} {name}");
        let t0 = std::time::Instant::now();
        let mut s = Simulator::new(c).unwrap();
        let mut msg = String::new();
        while s.time() < 3e-3 * (1.0 - 1e-12) {
            if let Err(e) = s.step(dt.min(3e-3 - s.time())) { msg = format!("ERR {e:?} at {}", s.time()); break; }
            if t0.elapsed().as_secs_f64() > 1.0 { msg = format!("SLOW reached {:.3e} s", s.time()); break; }
        }
        let w = t0.elapsed().as_secs_f64();
        total += w;
        if !msg.is_empty() || w > 0.3 { println!("case {j} {name}: {w:.2} s, steps {} rej {} lu {} {msg}", s.stats[0], s.stats[1], s.stats[2]); }
    }
    println!("TOTAL {total:.1} s");
}

