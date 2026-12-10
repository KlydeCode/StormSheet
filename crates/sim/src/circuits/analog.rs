//! Amplifier and analog circuits against hand calculations: op-amp gain stages, saturation,
//! integrator, Sallen-Key filter, Schmitt trigger, Wien-bridge oscillator; BJT common-emitter,
//! emitter follower, class-AB push-pull, astable multivibrator; MOSFET and JFET common-source
//! stages; full-wave rectifier ripple. Each test states the expected value, its derivation and its
//! tolerance, and runs at the UI-like caller steps of `power::DTS`.
use super::power::DTS;
use crate::testutil::*;
use std::f64::consts::{LN_2, TAU};

/// Ideal-supply op-amp, ±15 V.
fn ideal() -> Kind {
    Kind::OpAmp { gain: 1e5, vpos: 15.0, vneg: -15.0 }
}
/// The op-amps under test: (name, kind, rail). A powered part gets ±12 V on nets "vp"/"vn".
fn opamps() -> [(&'static str, Kind, f64); 3] {
    [("ideal", ideal(), 15.0), ("TL072", part("TL072"), 12.0), ("LM358", part("LM358"), 12.0)]
}
/// Op-amp `k` wired (in+, in−, out), plus its ±12 V supplies when it is powered.
fn with_op(k: &Kind, pins: [&'static str; 3], rest: &[(Kind, &'static [&'static str])]) -> Circuit {
    let mut v: Vec<(Kind, Vec<&str>)> = rest.iter().map(|(k, p)| (k.clone(), p.to_vec())).collect();
    if matches!(k, Kind::OpAmp5 { .. }) {
        v.push((k.clone(), vec![pins[0], pins[1], pins[2], "vp", "vn"]));
        v.push((dc(12.0), vec!["vp", "0"]));
        v.push((dc(-12.0), vec!["vn", "0"]));
    } else {
        v.push((k.clone(), pins.to_vec()));
    }
    v.push((Kind::Ground, vec!["0"]));
    let refs: Vec<(Kind, &[&str])> = v.iter().map(|(k, p)| (k.clone(), p.as_slice())).collect();
    ckt(&refs)
}
fn gain_of(k: &Kind) -> f64 {
    match k {
        Kind::OpAmp { gain, .. } | Kind::OpAmp5 { gain } => *gain,
        _ => unreachable!(),
    }
}
/// Fourier coefficients (a, b, mean) of `g` over `periods` periods of `f`, `v ≈ mean + a·sin ωt +
/// b·cos ωt`, from `n` calls per period (uniform samples: exact for harmonics below n/2).
fn fourier(s: &mut Simulator, f: f64, periods: usize, n: usize, g: impl Fn(&Simulator) -> f64) -> (f64, f64, f64) {
    let (mut a, mut b, mut m) = (0.0, 0.0, 0.0);
    let dt = 1.0 / (f * n as f64);
    for _ in 0..periods * n {
        s.step(dt).unwrap();
        let (v, ph) = (g(s), TAU * f * s.time());
        (a, b, m) = (a + v * ph.sin(), b + v * ph.cos(), m + v);
    }
    let k = (periods * n) as f64;
    (2.0 * a / k, 2.0 * b / k, m / k)
}
/// Complex ratio (re, im) of the phasors at `f` of `out` over `inp`, over `periods` periods.
fn phasor_ratio(s: &mut Simulator, f: f64, periods: usize, out: impl Fn(&Simulator) -> f64, inp: impl Fn(&Simulator) -> f64) -> (f64, f64) {
    let n = 200;
    let (mut p, mut q) = ([0.0; 2], [0.0; 2]);
    for _ in 0..periods * n {
        s.step(1.0 / (f * n as f64)).unwrap();
        let ph = TAU * f * s.time();
        let (o, i) = (out(s), inp(s));
        // Phasor of a·sin + b·cos: b − j·a.
        p = [p[0] + o * ph.cos(), p[1] - o * ph.sin()];
        q = [q[0] + i * ph.cos(), q[1] - i * ph.sin()];
    }
    let d = q[0] * q[0] + q[1] * q[1];
    ((p[0] * q[0] + p[1] * q[1]) / d, (p[1] * q[0] - p[0] * q[1]) / d)
}
/// Times of the upward crossings of `level` by `g`, sampled after each call of `dt` until `t_end`
/// (linear interpolation between samples).
fn crossings(s: &mut Simulator, dt: f64, t_end: f64, level: f64, g: impl Fn(&Simulator) -> f64) -> Vec<f64> {
    let (mut out, mut prev) = (vec![], (s.time(), g(s)));
    while s.time() < t_end {
        s.step(dt).unwrap();
        let cur = (s.time(), g(s));
        if prev.1 < level && cur.1 >= level {
            out.push(prev.0 + (cur.0 - prev.0) * (level - prev.1) / (cur.1 - prev.1));
        }
        prev = cur;
    }
    out
}

// ---------------------------------------------------------------------------------------------
// 1. Op-amps
// ---------------------------------------------------------------------------------------------

/// Inverting ×−10 (1 k / 10 k) and non-inverting ×11 (10 k / 1 k), 0.5 V peak 1 kHz in. The
/// closed-loop gain with open-loop gain A is G_ideal/(1 + (1 + Rf/Ri)/A): −10/(1 + 11/A) and
/// 11/(1 + 11/A) (the 1 Ω output resistance is divided by the loop gain: < 1e-6). Checked at every
/// call (the circuit is resistive: V(out) = G·V(in) at each instant), within 1e-4 relative.
#[test]
fn opamp_inverting_and_non_inverting_gain() {
    for (name, op, _) in opamps() {
        let a = gain_of(&op);
        let inv = with_op(&op, ["0", "n", "out"], &[(sine(0.5, 1e3), &["in", "0"]), (res(1e3), &["in", "n"]), (res(1e4), &["n", "out"])]);
        let non = with_op(&op, ["in", "n", "out"], &[(sine(0.5, 1e3), &["in", "0"]), (res(1e3), &["n", "0"]), (res(1e4), &["n", "out"])]);
        for (c, g) in [(inv, -10.0 / (1.0 + 11.0 / a)), (non, 11.0 / (1.0 + 11.0 / a))] {
            let o = c.components.iter().position(|p| matches!(p.kind, Kind::OpAmp { .. } | Kind::OpAmp5 { .. })).unwrap();
            for dt in DTS {
                let mut s = Simulator::new(&c).unwrap();
                run_to(&mut s, 1e-3, dt);
                let mut worst: f64 = 0.0;
                for _ in 0..100 {
                    s.step(1e-5).unwrap();
                    let (vi, vo) = (s.pin_voltage(0, 0), s.pin_voltage(o, 2));
                    worst = worst.max((vo - g * vi).abs());
                }
                println!("{name} G {g:.4}, dt {dt:e}: worst |Vo − G·Vi| {worst:.2e} V");
                assert!(worst < 1e-4 * g.abs() * 0.5, "{name} gain {g} dt {dt}: error {worst} V");
            }
        }
    }
}

/// Inverting ×−10 driven with 2 V peak: the output clips at the rails, ±15 V for the ideal-supply
/// op-amp (its tanh reaches 15·tanh(huge)), ±12 V for the powered parts on ±12 V, within 10 mV;
/// it never overshoots a rail by more than 1 mV. Below the knee (|V(in)| < 1 V) it is still ×−10 within 0.2 %.
#[test]
fn opamp_output_saturates_at_the_rails() {
    for (name, op, rail) in opamps() {
        let c = with_op(&op, ["0", "n", "out"], &[(sine(2.0, 1e3), &["in", "0"]), (res(1e3), &["in", "n"]), (res(1e4), &["n", "out"])]);
        let o = c.components.len() - if rail == 15.0 { 2 } else { 4 };
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 1e-3, dt);
            let (mut lo, mut hi) = (f64::MAX, f64::MIN);
            for _ in 0..200 {
                s.step(5e-6).unwrap();
                let (vi, vo) = (s.pin_voltage(0, 0), s.pin_voltage(o, 2));
                (lo, hi) = (lo.min(vo), hi.max(vo));
                // The tanh output stage softens the open-loop gain toward the rails: 0.1 % at 60 %.
                if vi.abs() < 1.0 {
                    assert!((vo + 10.0 * vi).abs() < 2e-3 * vo.abs().max(1.0), "{name}: linear region {vo} at {vi}");
                }
            }
            println!("{name} dt {dt:e}: output {lo:.4} … {hi:.4} V");
            assert!(hi <= rail + 1e-3 && hi > rail - 0.01 && lo >= -rail - 1e-3 && lo < -rail + 0.01, "{name} dt {dt}: {lo} … {hi}");
        }
    }
}

/// Inverting integrator, R 10 k, C 10 nF, 1 V peak 1 kHz in from t = 0 (capacitor empty):
/// V(out) = −1/(RC)·∫sin ωt = (1/(ωRC))·(cos ωt − 1): amplitude 1/(ωRC) = 1.5915 V, leading the
/// input by 90° (all cosine, no sine), mean −1.5915 V. The open-loop gain leaks the capacitor with
/// time constant A·RC = 10 s: negligible over 5 ms. Within 0.5 % (amplitude, mean) and 0.3°.
#[test]
fn opamp_integrator_amplitude_and_phase() {
    let (r, cf, f) = (1e4, 1e-8, 1e3);
    let amp = 1.0 / (TAU * f * r * cf);
    for (name, op, _) in opamps() {
        let c = with_op(&op, ["0", "n", "out"], &[(sine(1.0, f), &["in", "0"]), (res(r), &["in", "n"]), (cap(cf), &["n", "out"])]);
        let o = c.components.iter().position(|p| matches!(p.kind, Kind::OpAmp { .. } | Kind::OpAmp5 { .. })).unwrap();
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 2e-3, dt);
            let (a, b, m) = fourier(&mut s, f, 3, 200, |s| s.pin_voltage(o, 2));
            let ph = a.atan2(b).to_degrees(); // 0 = pure cosine (+90° on the input sine)
            println!("{name} dt {dt:e}: sin {a:.5}, cos {b:.5} (want {amp:.5}), mean {m:.5}, phase error {ph:.3}°");
            assert!(close(b, amp, 5e-3) && ph.abs() < 0.3 && close(m, -amp, 5e-3), "{name} dt {dt}: {a} {b} {m}");
        }
    }
}

/// Unity-gain Sallen-Key low-pass, R1 = R2 = 10 k, C1 (to the output) 20 nF, C2 (to ground)
/// 10 nF: f0 = 1/(2π·R·√(C1·C2)) = 1125.4 Hz, Q = √(C1·C2)/(2·C2) = 0.7071 (Butterworth). At f0 the
/// gain is Q = −3.01 dB and the phase −90°: 1 V peak sine in → −0.7071·cos ωt out. Within 0.5 %.
#[test]
fn sallen_key_low_pass_minus_3db_at_fc() {
    let (r, c1, c2): (f64, f64, f64) = (1e4, 2e-8, 1e-8);
    let f0 = 1.0 / (TAU * r * (c1 * c2).sqrt());
    for (name, op, _) in opamps() {
        let c = with_op(&op, ["b", "out", "out"], &[(sine(1.0, f0), &["in", "0"]), (res(r), &["in", "a"]), (res(r), &["a", "b"]), (cap(c1), &["a", "out"]), (cap(c2), &["b", "0"])]);
        let o = c.components.iter().position(|p| matches!(p.kind, Kind::OpAmp { .. } | Kind::OpAmp5 { .. })).unwrap();
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 10e-3, dt);
            let (a, b, _) = fourier(&mut s, f0, 3, 200, |s| s.pin_voltage(o, 2));
            let (g, ph) = ((a * a + b * b).sqrt(), b.atan2(a).to_degrees());
            println!("{name} dt {dt:e}: gain {g:.5} ({:.3} dB), phase {ph:.3}°", 20.0 * g.log10());
            assert!(close(g, 0.5f64.sqrt(), 5e-3) && (ph + 90.0).abs() < 0.5, "{name} dt {dt}: {g} {ph}");
        }
    }
}

/// Inverting Schmitt trigger: 10 V peak 50 Hz into in−, in+ = V(out)·R2/(R1 + R2) with R1 20 k
/// (output to in+), R2 10 k (in+ to ground). The output flips when the input crosses
/// ±V_sat·R2/(R1 + R2) = ±4 V (ideal supply: ±5 V). Each flip is bracketed by the input at the
/// calls before and after it (tolerance 20 mV).
#[test]
fn schmitt_trigger_thresholds() {
    for (name, op, rail) in opamps() {
        let c = with_op(&op, ["p", "in", "out"], &[(sine(10.0, 50.0), &["in", "0"]), (res(2e4), &["out", "p"]), (res(1e4), &["p", "0"])]);
        let o = c.components.iter().position(|p| matches!(p.kind, Kind::OpAmp { .. } | Kind::OpAmp5 { .. })).unwrap();
        let th = rail / 3.0;
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 20e-3, dt);
            let mut prev = (s.pin_voltage(0, 0), s.pin_voltage(o, 2));
            let mut flips = 0;
            while s.time() < 60e-3 {
                s.step(dt).unwrap();
                let cur = (s.pin_voltage(0, 0), s.pin_voltage(o, 2));
                assert!(cur.1.abs() > rail - 0.05, "{name} dt {dt}: output {} between the rails", cur.1);
                if cur.1.signum() != prev.1.signum() {
                    flips += 1;
                    // High → low when the input rises through +th, low → high when it falls through −th.
                    let want = if cur.1 < 0.0 { th } else { -th };
                    let (lo, hi) = (prev.0.min(cur.0), prev.0.max(cur.0));
                    println!("{name} dt {dt:e}: flip to {:.2} V with V(in) {:.4} → {:.4}, threshold {want}", cur.1, prev.0, cur.0);
                    assert!(lo - 0.02 <= want && want <= hi + 0.02, "{name} dt {dt}: flip between {lo} and {hi}, want {want}");
                }
                prev = cur;
            }
            assert_eq!(flips, 4, "{name} dt {dt}");
        }
    }
}

/// Wien-bridge oscillator: R 10 k in series with C 10 nF from the output to in+, R 10 k ‖ C 10 nF
/// from in+ to ground, non-inverting gain 1 + 22 k/10 k = 3.2 (> 3: starts, clips softly at the
/// rails). f0 = 1/(2πRC) = 1591.5 Hz. Kicked by stepping the bottom of the gain divider by 0.1 V.
/// The period, averaged over 20 cycles after 20 ms, within 5 % of 1/f0.
#[test]
fn wien_bridge_oscillator_frequency() {
    let (r, cc) = (1e4, 1e-8);
    let f0 = 1.0 / (TAU * r * cc);
    for (name, op, _) in opamps() {
        let c = with_op(&op, ["p", "n", "out"], &[(res(r), &["out", "m"]), (cap(cc), &["m", "p"]), (res(r), &["p", "0"]), (cap(cc), &["p", "0"]), (res(2.2e4), &["out", "n"]), (res(1e4), &["n", "k"]), (dc(0.1), &["k", "0"])]);
        for dt in DTS {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 1e-4, dt.min(1e-5));
            s.update_params(&with_kind(&c, 6, dc(0.0)));
            run_to(&mut s, 20e-3, dt);
            let x = crossings(&mut s, dt.min(2e-5), 40e-3, 0.0, |s| s.pin_voltage(7, 2));
            assert!(x.len() > 10, "{name} dt {dt}: {} crossings", x.len());
            let f = (x.len() - 1) as f64 / (x[x.len() - 1] - x[0]);
            println!("{name} dt {dt:e}: {f:.1} Hz (f0 {f0:.1})");
            assert!(close(f, f0, 0.05), "{name} dt {dt}: {f} Hz vs {f0}");
        }
    }
}

// ---------------------------------------------------------------------------------------------
// 2. BJT
// ---------------------------------------------------------------------------------------------

/// BC547B common-emitter, 12 V, divider 47 k/10 k, RC 2.2 k, RE 470 Ω (unbypassed), 10 mV peak
/// 1 kHz into the base through 0.47 µF, measured after 40 ms (at power-on, τ ≈ 0.47 µF × 7.8 k =
/// 3.7 ms would have to settle first). Q-point: I_C ≈ (V_TH −
/// V_BE)/(RE + R_TH/β) with V_TH = 2.105 V, R_TH = 8.25 k: within 3 % (V_BE 0.65); V_CE = Vcc −
/// I_C·RC − I_E·RE within 1e-3. Gain V(C)/V(B): −gm·RC/(1 + gm·RE·(β+1)/β), gm = I_C/VT from the
/// simulated Q-point (≈ −RC/RE = −4.68, less re), within 1 %, in phase opposition (±0.6°).
#[test]
fn bjt_common_emitter_q_point_and_gain() {
    let (vcc, r1, r2, rc, re) = (12.0, 47e3, 10e3, 2.2e3, 470.0);
    let c = ckt(&[(sine(0.01, 1e3), &["in", "0"]), (cap(4.7e-7), &["in", "b"]), (dc(vcc), &["vcc", "0"]), (res(r1), &["vcc", "b"]), (res(r2), &["b", "0"]), (res(rc), &["vcc", "c"]), (res(re), &["e", "0"]), (part("BC547"), &["c", "b", "e"]), (Kind::Ground, &["0"])]);
    let bf = 294.3;
    let (vth, rth) = (vcc * r2 / (r1 + r2), r1 * r2 / (r1 + r2));
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 40e-3, dt);
        // Q-point: the signal is 10 mV, so take the mean over a period.
        let (_, _, ic) = fourier(&mut s, 1e3, 1, 200, |s| s.pin_current(7, 0));
        let (_, _, vce) = fourier(&mut s, 1e3, 1, 200, |s| s.pin_voltage(7, 0) - s.pin_voltage(7, 2));
        let ic_est = (vth - 0.65) / (re + rth / bf);
        assert!(close(ic, ic_est, 0.03) && close(vce, vcc - ic * rc - ic * (1.0 + 1.0 / bf) * re, 1e-3), "Q-point {ic} A (est {ic_est}), VCE {vce}");
        let gm = ic / VT;
        let want = -gm * rc / (1.0 + gm * re * (bf + 1.0) / bf);
        let (g, gi) = phasor_ratio(&mut s, 1e3, 2, |s| s.pin_voltage(7, 0), |s| s.pin_voltage(7, 1));
        println!("dt {dt:e}: I_C {:.4} mA, VCE {vce:.3} V, gain {g:.4} {gi:+.4}j, small-signal {want:.4}", ic * 1e3);
        assert!(close(g, want, 0.01) && gi.abs() < 0.01 * g.abs(), "dt {dt}: gain {g} {gi}j vs {want}");
    }
}

/// The common-emitter stage above with 10 µF coupling and a 10 µF emitter bypass (time constants
/// 20 ms to 80 ms: at power-on the stage looks dead for a long while). Started from the operating
/// point, it is biased at t = 0: I_C within 3 % of the estimate above before any step. The gain
/// V(C)/V(B) of a 1 mV peak 1 kHz input (|G| ≈ 116, the bypass is 16 Ω at 1 kHz) is within 20 % of
/// the settled one (after 0.3 s) over the first cycle, where the bypass still answers the signal's
/// onset (τ ≈ 10 µF × 34 Ω = 0.34 ms), and within 1 % from the second. At power-on, I_C starts at 0.
#[test]
fn bjt_common_emitter_with_bypass_is_biased_at_t0() {
    let (vcc, r1, r2, rc, re) = (12.0, 47e3, 10e3, 2.2e3, 470.0);
    let c = ckt(&[(sine(1e-3, 1e3), &["in", "0"]), (cap(1e-5), &["in", "b"]), (dc(vcc), &["vcc", "0"]), (res(r1), &["vcc", "b"]), (res(r2), &["b", "0"]), (res(rc), &["vcc", "c"]), (res(re), &["e", "0"]), (cap(1e-5), &["e", "0"]), (part("BC547"), &["c", "b", "e"]), (Kind::Ground, &["0"])]);
    let (vth, rth) = (vcc * r2 / (r1 + r2), r1 * r2 / (r1 + r2));
    let ic_est = (vth - 0.65) / (re + rth / 294.3);
    assert!(Simulator::with_start(&c, Start::PowerOn).unwrap().pin_current(8, 0).abs() < 1e-6 * ic_est);
    let mut s = Simulator::new(&c).unwrap();
    let ic = s.pin_current(8, 0);
    assert!(close(ic, ic_est, 0.03), "I_C(0) {ic} A vs {ic_est}");
    let gain = |s: &mut Simulator| phasor_ratio(s, 1e3, 1, |s| s.pin_voltage(8, 0), |s| s.pin_voltage(8, 1));
    let cycles = [gain(&mut s), gain(&mut s)];
    run_to(&mut s, 0.3, 1e-4);
    let settled = gain(&mut s);
    let err = |g: (f64, f64)| (g.0 - settled.0).hypot(g.1 - settled.1) / settled.0.hypot(settled.1);
    println!("I_C(0) {:.4} mA (est {:.4}), gain cycles {cycles:.2?} settled {settled:.2?}, errors {:.4} {:.4}", ic * 1e3, ic_est * 1e3, err(cycles[0]), err(cycles[1]));
    assert!(settled.0.hypot(settled.1) > 50.0 && err(cycles[0]) < 0.2 && err(cycles[1]) < 0.01, "cycles {cycles:?} vs settled {settled:?}");
}

/// Oscillators started from the operating point, an unstable equilibrium, with no kick: only the
/// 10 nV nudge of the capacitors (`Simulator::perturb`) starts them, as noise does a real circuit.
/// Wien bridge (as above, loop gain 3.2/3) and BJT astable at their frequencies within 5 %; the
/// 555 test (`timer555_astable_frequency`) already starts from the operating point.
#[test]
fn oscillators_start_from_the_operating_point_without_a_kick() {
    let (r, cc) = (1e4, 1e-8);
    let f0 = 1.0 / (TAU * r * cc);
    let c = with_op(&part("TL072"), ["p", "n", "out"], &[(res(r), &["out", "m"]), (cap(cc), &["m", "p"]), (res(r), &["p", "0"]), (cap(cc), &["p", "0"]), (res(2.2e4), &["out", "n"]), (res(1e4), &["n", "0"])]);
    let mut s = Simulator::new(&c).unwrap();
    assert!(s.pin_voltage(6, 2).abs() < 0.1, "not at the operating point: {}", s.pin_voltage(6, 2));
    run_to(&mut s, 0.1, 1e-4);
    let x = crossings(&mut s, 2e-5, 0.12, 0.0, |s| s.pin_voltage(6, 2));
    let f = (x.len() - 1) as f64 / (x[x.len() - 1] - x[0]);
    println!("Wien: {f:.1} Hz (f0 {f0:.1}), {} crossings", x.len());
    assert!(x.len() > 20 && close(f, f0, 0.05), "Wien: {f} Hz vs {f0}");

    let (vcc, rb, cc) = (9.0, 47e3, 1e-8);
    let c = ckt(&[(dc(vcc), &["vcc", "0"]), (res(1e3), &["vcc", "c1"]), (res(1e3), &["vcc", "c2"]), (res(rb), &["vcc", "b1"]), (res(rb), &["vcc", "b2"]), (cap(cc), &["c1", "b2"]), (cap(cc), &["c2", "b1"]), (part("BC547"), &["c1", "b1", "0"]), (part("BC547"), &["c2", "b2", "0"]), (Kind::Ground, &["0"])]);
    let half = rb * cc * ((2.0 * vcc - 0.65 - 0.05) / (vcc - 0.65)).ln();
    let mut s = Simulator::new(&c).unwrap();
    run_to(&mut s, 5e-3, 1e-4);
    let x = crossings(&mut s, 2e-6, 15e-3, vcc / 2.0, |s| s.pin_voltage(7, 0));
    let t = (x[x.len() - 1] - x[0]) / (x.len() - 1) as f64;
    println!("astable: period {:.1} µs, want {:.1} µs", t * 1e6, 2e6 * half);
    assert!(x.len() > 5 && close(t, 2.0 * half, 0.05), "astable: {t} vs {}", 2.0 * half);
}

/// 2N2222 emitter follower, 12 V, base held by a 1 V peak sine on 6 V DC through nothing (ideal
/// drive), RE 1 k to ground: V(E) = V(B) − V_BE, I_E ≈ 5.3 mA; small-signal gain
/// RE/(RE + re), re = VT/I_C ≈ 4.9 Ω: 0.995, within 0.2 %. V_BE within 0.55…0.75 V.
#[test]
fn bjt_emitter_follower() {
    let c = ckt(&[(Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0, offset: 6.0, freq: 1e3, duty: 0.5, phase_deg: 0.0 }, &["b", "0"]), (dc(12.0), &["vcc", "0"]), (part("2N2222"), &["vcc", "b", "e"]), (res(1e3), &["e", "0"]), (Kind::Ground, &["0"])]);
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        let vbe = 6.0 - s.pin_voltage(2, 2);
        let ic = s.pin_current(2, 0);
        let want = 1e3 / (1e3 + VT / (ic * 201.0 / 200.0));
        run_to(&mut s, 2e-3, dt);
        let (a, _, m) = fourier(&mut s, 1e3, 2, 200, |s| s.pin_voltage(2, 2));
        println!("dt {dt:e}: V_BE {vbe:.4}, gain {a:.5} (want ≈ {want:.5}), mean {m:.4}");
        assert!((0.55..0.75).contains(&vbe) && (a - want).abs() < 2e-3 && (m - (6.0 - vbe)).abs() < 5e-3, "dt {dt}: {vbe} {a} {m}");
    }
}

/// Class-AB push-pull, BD139/BD140 on ±12 V, bases biased one 1N4148 drop each side of the input
/// (1 k to each rail), 100 Ω load; 5 V peak 1 kHz in. The two V_BE are spanned by two diode drops,
/// so there is no crossover dead band: the output follows the input within 0.15 V at every call
/// (the difference V_D − V_BE moves with the load current), and the fundamental gain is ≥ 0.97.
#[test]
fn class_ab_push_pull_follows_input() {
    let c = ckt(&[
        (sine(5.0, 1e3), &["in", "0"]),
        (dc(12.0), &["vp", "0"]),
        (dc(-12.0), &["vn", "0"]),
        (res(1e3), &["vp", "bh"]),
        (part("1N4148"), &["bh", "in"]),
        (part("1N4148"), &["in", "bl"]),
        (res(1e3), &["bl", "vn"]),
        (part("BD139"), &["vp", "bh", "out"]),
        (part("BD140"), &["vn", "bl", "out"]),
        (res(100.0), &["out", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 2e-3, dt);
        let mut worst: f64 = 0.0;
        for _ in 0..200 {
            s.step(5e-6).unwrap();
            worst = worst.max((s.pin_voltage(9, 0) - s.pin_voltage(0, 0)).abs());
        }
        let (a, _, _) = fourier(&mut s, 1e3, 1, 200, |s| s.pin_voltage(9, 0));
        println!("dt {dt:e}: worst |out − in| {worst:.4} V, gain {:.4}", a / 5.0);
        assert!(worst < 0.15 && a / 5.0 > 0.97, "dt {dt}: {worst} {a}");
    }
}

/// Astable multivibrator, two BC547 on 9 V, RC 1 k, RB 47 k, C 10 nF (cross-coupled). Each half
/// period the base of the off transistor climbs from −(Vcc − V_CEsat − V_BE) toward Vcc through
/// RB: t = RB·C·ln((2·Vcc − V_BE − V_CEsat)/(Vcc − V_BE)) ≈ 0.725·RB·C = 341 µs (0.69·RB·C,
/// the textbook value, ignores V_BE). Kicked by a 10 µs unbalance. Period within 5 % of 2·t.
#[test]
fn bjt_astable_multivibrator_frequency() {
    let (vcc, rb, cc) = (9.0, 47e3, 1e-8);
    let c = ckt(&[
        (dc(vcc), &["vcc", "0"]),
        (res(1e3), &["vcc", "c1"]),
        (res(1e3), &["vcc", "c2"]),
        (res(rb), &["vcc", "b1"]),
        (res(rb), &["vcc", "b2"]),
        (cap(cc), &["c1", "b2"]),
        (cap(cc), &["c2", "b1"]),
        (part("BC547"), &["c1", "b1", "0"]),
        (part("BC547"), &["c2", "b2", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    let half = rb * cc * ((2.0 * vcc - 0.65 - 0.05) / (vcc - 0.65)).ln();
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        s.update_params(&with_kind(&c, 3, res(rb / 4.0)));
        run_to(&mut s, 1e-5, 1e-6);
        s.update_params(&c);
        run_to(&mut s, 5e-3, dt);
        let x = crossings(&mut s, dt.min(2e-6), 15e-3, vcc / 2.0, |s| s.pin_voltage(7, 0));
        assert!(x.len() > 5, "dt {dt}: {} cycles", x.len());
        let t = (x[x.len() - 1] - x[0]) / (x.len() - 1) as f64;
        println!("dt {dt:e}: period {:.1} µs, want {:.1} µs (0.69·RB·C ×2: {:.1})", t * 1e6, 2e6 * half, 2e6 * LN_2 * rb * cc);
        assert!(close(t, 2.0 * half, 0.05), "dt {dt}: {t} vs {}", 2.0 * half);
    }
}

// ---------------------------------------------------------------------------------------------
// 3. FETs
// ---------------------------------------------------------------------------------------------

/// 2N7000 common-source, 12 V, gate divider 100 k/27 k (2.551 V), RD 470 Ω, source grounded;
/// 10 mV peak 1 kHz through 0.1 µF (bias settled first: τ = 0.1 µF × 21 k = 2.1 ms; 25 ms).
/// Square law: I_D = k/2·(V_GS − Vth)² = 10.69 mA, V_D = 6.98 V (saturation), within 1e-4. The
/// fundamental of a square law is exactly gm·v: gain V(D)/V(G) = −gm·RD, gm = k·(V_GS − Vth) =
/// 47.4 mS: −22.27, within 0.5 %.
#[test]
fn mosfet_common_source_q_point_and_gain() {
    let (vth, k) = match part("2N7000") {
        Kind::NMos { vth, k, .. } => (vth, k),
        k => panic!("{k:?}"),
    };
    let c = ckt(&[(sine(0.01, 1e3), &["in", "0"]), (cap(1e-7), &["in", "g"]), (dc(12.0), &["vdd", "0"]), (res(1e5), &["vdd", "g"]), (res(2.7e4), &["g", "0"]), (res(470.0), &["vdd", "d"]), (part("2N7000"), &["d", "g", "0"]), (Kind::Ground, &["0"])]);
    let vg = 12.0 * 27.0 / 127.0;
    let (id, gm) = (k / 2.0 * (vg - vth).powi(2), k * (vg - vth));
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 25e-3, dt);
        // The square law also rectifies: mean I_D = k/2·(V_ov² + v²/2) for a v peak gate signal.
        let (vga, _, _) = fourier(&mut s, 1e3, 1, 200, |s| s.pin_voltage(6, 1));
        let (_, _, i) = fourier(&mut s, 1e3, 1, 200, |s| s.pin_current(6, 0));
        let id = id + k / 4.0 * vga * vga;
        let (g, gi) = phasor_ratio(&mut s, 1e3, 2, |s| s.pin_voltage(6, 0), |s| s.pin_voltage(6, 1));
        println!("dt {dt:e}: I_D {:.4} mA (want {:.4}), gain {g:.3} {gi:+.4}j (want {:.3})", i * 1e3, id * 1e3, -gm * 470.0);
        assert!(close(i, id, 1e-4) && close(g, -gm * 470.0, 5e-3) && gi.abs() < 5e-3 * g.abs(), "dt {dt}: {i} {g} {gi}");
    }
}

/// N-JFET self-biased common-source (IDSS 10 mA, VP −2 V), 15 V, RD 1 k, RS 100 Ω bypassed by
/// 10 µF, gate to ground through 1 M; 10 mV peak 1 kHz in through 1 µF. Q-point: I_D =
/// IDSS·(1 − V_GS/VP)² with V_GS = −I_D·RS: 5.359 mA (quadratic), within 1e-4, after the bypass
/// capacitor has charged (τ ≈ 10 µF × (RS ‖ 1/gm) = 0.6 ms; 10 ms). gm = 2·IDSS/|VP|·(1 −
/// V_GS/VP) = 7.32 mS; gain V(D)/V(G) = −gm·RD/(1 + gm·Zs), Zs = RS ‖ 10 µF at 1 kHz (complex),
/// within 1 % in magnitude and 0.6° in phase.
#[test]
fn jfet_common_source_q_point_and_gain() {
    let (idss, vp, rd, rs, cs) = (0.01, -2.0, 1e3, 100.0, 1e-5);
    let c = ckt(&[(sine(0.01, 1e3), &["in", "0"]), (cap(1e-6), &["in", "g"]), (res(1e6), &["g", "0"]), (dc(15.0), &["vdd", "0"]), (res(rd), &["vdd", "d"]), (Kind::NJfet { idss, vp }, &["d", "g", "s"]), (res(rs), &["s", "0"]), (cap(cs), &["s", "0"]), (Kind::Ground, &["0"])]);
    // I = IDSS·(1 + I·RS/VP)²: the root with V_GS above VP.
    let id = bisect(0.0, -vp / rs, |i| idss * (1.0 + i * rs / vp).powi(2) - i);
    let gm = 2.0 * idss / -vp * (1.0 - (-id * rs) / vp);
    // Zs = RS/(1 + jωRS·C); G = −gm·RD/(1 + gm·Zs).
    let w = TAU * 1e3 * rs * cs;
    let (zr, zi) = (rs / (1.0 + w * w), -rs * w / (1.0 + w * w));
    let (dr, di) = (1.0 + gm * zr, gm * zi);
    let want = (-gm * rd * dr / (dr * dr + di * di), gm * rd * di / (dr * dr + di * di));
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 10e-3, dt);
        let (_, _, i) = fourier(&mut s, 1e3, 1, 200, |s| s.pin_current(5, 0));
        let (g, gi) = phasor_ratio(&mut s, 1e3, 2, |s| s.pin_voltage(5, 0), |s| s.pin_voltage(5, 1));
        println!("dt {dt:e}: I_D {:.4} mA (want {:.4}), gain {g:.3} {gi:+.3}j (want {:.3} {:+.3}j)", i * 1e3, id * 1e3, want.0, want.1);
        let (mg, mw) = ((g * g + gi * gi).sqrt(), (want.0 * want.0 + want.1 * want.1).sqrt());
        assert!(close(i, id, 1e-4) && close(mg, mw, 0.01) && (gi.atan2(g) - want.1.atan2(want.0)).abs() < 0.01, "dt {dt}: {i} {g} {gi}");
    }
}

// ---------------------------------------------------------------------------------------------
// 4. Rectifier
// ---------------------------------------------------------------------------------------------

/// Full-wave bridge of four 1N4007, 12 V rms 50 Hz, 1000 µF ‖ 220 Ω. After the peak V_m the
/// capacitor discharges as V_m·e^(−t/RC) until the rectified source minus the two drops catches up
/// (drops taken at the peak, 12√2 − V_m; at the restart of conduction the diode current, and so
/// the drop, is smaller, so the capacitor is caught up earlier): that exponential is an upper
/// bound of the ripple, reached within 10 %; the rule of thumb I/(2fC) overestimates by 10-20 %.
#[test]
fn full_wave_rectifier_ripple() {
    let (f, cc, r) = (50.0, 1e-3, 220.0);
    let d = || part("1N4007");
    let c = ckt(&[(sine_rms(12.0, f), &["a", "b"]), (d(), &["a", "p"]), (d(), &["b", "p"]), (d(), &["0", "a"]), (d(), &["0", "b"]), (cap(cc), &["p", "0"]), (res(r), &["p", "0"]), (Kind::Ground, &["0"])]);
    let vs = 12.0 * 2f64.sqrt();
    for dt in DTS {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 1.2, dt);
        let v: Vec<f64> = (0..400).map(|_| { s.step(1e-4).unwrap(); s.pin_voltage(5, 0) }).collect();
        let (lo, hi) = v.iter().fold((f64::MAX, f64::MIN), |(l, h), &x| (l.min(x), h.max(x)));
        let mean = v.iter().sum::<f64>() / v.len() as f64;
        // Decay from the peak at t = 0 (source at its crest) until it meets the next half-wave.
        let drop = vs - hi;
        let tm = bisect(0.0, 1.0 / (2.0 * f), |t| hi * (-t / (r * cc)).exp() - (vs * (TAU * f * t).cos().abs() - drop));
        let want = hi * (1.0 - (-tm / (r * cc)).exp());
        let thumb = mean / r / (2.0 * f * cc);
        println!("dt {dt:e}: ripple {:.4} V (want {want:.4}, I/2fC {thumb:.4}), peak {hi:.3}", hi - lo);
        assert!(hi - lo <= want && hi - lo > 0.9 * want && (0.8..1.0).contains(&((hi - lo) / thumb)), "dt {dt}: {} vs {want}", hi - lo);
    }
}
