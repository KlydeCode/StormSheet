//! Classic circuits against analytic solutions: RC/RL/RLC/LC, rectifiers, BJT and op-amp
//! amplifiers, 555, DC motor, transformer, relay timing. Results must not depend on the caller's step.

use crate::testutil::*;
use std::f64::consts::{LN_2, PI, TAU};

/// Samples (time, value) every `dt` over `n` calls.
fn sample(s: &mut Simulator, dt: f64, n: usize, f: impl Fn(&Simulator) -> f64) -> Vec<(f64, f64)> {
    (0..n).map(|_| { s.step(dt).unwrap(); (s.time(), f(s)) }).collect()
}

/// Amplitude of the `freq` component of uniform samples covering whole periods.
fn amplitude(v: &[(f64, f64)], freq: f64) -> f64 {
    let (a, b) = v.iter().fold((0.0, 0.0), |(a, b), &(t, x)| (a + x * (TAU * freq * t).sin(), b + x * (TAU * freq * t).cos()));
    2.0 * a.hypot(b) / v.len() as f64
}

/// x(t) of x' = A·x + b from x0, for a 2×2 A with real distinct eigenvalues (Sylvester's formula:
/// e^(At) and A⁻¹(e^(At) − I) are both c0·I + c1·A).
fn lin2(a: [[f64; 2]; 2], b: [f64; 2], x0: [f64; 2], t: f64) -> [f64; 2] {
    let (tr, det) = (a[0][0] + a[1][1], a[0][0] * a[1][1] - a[0][1] * a[1][0]);
    let disc = (tr * tr / 4.0 - det).sqrt();
    let (l1, l2) = (tr / 2.0 + disc, tr / 2.0 - disc);
    let coef = |f: &dyn Fn(f64) -> f64| ((l1 * f(l2) - l2 * f(l1)) / (l1 - l2), (f(l1) - f(l2)) / (l1 - l2));
    let (e0, e1) = coef(&|l| (l * t).exp());
    let (g0, g1) = coef(&|l| ((l * t).exp() - 1.0) / l);
    let mul = |c0: f64, c1: f64, x: [f64; 2]| [c0 * x[0] + c1 * (a[0][0] * x[0] + a[0][1] * x[1]), c0 * x[1] + c1 * (a[1][0] * x[0] + a[1][1] * x[1])];
    let (p, q) = (mul(e0, e1, x0), mul(g0, g1, b));
    [p[0] + q[0], p[1] + q[1]]
}

#[test]
fn rc_charge_does_not_depend_on_the_step() {
    // 1 V → 1 kΩ → 1 µF, τ = 1 ms: v(τ) = 1 − 1/e within 0.5 %, at τ/2, τ/10 and τ/100 per call,
    // and the three within 1 % of each other.
    let c = ckt(&[(dc(1.0), &["a", "0"]), (res(1e3), &["a", "b"]), (cap(1e-6), &["b", "0"]), (Kind::Ground, &["0"])]);
    let (tau, want) = (1e-3, 1.0 - (-1.0f64).exp());
    let mut got = vec![];
    for div in [2.0, 10.0, 100.0] {
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        run_to(&mut s, tau, tau / div);
        got.push(s.pin_voltage(2, 0));
    }
    println!("RC v(τ) at τ/2, τ/10, τ/100: {got:?}, exact {want}");
    assert!(got.iter().all(|&v| close(v, want, 0.005)), "{got:?} vs {want}");
    let (lo, hi) = got.iter().fold((f64::MAX, f64::MIN), |(l, h), &v| (l.min(v), h.max(v)));
    assert!(hi - lo < 0.01 * want, "{got:?}");
    // A single call of 5τ (far beyond the time constant) still lands on 1 − e⁻⁵.
    let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
    s.step(5.0 * tau).unwrap();
    assert!(close(s.pin_voltage(2, 0), 1.0 - (-5.0f64).exp(), 0.005), "{}", s.pin_voltage(2, 0));
}

#[test]
fn rl_rise_does_not_depend_on_the_step() {
    // 1 V → 100 Ω → 0.1 H, τ = 1 ms: i(τ) = 10 mA·(1 − 1/e) within 0.5 %.
    let c = ckt(&[(dc(1.0), &["a", "0"]), (res(100.0), &["a", "b"]), (Kind::Inductor { henries: 0.1 }, &["b", "0"]), (Kind::Ground, &["0"])]);
    let (tau, want) = (1e-3, 0.01 * (1.0 - (-1.0f64).exp()));
    for div in [2.0, 10.0, 100.0] {
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        run_to(&mut s, tau, tau / div);
        let i = s.pin_current(2, 0);
        assert!(close(i, want, 0.005), "τ/{div}: i(τ) = {i}, want {want}");
    }
}

#[test]
fn rlc_step_response_overshoot_and_damped_frequency() {
    // 1 V step into 20 Ω + 10 mH + 1 µF: ω0 = 10⁴ rad/s, α = R/2L = 1000 /s (ζ = 0.1).
    let (r, l, cf): (f64, f64, f64) = (20.0, 1e-2, 1e-6);
    let (a, w0) = (r / (2.0 * l), 1.0 / (l * cf).sqrt());
    let wd = (w0 * w0 - a * a).sqrt();
    let exact = |t: f64| 1.0 - (-a * t).exp() * ((wd * t).cos() + a / wd * (wd * t).sin());
    let c = ckt(&[(dc(1.0), &["a", "0"]), (res(r), &["a", "b"]), (Kind::Inductor { henries: l }, &["b", "m"]), (cap(cf), &["m", "0"]), (Kind::Ground, &["0"])]);
    let period = TAU / wd;
    // At every call, even 4 per period, the capacitor voltage is within 0.5 % of the step.
    for div in [4.0, 20.0, 200.0] {
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        let worst = sample(&mut s, period / div, 5 * div as usize, |s| s.pin_voltage(3, 0)).iter().map(|&(t, v)| (v - exact(t)).abs()).fold(0.0, f64::max);
        assert!(worst < 0.005, "T/{div}: worst deviation {worst} V");
    }
    // Overshoot e^(−απ/ωd) at t = π/ωd, damped frequency from the crossings of 1 V: within 0.5 %.
    let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
    let v = sample(&mut s, period / 1000.0, 10_000, |s| s.pin_voltage(3, 0) - 1.0);
    let &(tp, peak) = v.iter().take(1000).max_by(|x, y| x.1.total_cmp(&y.1)).unwrap();
    let cross: Vec<f64> = v.windows(2).filter(|w| w[0].1 * w[1].1 < 0.0).map(|w| w[0].0 - w[0].1 * (w[1].0 - w[0].0) / (w[1].1 - w[0].1)).collect();
    let fd = (cross.len() - 1) as f64 / (2.0 * (cross[cross.len() - 1] - cross[0]));
    let os = (-a * PI / wd).exp();
    println!("RLC overshoot {peak} vs {os}, peak at {tp} vs {}, fd {fd} vs {}", PI / wd, wd / TAU);
    assert!(close(peak, os, 0.005) && close(tp, PI / wd, 0.005) && close(fd, wd / TAU, 0.005));
}

#[test]
fn lc_resonance_and_energy_over_1000_periods() {
    // 1 V step into 1 mH + 1 µF: v = 1 − cos ω0t, f0 = 5.03 kHz within 0.5 %. Lossless: the energy
    // ½C(v − 1)² + ½Li² = ½C must neither grow (trapezoidal pumping) nor decay over 1000 periods.
    let (l, cf): (f64, f64) = (1e-3, 1e-6);
    let f0 = 1.0 / (TAU * (l * cf).sqrt());
    let c = ckt(&[(dc(1.0), &["a", "0"]), (Kind::Inductor { henries: l }, &["a", "b"]), (cap(cf), &["b", "0"]), (Kind::Ground, &["0"])]);
    let e0 = 0.5 * cf;
    for div in [10.0, 50.0] {
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        let (mut prev, mut up, mut emin, mut emax) = (-1.0, vec![], f64::MAX, 0.0f64);
        for _ in 0..1000 * div as usize {
            s.step(1.0 / (div * f0)).unwrap();
            let x = s.pin_voltage(2, 0) - 1.0;
            if prev < 0.0 && x >= 0.0 {
                up.push(s.time() - x / (x - prev) / (div * f0));
            }
            prev = x;
            let e = 0.5 * cf * x * x + 0.5 * l * s.pin_current(1, 0).powi(2);
            (emin, emax) = (emin.min(e), emax.max(e));
        }
        let f = (up.len() - 1) as f64 / (up[up.len() - 1] - up[0]);
        println!("LC T/{div}: f {f} vs {f0}, energy {:.6}..{:.6} of ½C", emin / e0, emax / e0);
        assert!(close(f, f0, 0.005), "T/{div}: f {f} vs {f0}");
        assert!(emax < 1.001 * e0 && emin > 0.99 * e0, "T/{div}: energy {emin}..{emax}, want {e0}");
    }
}

/// Steady capacitor-input rectifier over one period: output peak and ripple (V), and the
/// conduction angle per pulse (degrees of the mains cycle while the rectifier current exceeds
/// the load's, i.e. while C charges), from (t, v_out, i_rectifier) samples.
fn rect_measure(v: &[(f64, f64, f64)], r: f64, period: f64, pulses: f64) -> [f64; 3] {
    let (lo, hi) = v.iter().fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x.1), h.max(x.1)));
    let on: f64 = v.windows(2).map(|w| {
        let (a, b, dt) = (w[0].2 - w[0].1 / r, w[1].2 - w[1].1 / r, w[1].0 - w[0].0);
        match (a > 0.0, b > 0.0) {
            (true, true) => dt,
            (true, false) => dt * a / (a - b),
            (false, true) => dt * b / (b - a),
            _ => 0.0,
        }
    }).sum();
    [hi, hi - lo, 360.0 * on / (period * pulses)]
}

/// SPICE diode current (is, n·VT, rs) at terminal voltage u: w + rs·I(w) = u.
fn diode_i(u: f64, is: f64, nvt: f64, rs: f64) -> f64 {
    let i = |w: f64| is * ((w / nvt).exp() - 1.0);
    if rs == 0.0 { i(u) } else { i(bisect(u.min(0.0), u.max(0.0), |w| w + rs * i(w) - u)) }
}

/// The same rectifier integrated independently of the simulator: RK4 at T/10000 of
/// C·v' = i(t, v) − v/R from v = 0, measured over period number `periods`.
fn rect_ref(f: f64, c: f64, r: f64, periods: usize, pulses: f64, i: impl Fn(f64, f64) -> f64) -> [f64; 3] {
    let (n, mut v) = (10_000, 0.0);
    let h = 1.0 / (f * n as f64);
    let dv = |t: f64, v: f64| (i(t, v) - v / r) / c;
    let mut out = vec![];
    for k in 0..periods * n {
        let t = k as f64 * h;
        let k1 = dv(t, v);
        let k2 = dv(t + h / 2.0, v + h / 2.0 * k1);
        let k3 = dv(t + h / 2.0, v + h / 2.0 * k2);
        let k4 = dv(t + h, v + h * k3);
        v += h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        if k + 1 >= (periods - 1) * n {
            out.push((t + h, v, i(t + h, v)));
        }
    }
    rect_measure(&out, r, 1.0 / f, pulses)
}

/// The simulator on the same rectifier: UI-like calls of T/50 up to the last period, sampled at T/4000.
fn rect_sim(c: &Circuit, f: f64, r: f64, periods: usize, pulses: f64, probe: impl Fn(&Simulator) -> (f64, f64)) -> [f64; 3] {
    let mut s = Simulator::new(c).unwrap();
    run_to(&mut s, (periods - 1) as f64 / f, 1.0 / (50.0 * f));
    let mut v = vec![];
    for _ in 0..=4000 {
        let (vo, io) = probe(&s);
        v.push((s.time(), vo, io));
        s.step(1.0 / (4000.0 * f)).unwrap();
    }
    rect_measure(&v, r, 1.0 / f, pulses)
}

/// Simulator vs reference: peak within 0.1 %, ripple and conduction angle within 1 %. And the
/// ripple in closed form, C discharging into R from the peak for the rest of the pulse period:
/// Vpeak·(1 − e^(−(T/p − t_conduction)/RC)), within 2 % (the textbook Vpeak/(p·f·R·C) is its
/// first-order expansion over the whole period, 10 % high here).
fn rect_check(name: &str, sim: [f64; 3], reference: [f64; 3], f: f64, r: f64, c: f64, pulses: f64) {
    let [peak, ripple, angle] = sim;
    let off = 1.0 / (pulses * f) - angle / (360.0 * f);
    let closed = peak * (1.0 - (-off / (r * c)).exp());
    println!("{name}: sim peak {peak:.4} V ripple {ripple:.4} V angle {angle:.2}°, reference {reference:.4?}, closed-form ripple {closed:.4}, textbook {:.4}", peak / (pulses * f * r * c));
    assert!(close(peak, reference[0], 0.001) && close(ripple, reference[1], 0.01) && close(angle, reference[2], 0.01), "{name}: {sim:?} vs {reference:?}");
    assert!(close(ripple, closed, 0.02), "{name}: ripple {ripple} vs {closed}");
}

#[test]
fn diode_drop_of_the_1n4007_model() {
    // 1 A forward: n·VT·ln(1 + 1/IS) + RS·1 A = 0.911 V (part notes: VF 0.91 V at 1 A).
    let Kind::Diode { is, n, rs, .. } = part("1N4007") else { panic!() };
    let c = ckt(&[(Kind::CurrentSource { amps: 1.0 }, &["a", "0"]), (part("1N4007"), &["a", "0"]), (Kind::Ground, &["0"])]);
    let mut s = Simulator::new(&c).unwrap();
    s.step(1e-3).unwrap();
    let (v, want) = (s.pin_voltage(1, 0), n * VT * (1.0 / is).ln_1p() + rs);
    assert!(close(v, want, 1e-4) && close(v, 0.91, 0.01), "{v} vs {want}");
}

#[test]
fn half_wave_rectifier_with_1n4007() {
    // 12 V peak 50 Hz → 1N4007 → 1000 µF ∥ 470 Ω, period 12.
    let Kind::Diode { is, n, rs, .. } = part("1N4007") else { panic!() };
    let (vpk, f, cf, r) = (12.0, 50.0, 1e-3, 470.0);
    let c = ckt(&[(sine(vpk, f), &["a", "0"]), (part("1N4007"), &["a", "o"]), (cap(cf), &["o", "0"]), (res(r), &["o", "0"]), (Kind::Ground, &["0"])]);
    let sim = rect_sim(&c, f, r, 12, 1.0, |s| (s.pin_voltage(2, 0), s.pin_current(1, 0)));
    let reference = rect_ref(f, cf, r, 12, 1.0, |t, v| diode_i(vpk * (TAU * f * t).sin() - v, is, n * VT, rs));
    rect_check("half wave", sim, reference, f, r, cf, 1.0);
}

#[test]
fn bridge_rectifier() {
    // The bridge part (four silicon junctions IS = 1e-14, n = 1): two conduct in series.
    let (vpk, f, cf, r) = (12.0, 50.0, 1e-3, 470.0);
    let c = ckt(&[(sine(vpk, f), &["a", "b"]), (Kind::Bridge, &["a", "b", "o", "0"]), (cap(cf), &["o", "0"]), (res(r), &["o", "0"]), (Kind::Ground, &["0"])]);
    let sim = rect_sim(&c, f, r, 12, 2.0, |s| (s.pin_voltage(2, 0), -s.pin_current(1, 2)));
    let two = |u: f64| diode_i(u, BJT_IS, 2.0 * VT, 0.0);
    let reference = rect_ref(f, cf, r, 12, 2.0, |t, v| two(vpk * (TAU * f * t).sin() - v) + two(-vpk * (TAU * f * t).sin() - v));
    rect_check("bridge", sim, reference, f, r, cf, 2.0);
}

#[test]
fn center_tap_rectifier_with_1n4007() {
    // 24 V peak primary, 2 × 12 V peak secondary halves, one 1N4007 per half.
    let Kind::Diode { is, n, rs, .. } = part("1N4007") else { panic!() };
    let (vpk, f, cf, r) = (12.0, 50.0, 1e-3, 470.0);
    let c = ckt(&[
        (sine(2.0 * vpk, f), &["p", "0"]),
        (Kind::CenterTapTransformer { lp: 1.0, ratio: 0.5 }, &["p", "0", "s1", "0", "s2"]),
        (part("1N4007"), &["s1", "o"]),
        (part("1N4007"), &["s2", "o"]),
        (cap(cf), &["o", "0"]),
        (res(r), &["o", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    let sim = rect_sim(&c, f, r, 12, 2.0, |s| (s.pin_voltage(4, 0), s.pin_current(2, 0) + s.pin_current(3, 0)));
    let d = |u: f64| diode_i(u, is, n * VT, rs);
    let reference = rect_ref(f, cf, r, 12, 2.0, |t, v| d(vpk * (TAU * f * t).sin() - v) + d(-vpk * (TAU * f * t).sin() - v));
    rect_check("centre tap", sim, reference, f, r, cf, 2.0);
}

#[test]
fn bjt_common_emitter_bias_and_gain() {
    // BC547B (SPICE parameters) biased from a 2.1 V / 8.2 kΩ Thévenin source carrying 5 mV peak at
    // 1 kHz, Rc 4.7 kΩ to 12 V, Re 1 kΩ unbypassed.
    let Kind::Npn { beta, is, vaf, .. } = part("BC547") else { panic!() };
    let (vcc, vth, rth, rc, re, vin) = (12.0, 2.1, 8.2e3, 4.7e3, 1e3, 5e-3);
    let c = ckt(&[
        (dc(vcc), &["vcc", "0"]),
        (Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0 * vin, offset: vth, freq: 1e3, duty: 0.5, phase_deg: 0.0 }, &["in", "0"]),
        (res(rth), &["in", "b"]),
        (res(rc), &["vcc", "c"]),
        (part("BC547"), &["c", "b", "e"]),
        (res(re), &["e", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    // Hand calc, textbook: VBE = 0.65 V, IC = β·(Vth − VBE)/(Rth + (β+1)·Re).
    let ic_book = beta * (vth - 0.65) / (rth + (beta + 1.0) * re);
    // Hand calc with the part's own IS and Early voltage: IC = IS·e^(VBE/VT)·(1 + VCB/VAF), IB = IC/(β·(1 + VCB/VAF)).
    let (mut ic, mut vc, mut vb) = (1e-3, vcc, vth);
    for _ in 0..50 {
        let e = 1.0 + (vc - vb) / vaf;
        let ib = ic / (beta * e);
        vb = vth - rth * ib;
        ic = (vb - VT * (ic / (e * is)).ln()) / re * beta * e / (beta * e + 1.0);
        vc = vcc - rc * ic;
    }
    // Small-signal gain: −β·Rc/(Rth + rπ + (β+1)·Re), rπ = β·VT/IC.
    let gain = -beta * rc / (rth + beta * VT / ic + (beta + 1.0) * re);
    for div in [10.0, 100.0] {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 2e-3, 1e-3 / div);
        let (ics, vcs) = ((vcc - s.pin_voltage(3, 1)) / rc, s.pin_voltage(4, 0));
        let v = sample(&mut s, 1e-3 / div, 10 * div as usize, |s| s.pin_voltage(4, 0));
        let av = -amplitude(&v, 1e3) / vin;
        println!("CE T/{div}: IC {ics:.4e} (book {ic_book:.4e}, model {ic:.4e}), VC {vcs:.4} (model {vc:.4}), gain {av:.4} (hand {gain:.4})");
        assert!(close(ics, ic_book, 0.05) && close(ics, ic, 0.005) && close(vcs, vc, 0.005), "bias {ics} {vcs}");
        assert!(close(av, gain, 0.05), "gain {av} vs {gain}");
    }
}

#[test]
fn opamp_inverting_noninverting_and_integrator() {
    // TL072 (open-loop gain A = 2·10⁵) on ±12 V. Closed-loop gains −Rf/Ri and 1 + Rf/Rg, each
    // divided by 1 + (1 + Rf/Ri)/A, within 0.5 %.
    let Kind::OpAmp5 { gain: a } = part("TL072") else { panic!() };
    let amp = |input: Kind, plus: &'static str, minus_to: &'static str, fb: Kind| {
        ckt(&[
            (dc(12.0), &["vp", "0"]),
            (dc(-12.0), &["vn", "0"]),
            (input, &["in", "0"]),
            (res(1e3), &[minus_to, "m"]),
            (fb, &["m", "out"]),
            (part("TL072"), &[plus, "m", "out", "vp", "vn"]),
            (Kind::Ground, &["0"]),
        ])
    };
    let loop_err = 1.0 + 11.0 / a;
    for (name, c, want) in [("inverting", amp(sine(0.5, 1e3), "0", "in", res(1e4)), 10.0 / loop_err), ("non-inverting", amp(sine(0.5, 1e3), "in", "0", res(1e4)), 11.0 / loop_err)] {
        let mut s = Simulator::new(&c).unwrap();
        let v = sample(&mut s, 1e-5, 1000, |s| s.pin_voltage(5, 2));
        let g = amplitude(&v, 1e3) / 0.5;
        assert!(close(g, want, 0.005), "{name}: {g} vs {want}");
    }
    // Integrator: 0.1 V into 1 kΩ, 1 µF feedback: vout = −0.1·t/RC = −100 V/s·t, ramp checked to
    // 50 ms at calls of 1 ms and 10 ms.
    let c = amp(dc(0.1), "0", "in", cap(1e-6));
    for dt in [1e-3, 1e-2] {
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        for t in [0.01, 0.03, 0.05] {
            run_to(&mut s, t, dt);
            assert!(close(s.pin_voltage(5, 2), -100.0 * t, 0.005), "dt {dt}: v({t}) = {}", s.pin_voltage(5, 2));
        }
    }
}

#[test]
fn timer555_astable_frequency() {
    // Ra 1 kΩ, Rb 10 kΩ, C 10 nF at 5 V: f = 1/(ln 2·(Ra + 2Rb)·C) = 6.87 kHz within 3 %, measured
    // over 200 periods at calls of T/3, T/20 and T/200. Exactly, the model's 10 Ω discharge switch
    // also takes Ra's current: C discharges through Rb + Ra∥10 Ω towards Vd = 5 V·10/(Ra + 10),
    // t_low = (Rb + Ra∥10)·C·ln((2/3·5 − Vd)/(1/3·5 − Vd)) (+0.8 % here, as a real 555's
    // saturated discharge transistor does): within 0.5 %.
    let (ra, rb, cf, rd, vcc) = (1e3, 1e4, 1e-8, 10.0, 5.0);
    let want = 1.0 / (LN_2 * (ra + 2.0 * rb) * cf);
    let vd = vcc * rd / (ra + rd);
    let exact = 1.0 / (LN_2 * (ra + rb) * cf + (rb + ra * rd / (ra + rd)) * cf * ((2.0 * vcc / 3.0 - vd) / (vcc / 3.0 - vd)).ln());
    let c = ckt(&[
        (dc(vcc), &["vcc", "0"]),
        (res(ra), &["vcc", "dis"]),
        (res(rb), &["dis", "thr"]),
        (cap(cf), &["thr", "0"]),
        (Kind::Timer555, &["0", "thr", "out", "vcc", "ctl", "thr", "dis", "vcc"]),
        (Kind::Ground, &["0"]),
    ]);
    for div in [3.0, 20.0, 200.0] {
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 2.0 / want, 1.0 / (div * want));
        let v = sample(&mut s, 1.0 / (div * want), (200.0 * div) as usize, |s| s.pin_voltage(4, 2) - 2.0);
        let up: Vec<f64> = v.windows(2).filter(|w| w[0].1 < 0.0 && w[1].1 >= 0.0).map(|w| w[0].0 - w[0].1 * (w[1].0 - w[0].0) / (w[1].1 - w[0].1)).collect();
        let f = (up.len() - 1) as f64 / (up[up.len() - 1] - up[0]);
        println!("555 T/{div}: {f:.1} Hz vs {want:.1} Hz (model-exact {exact:.1} Hz)");
        assert!(close(f, want, 0.03) && close(f, exact, 0.005), "T/{div}: {f} vs {want}, {exact}");
    }
}

#[test]
fn dc_motor_speed_current_and_time_constant() {
    // 6 V into R 2 Ω, L 1 mH, k 0.01 V·s/rad, J 1e-5 kg·m² (τm = J·R/k² = 0.2 s), viscous B = MOTOR_B.
    let (r, l, k, j, v, b): (f64, f64, f64, f64, f64, f64) = (2.0, 1e-3, 0.01, 1e-5, 6.0, MOTOR_B);
    let c = |load: f64| ckt(&[(dc(v), &["a", "0"]), (Kind::DcMotor { ohms: r, henries: l, k, inertia: j, load }, &["a", "0"]), (Kind::Ground, &["0"])]);
    let tau = j * r / (k * k);
    // Exact start-up, [i, ω]' = A·[i, ω] + [V/L, 0], within 0.5 % at calls of τm/2, τm/20, τm/200.
    let a = [[-r / l, -k / l], [k / j, -b / j]];
    for div in [2.0, 20.0, 200.0] {
        let mut s = Simulator::with_start(&c(0.0), Start::PowerOn).unwrap();
        for t in [0.5 * tau, tau, 3.0 * tau] {
            run_to(&mut s, t, tau / div);
            let [i, w] = lin2(a, [v / l, 0.0], [0.0, 0.0], t);
            assert!(close(s.state(1), w, 0.005) && close(s.pin_current(1, 0), i, 0.005), "τ/{div} t {t}: ω {} i {} vs {w} {i}", s.state(1), s.pin_current(1, 0));
        }
    }
    // 63.2 % of the final speed at J·R/k² (+ L/R and the friction: 0.3 % here), within 1 %.
    let mut s = Simulator::with_start(&c(0.0), Start::PowerOn).unwrap();
    let w_end = k * v / (k * k + r * b);
    let wv = sample(&mut s, tau / 200.0, 400, |s| s.state(1) - (1.0 - (-1.0f64).exp()) * w_end);
    let t63 = wv.windows(2).find(|w| w[0].1 < 0.0 && w[1].1 >= 0.0).map(|w| w[0].0 - w[0].1 * (w[1].0 - w[0].0) / (w[1].1 - w[0].1)).unwrap();
    assert!(close(t63, tau, 0.01), "t63 {t63} vs {tau}");
    // No load, settled: ω = (V − R·I0)/k with the no-load current I0 it draws, = kV/(k² + R·B).
    run_to(&mut s, 3.0, 0.01);
    let (w, i0) = (s.state(1), s.pin_current(1, 0));
    println!("motor: ω0 {w} rad/s, I0 {i0} A, t63 {t63} s");
    assert!(close(w, (v - r * i0) / k, 0.001) && close(w, w_end, 0.001), "ω {w} I0 {i0}");
    // Stalled (load torque 0.05 N·m above the starting torque kV/R = 0.03): the shaft stays put, I = V/R.
    let mut s = Simulator::with_start(&c(0.05), Start::PowerOn).unwrap();
    run_to(&mut s, 0.05, 0.01);
    assert!(s.state(1) == 0.0 && close(s.pin_current(1, 0), v / r, 0.001), "stall ω {} I {}", s.state(1), s.pin_current(1, 0));
    // Load torque 0.01 N·m: ω = (kV − R·TL)/(k² + R·B), I = (TL + B·ω)/k.
    let tl = 0.01;
    let mut s = Simulator::with_start(&c(tl), Start::PowerOn).unwrap();
    run_to(&mut s, 3.0, 0.01);
    let w = (k * v - r * tl) / (k * k + r * b);
    assert!(close(s.state(1), w, 0.001) && close(s.pin_current(1, 0), (tl + b * w) / k, 0.001), "loaded ω {} I {}", s.state(1), s.pin_current(1, 0));
}

#[test]
fn transformer_ratio_magnetizing_current_and_power() {
    // 100 V peak 50 Hz primary, Lp 10 H, ratio 0.1 into 10 Ω: secondary 10 V peak; primary current
    // |0.1·Is + Vp/(jωLp)|; power in = power out (the magnetizing current carries none). Within 0.5 %
    // over 10 periods sampled at T/20 and T/200.
    let (vpk, f, lp, n, rl) = (100.0, 50.0, 10.0, 0.1, 10.0);
    let im = vpk / (TAU * f * lp);
    for (load, div) in [(rl, 20.0), (rl, 200.0), (1e9, 20.0)] {
        let c = ckt(&[(sine(vpk, f), &["p", "0"]), (Kind::Transformer { lp, ratio: n }, &["p", "0", "s", "0"]), (res(load), &["s", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run_to(&mut s, 1.0 / f, 1.0 / (div * f));
        let probe = |s: &Simulator| [s.pin_voltage(1, 0), s.pin_current(1, 0), s.pin_voltage(2, 0), s.pin_current(2, 0)];
        let x: Vec<(f64, [f64; 4])> = (0..10 * div as usize).map(|_| { s.step(1.0 / (div * f)).unwrap(); (s.time(), probe(&s)) }).collect();
        let col = |k: usize| x.iter().map(|&(t, p)| (t, p[k])).collect::<Vec<_>>();
        let (vs, ip) = (amplitude(&col(2), f), amplitude(&col(1), f));
        let mean = |a: usize, b: usize| x.iter().map(|(_, p)| p[a] * p[b]).sum::<f64>() / x.len() as f64;
        let (pin, pout) = (mean(0, 1), mean(2, 3));
        let ip_want = (n * n * vpk / load).hypot(im);
        println!("transformer R {load} T/{div}: Vs {vs:.4} Ip {ip:.5} (want {ip_want:.5}) Pin {pin:.4} Pout {pout:.4}");
        assert!(close(vs, n * vpk, 0.005) && close(ip, ip_want, 0.005), "Vs {vs} Ip {ip} vs {ip_want}");
        if load == rl {
            let p = (n * vpk).powi(2) / (2.0 * rl);
            assert!(close(pin, p, 0.005) && close(pout, p, 0.005), "Pin {pin} Pout {pout} vs {p}");
        }
    }
}

#[test]
fn relay_dpdt_pull_in_and_release_times() {
    // G5V-2 12 V coil (288 Ω, 28.8 mH, pull-in 9 V, release at 4.5 V) across 100 µF, fed through
    // 50 Ω from a 0/12 V square at 10 Hz. Exact coil voltage: [v, iL]' with C·v' = (Vs − v)/Rs − iL,
    // L·iL' = v − Rc·iL. The contacts are read through 1 kΩ + 1 µF ∥ 1 kΩ on NO1 (τ = 0.5 ms), which
    // dates the switching between calls: closed, f = 2.5·(1 − e^(−(t − t_on)/τ)); open again,
    // f = 2.5·e^(−(t − t_off)/1 ms). Pull-in and release times within 1 %, at calls of 10 µs, 1 ms, 2.5 ms.
    let part = part("G5V-2 12V");
    let Kind::RelayDpdt { coil_ohms: rc, pull_in, .. } = part else { panic!() };
    let (rs, cf, l) = (50.0, 1e-4, rc * 1e-4);
    let a = [[-1.0 / (rs * cf), -1.0 / cf], [1.0 / l, -rc / l]];
    let t_on = bisect(0.0, 0.05, |t| lin2(a, [12.0 / (rs * cf), 0.0], [0.0, 0.0], t)[0] - pull_in);
    let x50 = lin2(a, [12.0 / (rs * cf), 0.0], [0.0, 0.0], 0.05);
    let t_off = 0.05 + bisect(0.0, 0.05, |t| lin2(a, [0.0, 0.0], x50, t)[0] - 0.5 * pull_in);
    let c = ckt(&[
        (Kind::VoltageSource { wave: Waveform::Square, vpp: 12.0, offset: 6.0, freq: 10.0, duty: 0.5, phase_deg: 0.0 }, &["src", "0"]),
        (res(rs), &["src", "k"]),
        (cap(cf), &["k", "0"]),
        (part, &["k", "0", "v5", "no1", "nc1", "v5", "no2", "nc2"]),
        (dc(5.0), &["v5", "0"]),
        (res(1e3), &["no1", "f"]),
        (res(1e3), &["f", "0"]),
        (cap(1e-6), &["f", "0"]),
        (res(1e3), &["nc1", "0"]),
        (res(1e3), &["no2", "0"]),
        (Kind::Ground, &["0"]),
    ]);
    let tc = 1e3 * 1e3 / 2e3 * 1e-6;
    for dt in [1e-5, 1e-3, 2.5e-3] {
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        let (mut on, mut off) = (None, None);
        while s.time() < 0.09 {
            s.step(dt).unwrap();
            let f = s.pin_voltage(7, 0);
            // Both changeover sets switch together.
            let q = s.state(3) == 1.0;
            assert!(q == (s.pin_voltage(9, 0) > 2.5) && q == (s.pin_voltage(8, 0) < 2.5), "dt {dt}: contact sets disagree at {}", s.time());
            if on.is_none() && f > 0.25 {
                on = Some(s.time() + tc * (1.0 - f / 2.5).ln());
            } else if on.is_some() && off.is_none() && s.time() > 0.05 && !q {
                off = Some(s.time() - 1e-3 * (2.5 / f).ln());
            }
        }
        let (on, off) = (on.unwrap(), off.unwrap());
        println!("relay dt {dt}: pull-in {on:.6} s (exact {t_on:.6}), release {off:.6} s (exact {t_off:.6})");
        assert!(close(on, t_on, 0.01) && close(off - 0.05, t_off - 0.05, 0.01), "dt {dt}: on {on} vs {t_on}, off {off} vs {t_off}");
    }
}
