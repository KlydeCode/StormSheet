//! Power circuits with motors and coils: H-bridge, PWM speed control, inductive kick, and fuzzed
//! hard-switched converters (see `power` for the conventions).

use super::power::*;
use crate::testutil::*;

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
