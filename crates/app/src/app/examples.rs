//! The built-in examples (the list itself lives in `schematic`, whose tests use it too) and the
//! tests that every example simulates and behaves.
pub use schematic::examples::EXAMPLES;

#[cfg(test)]
mod tests {
    use crate::app::*;
    use crate::app::dock::derived;

    #[test]
    fn derived_quantities() {
        // Every kind: pin indices in range, whatever the values.
        for k in Kind::catalog() {
            let n = k.pin_offsets().len();
            derived(&k, &vec![1.0; n], &vec![1e-3; n], 1.0);
        }
        let get = |rows: Vec<(&str, String)>, l: &str| rows.into_iter().find(|r| r.0.starts_with(l)).unwrap().1;
        // NPN in the active region: C 5 V, B 0.7 V, E 0 V, Ic 1 mA, Ib 10 µA.
        let bjt = || derived(&Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, &[5.0, 0.7, 0.0], &[1e-3, 1e-5, -1.01e-3], 0.0);
        assert_eq!(get(bjt(), "Vbe"), "700 mV");
        assert_eq!(get(bjt(), "Vce"), "5.00 V");
        assert_eq!(get(bjt(), "β"), "100.0");
        // Bridge: 12 V across + / −, 0.5 A leaving by +.
        let br = derived(&Kind::Bridge, &[10.0, -10.0, 12.0, 0.0], &[0.5, -0.5, -0.5, 0.5], 0.0);
        assert_eq!(get(br.clone(), "V DC"), "12.0 V");
        assert_eq!(get(br, "I DC"), "500 mA");
        let rel = derived(&Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, &[12.0, 0.0, 12.0, 12.0], &[0.03, -0.03, 0.1, -0.1], 1.0);
        assert_eq!(get(rel, "Contact"), "COM-NO fermé");
        assert_eq!(amps_in(-2e-3), format!("2.00 mA {}", ph::ARROW_UP));
        assert_eq!(amps_in(0.0), "0 A");
    }

    #[test]
    fn examples_pass_erc_and_simulate() {
        for (name, json) in EXAMPLES {
            let c: Circuit = serde_json::from_str(json).unwrap_or_else(|e| panic!("{name}: {e}"));
            let issues = erc::check(&c);
            assert!(issues.is_empty(), "{name}: {issues:?}");
            let mut sim = Simulator::new(&c).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            for _ in 0..1000 {
                sim.step(1e-5).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            }
            for (ci, k) in c.components.iter().enumerate() {
                for pi in 0..k.pins().len() {
                    assert!(sim.pin_voltage(ci, pi).is_finite() && sim.pin_current(ci, pi).is_finite(), "{name}: non-finite at {ci}.{pi}");
                }
            }
            assert!((sim.time() - 0.01).abs() < 1e-9, "{name}");
        }
    }

    #[test]
    fn examples_behave() {
        let load = |n: usize| serde_json::from_str::<Circuit>(EXAMPLES[n].1).unwrap();
        // Divider: 10 V * 2k / 3k read by the voltmeter.
        let c = load(0);
        let mut sim = Simulator::new(&c).unwrap();
        sim.step(1e-3).unwrap();
        assert!((sim.pin_voltage(2, 0) - sim.pin_voltage(2, 1) - 10.0 * 2.0 / 3.0).abs() < 1e-3);
        // D flip-flop: Q toggles at half the clock rate.
        let c = load(5);
        let mut sim = Simulator::new(&c).unwrap();
        let mut edges = 0;
        let mut last = sim.pin_voltage(1, 2) > 2.5;
        for _ in 0..4000 {
            sim.step(1e-6).unwrap();
            let q = sim.pin_voltage(1, 2) > 2.5;
            edges += (q != last) as u32;
            last = q;
        }
        assert!((3..=9).contains(&edges), "edges = {edges}"); // 4 ms at 1 kHz clock: ~4 Q edges
    }

    /// Runs `n` steps of `dt`, calling `f` after each.
    fn run(c: &Circuit, dt: f64, n: usize, f: &mut dyn FnMut(&Simulator)) -> Simulator {
        let mut s = Simulator::new(c).unwrap();
        for _ in 0..n {
            s.step(dt).unwrap();
            f(&s);
        }
        s
    }

    #[test]
    fn new_component_examples_behave() {
        let load = |n: usize| serde_json::from_str::<Circuit>(EXAMPLES[n].1).unwrap();
        // NE555 astable: f = 1.44 / ((R1 + 2 R2) C) = 686 Hz, within 10 %.
        let (mut edges, mut first, mut last, mut prev) = (0, 0.0, 0.0, false);
        run(&load(7), 1e-6, 20_000, &mut |s| {
            let hi = s.pin_voltage(1, 2) > 2.5;
            if hi && !prev && s.time() > 2e-3 {
                if edges == 0 {
                    first = s.time();
                }
                last = s.time();
                edges += 1;
            }
            prev = hi;
        });
        let f = (edges - 1) as f64 / (last - first);
        assert!(edges >= 8 && (f - 685.7).abs() < 68.6, "555: {edges} edges, {f} Hz");
        // Full-wave bridge + capacitor: 10 V peak minus two diode drops, small ripple.
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        run(&load(8), 1e-5, 10_000, &mut |s| {
            if s.time() > 0.06 {
                (lo, hi) = (lo.min(s.pin_voltage(2, 0)), hi.max(s.pin_voltage(2, 0)));
            }
        });
        assert!(lo > 7.0 && hi < 9.0 && hi - lo < 1.5, "rectifier: {lo}..{hi}");
        // 7805 behind transformer + bridge: 5 V output, unregulated input well above dropout.
        let (mut lo, mut hi, mut vin) = (f64::MAX, f64::MIN, f64::MAX);
        run(&load(9), 1e-5, 20_000, &mut |s| {
            if s.time() > 0.1 {
                (lo, hi, vin) = (lo.min(s.pin_voltage(4, 2)), hi.max(s.pin_voltage(4, 2)), vin.min(s.pin_voltage(4, 0)));
            }
        });
        assert!(lo > 4.95 && hi < 5.05 && vin > 7.0, "regulator: out {lo}..{hi}, in min {vin}");
        // Inverting amplifier on +-15 V: gain -3 on 4 V amplitude swings +-12 V (negative half needs the -15 V rail).
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        run(&load(10), 1e-5, 5000, &mut |s| {
            if s.time() > 0.01 {
                (lo, hi) = (lo.min(s.pin_voltage(2, 2)), hi.max(s.pin_voltage(2, 2)));
            }
        });
        assert!((hi - 12.0).abs() < 0.3 && (lo + 12.0).abs() < 0.3, "op-amp: {lo}..{hi}");
        // Relay follows the 5 V control signal; the lamp sees 12 V only while energized.
        let (mut on_max, mut off_max, mut seen) = (0.0f64, 0.0f64, [false; 2]);
        run(&load(11), 1e-4, 4000, &mut |s| {
            let vl = s.pin_voltage(6, 0) - s.pin_voltage(6, 1);
            if s.state(1) == 1.0 {
                (seen[1], on_max) = (true, on_max.max(vl));
            } else {
                (seen[0], off_max) = (true, off_max.max(vl));
            }
        });
        assert!(seen == [true; 2] && on_max > 11.5 && off_max < 0.5, "relay: {seen:?} {on_max} {off_max}");
        // PWM motor: spins, and a lower duty cycle gives a lower speed.
        let speed = |duty: f64| {
            let mut c = load(12);
            if let Kind::VoltageSource { duty: d, .. } = &mut c.components[4].kind {
                *d = duty;
            }
            run(&c, 1e-5, 30_000, &mut |_| {}).state(1)
        };
        let (slow, fast) = (speed(0.3), speed(0.9));
        assert!(slow > 100.0 && fast > slow && fast < 1200.0, "motor: {slow} {fast} rad/s");
        // Thyristor: off, latches on a button press, stays on after release (lamp current above holding).
        let c = load(13);
        let mut s = run(&c, 1e-5, 100, &mut |_| {});
        assert!(s.state(3) == 0.0 && s.pin_voltage(3, 0) > 11.0);
        let mut pressed = c.clone();
        pressed.components[1].kind = Kind::PushButton { pressed: true };
        for (circuit, name) in [(&pressed, "pressed"), (&c, "released")] {
            s.update_params(circuit);
            for _ in 0..1000 {
                s.step(1e-5).unwrap();
            }
            assert!(s.state(3) == 1.0 && s.pin_voltage(3, 0) < 2.0, "thyristor {name}");
        }
        // Comparator + LDR: LED driven in the light, off in the dark.
        let c = load(14);
        let mut s = run(&c, 1e-5, 200, &mut |_| {});
        assert!(s.pin_voltage(4, 2) > 4.0, "bright: {}", s.pin_voltage(4, 2));
        let mut dark = c.clone();
        if let Kind::Ldr { light, .. } = &mut dark.components[2].kind {
            *light = 0.0;
        }
        s.update_params(&dark);
        for _ in 0..200 {
            s.step(1e-5).unwrap();
        }
        assert!(s.pin_voltage(4, 2) < 0.5, "dark: {}", s.pin_voltage(4, 2));
    }

    #[test]
    fn round4_examples_behave() {
        let load = |n: usize| serde_json::from_str::<Circuit>(EXAMPLES[n].1).unwrap();
        // Loaded motor: spins up, steady armature current ≈ load torque / k = 0.3 A (a little more: internal friction).
        let s = run(&load(15), 1e-5, 100_000, &mut |_| {});
        assert!(s.state(2) > 100.0 && (s.pin_current(2, 0).abs() - 0.3).abs() < 0.06, "motor: {} rad/s, {} A", s.state(2), s.pin_current(2, 0));
        // SPDT relay: the NC lamp is lit at rest, the NO lamp once the coil switch closes.
        let c = load(16);
        let mut s = run(&c, 1e-4, 1000, &mut |_| {});
        let lamp = |s: &Simulator, i| s.pin_voltage(i, 0) - s.pin_voltage(i, 1);
        assert!(s.state(2) == 0.0 && lamp(&s, 4) > 11.0 && lamp(&s, 3).abs() < 0.5, "rest: {} {}", lamp(&s, 3), lamp(&s, 4));
        let mut on = c.clone();
        on.components[1].kind = Kind::Switch { closed: true };
        s.update_params(&on);
        for _ in 0..1000 {
            s.step(1e-4).unwrap();
        }
        assert!(s.state(2) == 1.0 && lamp(&s, 3) > 11.0 && lamp(&s, 4).abs() < 0.5, "energized: {} {}", lamp(&s, 3), lamp(&s, 4));
        // Optocoupler: the output node (R2 top) is pulled low while the LED side is driven high.
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        run(&load(17), 1e-5, 2000, &mut |s| (lo, hi) = (lo.min(s.pin_voltage(3, 0)), hi.max(s.pin_voltage(3, 0))));
        assert!(lo < 10.0 && hi > 11.5, "opto: {lo}..{hi}");
        // Ripple counter: Q1 toggles on every clock edge, Q2 at half that rate.
        let (mut t1, mut t2, mut q1, mut q2) = (0, 0, false, false);
        run(&load(18), 1e-4, 10_000, &mut |s| {
            let (a, b) = (s.pin_voltage(1, 2) > 2.5, s.pin_voltage(2, 2) > 2.5);
            (t1, t2, q1, q2) = (t1 + (a != q1) as u32, t2 + (b != q2) as u32, a, b);
        });
        assert!((7..=9).contains(&t1) && (3..=5).contains(&t2), "counter: {t1} {t2}");
        // Noise through RC: the filtered node swings much less than the raw one.
        let (mut raw, mut out) = ((0.0f64, 0.0f64), (0.0f64, 0.0f64));
        run(&load(19), 1e-5, 30_000, &mut |s| {
            if s.time() > 0.05 {
                (raw.0, raw.1) = (raw.0.min(s.pin_voltage(1, 0)), raw.1.max(s.pin_voltage(1, 0)));
                (out.0, out.1) = (out.0.min(s.pin_voltage(2, 0)), out.1.max(s.pin_voltage(2, 0)));
            }
        });
        assert!(raw.1 - raw.0 > 3.0 && out.1 - out.0 < (raw.1 - raw.0) / 3.0, "noise: raw {raw:?} filtered {out:?}");
    }

    #[test]
    fn round5_rails_and_labels_example_behaves() {
        let c: Circuit = serde_json::from_str(EXAMPLES[20].1).unwrap();
        assert!(c.components.iter().any(|k| matches!(k.kind, Kind::Rail { .. })));
        // 12 V rail -> 7805 -> output label "VCC5" -> input label in the other zone: R1 sees 5 V.
        // Sine port -> "SIG" labels -> RC low-pass (1 kΩ, 100 nF, fc = 1.6 kHz): 1 V amplitude * 0.85 at 1 kHz.
        let (mut vcc, mut lo, mut hi) = (0.0, f64::MAX, f64::MIN);
        run(&c, 1e-5, 800, &mut |s| {
            if s.time() > 4e-3 {
                vcc = s.pin_voltage(8, 0);
                (lo, hi) = (lo.min(s.pin_voltage(11, 1)), hi.max(s.pin_voltage(11, 1)));
            }
        });
        assert!((vcc - 5.0).abs() < 0.05, "VCC5 across the labels: {vcc}");
        assert!((hi - 0.85).abs() < 0.1 && (lo + 0.85).abs() < 0.1, "SIG after the RC filter: {lo}..{hi}");
    }

    #[test]
    fn shell_examples_behave() {
        let load = |n: usize| serde_json::from_str::<Circuit>(EXAMPLES[n].1).unwrap();
        // Every real reference of these examples carries the parameters of that part.
        for n in 21..25 {
            for c in load(n).components.iter().filter(|c| c.part.is_some()) {
                let p = library::parts().iter().find(|p| Some(p.name) == c.part.as_deref()).unwrap_or_else(|| panic!("{:?}", c.part));
                assert_eq!(p.kind, c.kind, "{}", p.name);
            }
        }
        // Centre-tapped rectifier: 230 V -> 2 x 11.5 V, each 1N4007 conducts on its half wave, ~15 V DC, small ripple.
        let (mut lo, mut hi, mut i1, mut i2) = (f64::MAX, f64::MIN, 0.0f64, 0.0f64);
        run(&load(21), 1e-5, 20_000, &mut |s| {
            if s.time() > 0.1 {
                (lo, hi) = (lo.min(s.pin_voltage(5, 0)), hi.max(s.pin_voltage(5, 0)));
                (i1, i2) = (i1.max(s.pin_current(2, 0)), i2.max(s.pin_current(3, 0)));
            }
        });
        assert!(lo > 12.5 && hi < 16.5 && hi - lo < 2.5 && i1 > 0.2 && i2 > 0.2, "centre tap: {lo}..{hi}, D1 {i1} A, D2 {i2} A");
        // DPDT reverser: switch open -> motor runs backwards; closed -> relay pulls in and it runs forwards.
        let c = load(22);
        let mut s = run(&c, 1e-4, 3000, &mut |_| {});
        assert!(s.state(0) == 0.0 && s.state(4) < -100.0, "rest: relay {} motor {} rad/s", s.state(0), s.state(4));
        let mut on = c.clone();
        on.components[1].kind = Kind::Switch { closed: true };
        s.update_params(&on);
        for _ in 0..6000 {
            s.step(1e-4).unwrap();
        }
        assert!(s.state(0) == 1.0 && s.state(4) > 100.0, "energized: relay {} motor {} rad/s", s.state(0), s.state(4));
        // Dimmer: the lamp is fed by phase-cut half-waves of both signs; more pot resistance, later firing, less conduction.
        let conduction = |pos: f64| {
            let mut c = load(23);
            if let Kind::Potentiometer { pos: p, .. } = &mut c.components[3].kind {
                *p = pos;
            }
            let (mut on, mut n, mut imax, mut imin) = (0, 0, 0.0f64, 0.0f64);
            run(&c, 2e-5, 10_000, &mut |s| {
                if s.time() > 0.1 {
                    let i = s.pin_current(1, 0);
                    (n, on, imax, imin) = (n + 1, on + (i.abs() > 0.05) as u32, imax.max(i), imin.min(i));
                }
            });
            (on as f64 / n as f64, imax, imin)
        };
        let (low, imax, imin) = conduction(0.2);
        let (high, ..) = conduction(0.8);
        assert!(low > 0.2 && low < 0.98 && imax > 0.3 && imin < -0.3, "dimmer at 20 %: {low} of the time, {imin}..{imax} A");
        assert!(high < low - 0.05, "dimmer: {high} (80 %) vs {low} (20 %)");
        // LM7805 supply: 5 V out, input stays above dropout, red LED at ~9 mA.
        let (mut lo, mut hi, mut vin, mut led) = (f64::MAX, f64::MIN, f64::MAX, 0.0);
        run(&load(24), 1e-5, 25_000, &mut |s| {
            if s.time() > 0.15 {
                (lo, hi, vin, led) = (lo.min(s.pin_voltage(7, 2)), hi.max(s.pin_voltage(7, 2)), vin.min(s.pin_voltage(7, 0)), s.pin_current(10, 0));
            }
        });
        assert!(lo > 4.9 && hi < 5.1 && vin > 8.0 && (0.005..0.012).contains(&led), "7805: out {lo}..{hi}, in min {vin}, LED {led} A");
    }
}
