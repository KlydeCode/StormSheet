//! Magnetic parts: transformers (plain and centre-tapped), DC and universal motors, relays (SPST,
//! SPDT, DPDT, latching).

use super::{Comp, Discrete, Pins, contact, contacts, passive, sgn, unring};
use crate::engine::{Mna, volt};
use circuit::Kind;

pub(crate) const MOTOR_B: f64 = 1e-8; // motor viscous friction, N·m·s

/// Companion of R + L (+ emf `e`) in series, as i = c.g * v + c.ih (v across the whole branch).
fn series_rl(c: &mut Comp, r: f64, l: f64, e: f64, h: f64, be: bool) {
    let gl = if be { h / l } else { h / (2.0 * l) };
    let ihl = if be { c.i } else { c.i + gl * c.v };
    c.g = gl / (1.0 + gl * r);
    c.ih = (ihl - gl * e) / (1.0 + gl * r);
    c.s[1] = r;
    c.s[2] = e;
}

pub(super) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins) -> bool {
    match &c.kind {
        Kind::DcMotor { .. } | Kind::UniversalMotor { .. } => {
            m.g(n[0], n[1], c.g);
            m.src(n[0], n[1], c.ih);
        }
        Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } => {
            m.g(n[0], n[1], c.g);
            m.src(n[0], n[1], c.ih);
            // Even contacts are NO (closed when energized), odd ones NC.
            for (j, &(a, b)) in contacts(&c.kind).iter().enumerate() {
                m.g(n[a], n[b], contact(c.q == (j % 2 == 0)));
            }
        }
        Kind::Transformer { ratio, .. } | Kind::CenterTapTransformer { ratio, .. } => {
            let nr = *ratio;
            m.g(n[0], n[1], c.g);
            m.src(n[0], n[1], c.ih);
            // One ideal winding per secondary (S1-CT and CT-S2 for a centre tap): v = nr·v(P1−P2),
            // its branch current enters the first pin and is reflected ×nr into the primary.
            let windings: &[(usize, usize)] = if matches!(c.kind, Kind::Transformer { .. }) { &[(2, 3)] } else { &[(2, 3), (3, 4)] };
            for (j, &(p, q)) in windings.iter().enumerate() {
                let k = Some(c.br + j);
                m.add(n[0], k, -nr);
                m.add(n[1], k, nr);
                m.add(n[p], k, 1.0);
                m.add(n[q], k, -1.0);
                m.add(k, n[p], 1.0);
                m.add(k, n[q], -1.0);
                m.add(k, n[0], -nr);
                m.add(k, n[1], nr);
            }
        }
        _ => {}
    }
    false
}

pub(super) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    let v = |k: usize| volt(x, c.nd[k]);
    let br = || if c.br < x.len() { x[c.br] } else { 0.0 };
    match &c.kind {
        Kind::DcMotor { .. } | Kind::UniversalMotor { .. } => (out[0], out[1]) = (c.i, -c.i),
        Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } => {
            (out[0], out[1]) = (c.i, -c.i);
            for (j, &(a, b)) in contacts(&c.kind).iter().enumerate() {
                let i = (v(a) - v(b)) * contact(c.q == (j % 2 == 0));
                out[a] += i;
                out[b] -= i;
            }
        }
        Kind::CenterTapTransformer { ratio, .. } => {
            let (j1, j2) = (br(), x[c.br + 1]);
            let i1 = c.i - ratio * (j1 + j2);
            out.copy_from_slice(&[i1, -i1, j1, j2 - j1, -j2]);
        }
        Kind::Transformer { ratio, .. } => {
            let j = br();
            let i1 = c.i - ratio * j;
            out.copy_from_slice(&[i1, -i1, j, -j]);
        }
        _ => {}
    }
}

/// Relay coil: pulls in at `pull_in`, drops out at half of it; a latching DPDT is set and reset by
/// the coil voltage's sign.
pub(super) fn discrete(c: &Comp, x: &[f64]) -> Discrete {
    let mut q = c.q;
    let v = |k: usize| volt(x, c.nd[k]);
    match c.kind {
        Kind::RelayDpdt { pull_in, latching: true, .. } => {
            let vc = v(0) - v(1);
            if vc >= pull_in {
                q = true;
            } else if vc <= -pull_in {
                q = false;
            }
        }
        Kind::Relay { pull_in, .. } | Kind::RelaySpdt { pull_in, .. } | Kind::RelayDpdt { pull_in, .. } => {
            let vc = (v(0) - v(1)).abs();
            q = vc >= if q { 0.5 * pull_in } else { pull_in };
        }
        _ => return None,
    }
    Some((q, c.clk, c.out, false))
}

pub(super) fn companion(c: &mut Comp, h: f64, be: bool) {
    match c.kind {
        Kind::Transformer { lp: l, .. } | Kind::CenterTapTransformer { lp: l, .. } => passive::inductor_companion(c, l, h, be),
        Kind::Relay { coil_ohms, .. } | Kind::RelaySpdt { coil_ohms, .. } | Kind::RelayDpdt { coil_ohms, .. } => series_rl(c, coil_ohms, coil_ohms * 1e-4, 0.0, h, be),
        // Back-EMF k·i·ω with ω from the last step: a resistance k·ω (ω ≥ 0).
        Kind::UniversalMotor { ohms, henries, k, .. } => series_rl(c, ohms + k * c.s[0], henries, 0.0, h, be),
        Kind::DcMotor { ohms, henries, k, inertia, load } => {
            let w = c.s[0];
            if load > 0.0 && w == 0.0 {
                // Stuck by Coulomb friction: no back-EMF; `commit` releases it when |k·i| > load.
                series_rl(c, ohms, henries, 0.0, h, be);
            } else {
                // Speed folded into the branch, w_new = s3 + s4·i_new, so e = k·w_new is a
                // resistance k·s4 behind an EMF k·s3. Trapezoidal on the torque k·i − B·w
                // (the load is constant over the step), backward Euler on `be` steps.
                let tl = load * sgn(w);
                let (d, a, b) = if be {
                    (inertia + h * MOTOR_B, inertia * w - h * tl, h * k)
                } else {
                    (inertia + h / 2.0 * MOTOR_B, inertia * w + h / 2.0 * (k * c.i - MOTOR_B * w) - h * tl, h / 2.0 * k)
                };
                (c.s[3], c.s[4]) = (a / d, b / d);
                series_rl(c, ohms + k * b / d, henries, k * a / d, h, be);
            }
        }
        _ => {}
    }
}

pub(super) fn commit(c: &mut Comp, x: &[f64], h: f64, be: bool) {
    let vt = || volt(x, c.nd[0]) - volt(x, c.nd[1]);
    let v0 = c.v;
    match c.kind {
        Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } => passive::inductor_commit(c, x, be),
        Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } | Kind::DcMotor { .. } | Kind::UniversalMotor { .. } => {
            let v = vt();
            c.i = c.g * v + c.ih;
            c.v = v - c.s[1] * c.i - c.s[2];
            unring(&mut c.v, v0, &mut c.ring, !be);
            let mech = match c.kind {
                Kind::DcMotor { load, .. } if load == 0.0 || c.s[0] != 0.0 => {
                    // The speed `prepare` folded into the branch; friction cannot reverse it.
                    let (w, wn) = (c.s[0], c.s[3] + c.s[4] * c.i);
                    c.s[0] = if load > 0.0 && wn * w < 0.0 { 0.0 } else { wn };
                    None
                }
                Kind::DcMotor { k, inertia, load, .. } => Some((k * c.i, inertia, load)),
                Kind::UniversalMotor { k, inertia, load, .. } => Some((k * c.i * c.i, inertia, load)),
                _ => None,
            };
            if let Some((torque, inertia, load)) = mech {
                let w = c.s[0];
                let wn = (inertia * w + h * (torque - load * if w == 0.0 { sgn(torque) } else { sgn(w) })) / (inertia + h * MOTOR_B);
                // Friction cannot reverse the rotor: it stops at zero, and stays there while torque ≤ load.
                let stops = load > 0.0 && (if w == 0.0 { torque.abs() <= load } else { wn * w < 0.0 });
                c.s[0] = if stops { 0.0 } else { wn };
            }
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn relay_pull_in_and_hysteresis() {
        let relay = Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 };
        let c = ckt(&[
            (dc(5.0), &["c", "0"]),
            (dc(12.0), &["s", "0"]),
            (relay, &["c", "0", "s", "l"]),
            (res(1e3), &["l", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 20);
        assert_eq!(s.state(2), 1.0);
        assert!((s.pin_voltage(3, 0) - 12.0).abs() < 0.05, "{}", s.pin_voltage(3, 0));
        s.update_params(&with_kind(&c, 0, dc(2.5))); // below pull-in, above release
        run(&mut s, 1e-4, 20);
        assert_eq!(s.state(2), 1.0, "hysteresis");
        s.update_params(&with_kind(&c, 0, dc(1.0)));
        run(&mut s, 1e-4, 20);
        assert_eq!(s.state(2), 0.0);
        assert!(s.pin_voltage(3, 0).abs() < 0.01);
        let sum: f64 = (0..4).map(|p| s.pin_current(2, p)).sum();
        assert!(sum.abs() < 1e-9);
    }

    #[test]
    fn motor_reaches_back_emf_speed() {
        let m = Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 };
        let c = ckt(&[(dc(12.0), &["a", "0"]), (m, &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 3000); // 0.3 s, 15 electromechanical time constants
        let w = s.state(1);
        assert!((w - 1200.0).abs() / 1200.0 < 0.01, "speed {w}");
        // No-load current is the friction torque over k: 1e-8 * 1200 / 0.01 = 1.2 mA.
        assert!((s.pin_current(1, 0) - 1.2e-3).abs() < 2e-4, "{}", s.pin_current(1, 0));
    }

    fn motor_speed(v: f64, load: f64) -> f64 {
        let c = ckt(&[(dc(v), &["a", "0"]), (motor(load), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-3, 500);
        s.state(1)
    }

    #[test]
    fn motor_load_lowers_speed_and_never_reverses() {
        let (v, r, k) = (12.0, 2.0, 0.01);
        let stall = k * v / r;
        let free = motor_speed(v, 0.0);
        let loaded = motor_speed(v, 0.5 * stall);
        let want = (v - r * 0.5 * stall / k) / k;
        assert!(loaded < free && (loaded - want).abs() < 0.05 * want, "free {free} loaded {loaded} want {want}");
        assert_eq!(motor_speed(v, 1.5 * stall), 0.0);
        assert_eq!(motor_speed(-v, 1.5 * stall), 0.0);
    }

    #[test]
    fn spdt_relay_and_switch_route() {
        let rly = |v| ckt(&[(dc(v), &["c", "0"]), (dc(10.0), &["s", "0"]), (Kind::RelaySpdt { coil_ohms: 400.0, pull_in: 3.5 }, &["c", "0", "s", "no", "nc"]), (res(1e3), &["no", "0"]), (res(1e3), &["nc", "0"]), (Kind::Ground, &["0"])]);
        let (off, on) = (Simulator::new(&rly(0.0)).unwrap(), Simulator::new(&rly(5.0)).unwrap());
        assert!(off.pin_voltage(3, 0) < 0.01 && (off.pin_voltage(4, 0) - 10.0).abs() < 0.01 && off.state(2) == 0.0);
        assert!(on.pin_voltage(3, 0) > 9.99 && on.pin_voltage(4, 0) < 0.01 && on.state(2) == 1.0);
        let sw = |to_b| ckt(&[(dc(10.0), &["s", "0"]), (Kind::SwitchSpdt { to_b }, &["s", "a", "b"]), (res(1e3), &["a", "0"]), (res(1e3), &["b", "0"]), (Kind::Ground, &["0"])]);
        let (a, b) = (Simulator::new(&sw(false)).unwrap(), Simulator::new(&sw(true)).unwrap());
        assert!(a.pin_voltage(2, 0) > 9.99 && a.pin_voltage(3, 0) < 0.01);
        assert!(b.pin_voltage(3, 0) > 9.99 && b.pin_voltage(2, 0) < 0.01);
    }

    #[test]
    fn opening_a_contact_on_a_coil_arcs() {
        // 12 V → contact → 20 Ω → 0.1 H, no flyback diode. Opening the contact at 0.6 A would give
        // L·i/h = 6 kV for one step: the contact arcs at ~600 V instead, the 18 mJ burn off in ~0.1 ms,
        // then everything is quiet (no trapezoidal ringing left on the open coil).
        for relay in [false, true] {
            let c = |on: bool| {
                let contact = if relay { (Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, &["c", "0", "a", "m"][..]) } else { (Kind::Switch { closed: on }, &["a", "m"][..]) };
                ckt(&[(dc(12.0), &["a", "0"]), contact, (res(20.0), &["m", "l"]), (Kind::Inductor { henries: 0.1 }, &["l", "0"]), (dc(if on { 5.0 } else { 0.0 }), &["c", "0"]), (Kind::Ground, &["0"])])
            };
            let mut s = Simulator::new(&c(true)).unwrap();
            run(&mut s, 1e-5, 3000); // 6 L/R
            assert!((s.pin_current(3, 0) - 0.6).abs() < 0.01, "relay {relay}: {}", s.pin_current(3, 0));
            s.update_params(&c(false));
            let mut vmin = 0.0f64;
            for k in 0..300 {
                s.step(1e-5).unwrap();
                let v = s.pin_voltage(2, 0);
                vmin = vmin.min(v);
                assert!(k < 100 || v.abs() < 0.1, "relay {relay}: {v} V at step {k}");
            }
            assert!((-800.0..-400.0).contains(&vmin), "relay {relay}: arc at {vmin} V");
            assert!(s.pin_current(3, 0).abs() < 1e-6, "relay {relay}: {}", s.pin_current(3, 0));
        }
    }

    #[test]
    fn dpdt_relay_switches_both_sets_and_latches() {
        let rly = |latching| Kind::RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching };
        let build = |k: Kind, vcoil: f64| {
            let mut parts: Vec<(Kind, &[&str])> = vec![(dc(vcoil), &["c", "0"]), (dc(10.0), &["s1", "0"]), (dc(5.0), &["s2", "0"]), (k, &["c", "0", "s1", "no1", "nc1", "s2", "no2", "nc2"])];
            for n in [&["no1", "0"], &["nc1", "0"], &["no2", "0"], &["nc2", "0"]] {
                parts.push((res(1e3), n));
            }
            parts.push((Kind::Ground, &["0"]));
            ckt(&parts)
        };
        let v = |s: &Simulator| [4, 5, 6, 7].map(|i| (s.pin_voltage(i, 0) * 100.0).round() / 100.0);
        let s = Simulator::new(&build(rly(false), 0.0)).unwrap();
        assert_eq!((v(&s), s.state(3)), ([0.0, 10.0, 0.0, 5.0], 0.0));
        let c = build(rly(false), 5.0);
        let s = Simulator::new(&c).unwrap();
        assert_eq!((v(&s), s.state(3)), ([10.0, 0.0, 5.0, 0.0], 1.0));
        sums_to_zero(&s, &c);
        // Latching: +5 V sets, 0 V holds, −5 V resets, 0 V holds.
        let c = build(rly(true), 5.0);
        let mut s = Simulator::new(&c).unwrap();
        for (vc, want) in [(5.0, 1.0), (0.0, 1.0), (-5.0, 0.0), (0.0, 0.0), (5.0, 1.0)] {
            let mut c2 = c.clone();
            c2.components[0].kind = dc(vc);
            s.update_params(&c2);
            run(&mut s, 1e-4, 5);
            assert_eq!(s.state(3), want, "coil {vc} V");
            assert_eq!(v(&s)[0], if want == 1.0 { 10.0 } else { 0.0 });
        }
    }

    fn univ() -> Kind {
        Kind::UniversalMotor { ohms: 8.0, henries: 0.05, k: 0.02, inertia: 1e-4, load: 0.2 }
    }

    #[test]
    fn universal_motor_on_dc_and_ac() {
        // DC steady state: k·i² = load + B·ω and V = (R + k·ω)·i.
        let c = ckt(&[(dc(230.0), &["a", "0"]), (univ(), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        run(&mut s, 2e-3, 5000); // 10 s, mechanical time constant ~1 s
        let (mut i, mut w) = (3.0, 3000.0);
        for _ in 0..100 {
            i = ((0.2 + MOTOR_B * w) / 0.02f64).sqrt();
            w = (230.0 / i - 8.0) / 0.02;
        }
        assert!((s.state(1) - w).abs() < 1e-3 * w && (s.pin_current(1, 0) - i).abs() < 1e-3 * i, "{} rad/s {} A, want {w} {i}", s.state(1), s.pin_current(1, 0));
        // On 230 V~ it turns the same way, slower (the winding's reactance), and never backwards.
        let c = ckt(&[(sine_rms(230.0, 50.0), &["a", "0"]), (univ(), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::with_start(&c, Start::PowerOn).unwrap();
        for _ in 0..25_000 {
            s.step(4e-4).unwrap();
            assert!(s.state(1) >= 0.0);
        }
        assert!(s.state(1) > 0.5 * w && s.state(1) < w, "{} vs DC {w}", s.state(1));
    }
}
