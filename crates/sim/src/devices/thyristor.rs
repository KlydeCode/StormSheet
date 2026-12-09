//! Thyristors: SCR, triac, opto-triac (MOC3021).

use super::{BJT_IS, Comp, Discrete, Pins, jn, jn_i, opto::opto_led};
use crate::engine::{Mna, junc, volt};
use circuit::{Kind, VT};

const OPTO_TRIAC_IH: f64 = 1e-4; // MOC3021 holding current

pub(super) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins, x: &[f64]) -> bool {
    let mut limited = false;
    match &c.kind {
        Kind::OptoTriac { .. } => {
            let (is, vt) = opto_led();
            limited |= jn(m, c.nd[0], c.nd[1], x, &mut c.vl[0], is, vt);
            if c.q {
                limited |= jn(m, c.nd[3], c.nd[2], x, &mut c.vl[1], BJT_IS, VT);
                limited |= jn(m, c.nd[2], c.nd[3], x, &mut c.vl[2], BJT_IS, VT);
            } else {
                m.g(n[2], n[3], 1e-9);
            }
        }
        Kind::Thyristor { .. } => {
            let (a, k, g) = (c.nd[0], c.nd[1], c.nd[2]);
            if c.q {
                limited |= jn(m, a, k, x, &mut c.vl[0], BJT_IS, VT);
            } else {
                m.g(n[0], n[1], 1e-9);
            }
            limited |= jn(m, g, k, x, &mut c.vl[1], BJT_IS, VT);
        }
        Kind::Triac { .. } => {
            let (a, k, g) = (c.nd[0], c.nd[1], c.nd[2]);
            if c.q {
                limited |= jn(m, a, k, x, &mut c.vl[0], BJT_IS, VT);
                limited |= jn(m, k, a, x, &mut c.vl[1], BJT_IS, VT);
            } else {
                m.g(n[0], n[1], 1e-9);
            }
            limited |= jn(m, g, k, x, &mut c.vl[2], BJT_IS, VT);
            limited |= jn(m, k, g, x, &mut c.vl[3], BJT_IS, VT);
        }
        _ => {}
    }
    limited
}

pub(super) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    let v = |k: usize| volt(x, c.nd[k]);
    match &c.kind {
        Kind::OptoTriac { .. } => {
            let (is, vt) = opto_led();
            let f = junc(v(0) - v(1), is, vt, 1.0).0;
            let it = if c.q { jn_i(x, c.nd[3], c.nd[2]) - jn_i(x, c.nd[2], c.nd[3]) } else { 1e-9 * (v(3) - v(2)) };
            out.copy_from_slice(&[f, -f, -it, it]);
        }
        Kind::Thyristor { .. } | Kind::Triac { .. } => {
            let tri = matches!(c.kind, Kind::Triac { .. });
            let d = |a, k| jn_i(x, c.nd[a], c.nd[k]);
            let (ig, on) = if tri { (d(2, 1) - d(1, 2), d(0, 1) - d(1, 0)) } else { (d(2, 1), d(0, 1)) };
            let iak = if c.q { on } else { 1e-9 * (v(0) - v(1)) };
            out.copy_from_slice(&[iak, -iak - ig, ig]);
        }
        _ => {}
    }
}

/// Firing by gate current (or LED current), holding by on-state current.
pub(super) fn discrete(c: &Comp, x: &[f64]) -> Discrete {
    let mut q = c.q;
    let v = |k: usize| volt(x, c.nd[k]);
    match c.kind {
        Kind::Thyristor { igt, ih } | Kind::Triac { igt, ih } => {
            let tri = matches!(c.kind, Kind::Triac { .. });
            let (a, k, g) = (c.nd[0], c.nd[1], c.nd[2]);
            let (ig, iak) = if tri { (jn_i(x, g, k) - jn_i(x, k, g), jn_i(x, a, k) - jn_i(x, k, a)) } else { (jn_i(x, g, k), jn_i(x, a, k)) };
            if q {
                // Holding current; the on-state solution of the last step gave iak.
                q = if tri { iak.abs() >= ih } else { iak >= ih };
            } else if ig.abs() > igt && (tri || v(0) > v(1)) {
                q = true;
            }
        }
        Kind::OptoTriac { ift } => {
            let (is, vt) = opto_led();
            let led = junc(v(0) - v(1), is, vt, 1.0).0;
            // On-state current from the last solution; re-fires every half-wave while the LED is lit.
            q = led >= ift || q && (jn_i(x, c.nd[3], c.nd[2]) - jn_i(x, c.nd[2], c.nd[3])).abs() >= OPTO_TRIAC_IH;
        }
        _ => return None,
    }
    Some((q, c.clk, c.out, false))
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn thyristor_latches_and_releases() {
        let scr = Kind::Thyristor { igt: 1e-3, ih: 5e-3 };
        let c = ckt(&[
            (dc(10.0), &["v", "0"]),
            (dc(0.0), &["gs", "0"]),
            (res(100.0), &["v", "a"]),
            (res(1e3), &["gs", "g"]),
            (scr, &["a", "0", "g"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 20);
        assert_eq!(s.state(4), 0.0);
        assert!(s.pin_voltage(4, 0) > 9.9, "blocking");
        s.update_params(&with_kind(&c, 1, dc(5.0))); // gate pulse: ~4 mA
        run(&mut s, 1e-5, 5);
        s.update_params(&c); // pulse removed
        run(&mut s, 1e-5, 20);
        assert_eq!(s.state(4), 1.0, "latched");
        assert!(s.pin_voltage(4, 0) < 1.2, "{}", s.pin_voltage(4, 0));
        assert!(s.pin_current(4, 0) > 0.08);
        s.update_params(&with_kind(&c, 0, dc(0.0))); // current removed
        run(&mut s, 1e-5, 20);
        assert_eq!(s.state(4), 0.0);
        s.update_params(&c);
        run(&mut s, 1e-5, 20);
        assert_eq!(s.state(4), 0.0, "stays off without a gate pulse");
        assert!(s.pin_voltage(4, 0) > 9.9);
    }

    #[test]
    fn triac_conducts_both_ways() {
        let tri = Kind::Triac { igt: 5e-3, ih: 10e-3 };
        let c = ckt(&[
            (dc(10.0), &["v", "0"]),
            (dc(0.0), &["gs", "0"]),
            (res(100.0), &["v", "a"]),
            (res(500.0), &["gs", "g"]),
            (tri, &["a", "0", "g"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        for (vs, vg) in [(10.0, 5.0), (-10.0, -5.0)] {
            s.update_params(&with_kind(&with_kind(&c, 0, dc(vs)), 1, dc(vg)));
            run(&mut s, 1e-5, 5);
            s.update_params(&with_kind(&c, 0, dc(vs)));
            run(&mut s, 1e-5, 20);
            assert_eq!(s.state(4), 1.0, "latched at {vs}");
            assert!((s.pin_current(4, 0) - vs.signum() * 0.092).abs() < 0.01, "{}", s.pin_current(4, 0));
            s.update_params(&with_kind(&c, 0, dc(0.0)));
            run(&mut s, 1e-5, 20);
            assert_eq!(s.state(4), 0.0);
        }
    }

    /// Classic lamp dimmer on 230 V~: lamp → triac BT136, R to the 100 nF timing capacitor, DB3 diac
    /// into the gate. Stepped like the app (400 µs at 50 Hz).
    fn dimmer(r: f64) -> (usize, usize, f64, f64, f64) {
        let c = ckt(&[
            (sine_rms(230.0, 50.0), &["l", "0"]),
            (Kind::Lamp { ohms: 529.0, watts: 100.0 }, &["l", "mt2"]),
            (part("BT136"), &["mt2", "0", "g"]),
            (res(r), &["mt2", "c"]),
            (Kind::Capacitor { farads: 100e-9 }, &["c", "0"]),
            (part("DB3"), &["c", "g"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 4e-4, 250); // 0.1 s
        let (mut fires, mut diac, mut e, mut imin, mut imax) = (0, 0, 0.0, 0.0f64, 0.0f64);
        let (mut q, mut qd) = (s.state(2), s.state(5));
        for _ in 0..500 {
            s.step(4e-4).unwrap(); // 0.2 s = 10 periods
            let i = s.pin_current(1, 0);
            (e, imin, imax) = (e + i * i * 529.0 * 4e-4, imin.min(i), imax.max(i));
            fires += usize::from(s.state(2) == 1.0 && q == 0.0);
            diac += usize::from(s.state(5) == 1.0 && qd == 0.0);
            (q, qd) = (s.state(2), s.state(5));
            sums_to_zero(&s, &c);
        }
        (fires, diac, e / 0.2, imin, imax)
    }

    #[test]
    fn triac_diac_dimmer() {
        let (fires, _, p_mid, imin, imax) = dimmer(100e3);
        assert!((19..=21).contains(&fires), "triac fires once per half period: {fires}");
        assert!(imin < -0.2 && imax > 0.2, "both half-waves: {imin}..{imax}");
        let (p_bright, p_dim) = (dimmer(47e3).2, dimmer(220e3).2);
        println!("dimmer lamp power: 47k {p_bright:.1} W, 100k {p_mid:.1} W, 220k {p_dim:.1} W; {fires} firings in 10 periods");
        assert!(p_bright > p_mid && p_mid > p_dim && p_dim > 1.0 && p_bright < 100.0, "{p_bright} > {p_mid} > {p_dim} W");
    }

    #[test]
    fn moc3021_switches_a_230v_lamp() {
        // MOC3021 fires a BT136 through 330 Ω; its LED is driven from 5 V through 220 Ω (17 mA).
        let bt136 = parts().iter().find(|p| p.name == "BT136").unwrap().kind.clone();
        let mains = Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0 * 230.0 * std::f64::consts::SQRT_2, offset: 0.0, freq: 50.0, duty: 0.5, phase_deg: 0.0 };
        let c = ckt(&[
            (mains, &["l", "0"]),
            (Kind::Lamp { ohms: 529.0, watts: 100.0 }, &["l", "a"]),
            (bt136, &["a", "0", "g"]),
            (res(330.0), &["a", "r"]),
            (Kind::OptoTriac { ift: 10e-3 }, &["led", "0", "g", "r"]),
            (dc(0.0), &["v", "0"]),
            (res(220.0), &["v", "led"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        // Lamp rms current and peak |power triac current| over `n` steps of 400 µs (the app's step at 50 Hz).
        let measure = |s: &mut Simulator, n: usize| {
            let (mut sq, mut triac) = (0.0, 0.0f64);
            for _ in 0..n {
                s.step(4e-4).unwrap();
                sq += s.pin_current(1, 0).powi(2);
                triac = triac.max(s.pin_current(2, 0).abs());
                sums_to_zero(s, &c);
            }
            ((sq / n as f64).sqrt(), triac)
        };
        let (off, _) = measure(&mut s, 250);
        assert!(off < 1e-4, "LED dark: lamp off, {off} A");
        s.update_params(&with_kind(&c, 5, dc(5.0)));
        measure(&mut s, 50);
        let (on, triac) = measure(&mut s, 250); // 5 periods
        assert!((0.38..0.44).contains(&on), "LED lit: lamp on, {on} A rms (230 V / 529 Ω = 0.435 A)");
        assert!(triac > 0.55, "the BT136 carries the lamp current (0.61 A peak), the opto only its gate pulses: {triac} A");
        s.update_params(&c);
        measure(&mut s, 50); // the triac drops out at the next zero crossing
        let (after, _) = measure(&mut s, 250);
        assert!(after < 1e-4, "LED dark again: lamp off, {after} A");
        assert_eq!(s.state(4), 0.0);
    }
}
