//! Diodes: diode (SPICE model with series resistance and breakdown), LED, Zener, Schottky, diac,
//! bridge rectifier.

use super::{BJT_IS, Comp, Discrete, Nl, Pins, jn, jn_i, jn_off};
use crate::engine::{Mna, junc, junc_x, pnjlim, volt, xmax};
use circuit::{Kind, VT};

pub(crate) const ZENER_IBV: f64 = 1e-3; // breakdown current at a Zener's vz or a diode's bv
const DIAC_DV: f64 = 5.0; // diac breakback: conducts at vbo − 5 V (DB3: ΔV ≥ 5 V)
const DIAC_ION: f64 = 1e-2; // diac on-state current at vbo − DIAC_DV, ×e per VT above
const DIAC_IH: f64 = 1e-3; // diac turns off below this current

/// Diode with series resistance `rs` and breakdown (1 mA at `bv`, 0 = none): current, conductance
/// dI/dU and the terminal voltage they hold at, for terminal voltage `u`. The junction voltage w
/// solves w + rs·I(w) = u exactly; Newton limiting acts on w (kept in `old`), relative to −bv on
/// the breakdown side.
#[allow(clippy::too_many_arguments)]
fn diode(u: f64, is: f64, vt: f64, rs: f64, bv: f64, xm: f64, old: &mut f64, limit: bool) -> (f64, f64, f64, bool) {
    let f = |w: f64| {
        let (f1, g1) = junc_x(w, is, vt, 1.0, xm);
        if bv > 0.0 {
            let (f2, g2) = junc(-w - bv, ZENER_IBV, vt, (-bv / vt).exp());
            (f1 - f2, g1 + g2)
        } else {
            (f1, g1)
        }
    };
    let mut w = u;
    if rs > 0.0 {
        // w + rs·I(w) − u rises with w and I(0) = 0: the root lies between 0 and u. Safeguarded Newton.
        let (mut lo, mut hi) = if u > 0.0 { (0.0, u) } else { (u, 0.0) };
        w = old.clamp(lo, hi);
        for _ in 0..100 {
            let (i, g) = f(w);
            let r = w + rs * i - u;
            if r.abs() <= 1e-12 * (1.0 + u.abs()) {
                break;
            }
            if r > 0.0 { hi = w } else { lo = w }
            let wn = w - r / (1.0 + rs * g);
            w = if wn > lo && wn < hi { wn } else { (lo + hi) / 2.0 };
        }
    }
    let mut limited = false;
    if limit {
        let wl = if bv > 0.0 && w < -bv / 2.0 {
            let vcrit = vt * (vt / (std::f64::consts::SQRT_2 * ZENER_IBV)).ln();
            -pnjlim(-w - bv, -*old - bv, vt, vcrit) - bv
        } else {
            pnjlim(w, *old, vt, vt * (vt / (std::f64::consts::SQRT_2 * is)).ln())
        };
        limited = (wl - w).abs() > 1e-12;
        (*old, w) = (wl, wl);
    }
    let (i, gj) = f(w);
    (i, gj / (1.0 + rs * gj), w + rs * i, limited)
}

/// Diode, LED, Zener, Schottky (pins A, K).
pub(super) fn nl(kind: &Kind, v: [f64; 3], vl: &mut [f64], limit: bool) -> Nl {
    let mut r = Nl::new();
    // (is, vt, rs, bv, linear knee): forward junction, series resistance, breakdown.
    let (is, vt, rs, bv, xm) = match *kind {
        Kind::Diode { is, n, rs, bv } => (is, n * VT, rs, bv, xmax(is)),
        Kind::Schottky { is, n, rs } => (is, n * VT, rs, 0.0, xmax(is)),
        Kind::Led { vf, .. } => {
            let vt = 2.0 * VT;
            (1e-2 * (-vf / vt).exp(), vt, 0.0, 0.0, 40.0)
        }
        Kind::Zener { vz } => (BJT_IS, VT, 0.0, vz, 40.0),
        _ => unreachable!(),
    };
    let (i, g, u0, l) = diode(v[0] - v[1], is, vt, rs.max(0.0), bv, xm, &mut vl[0], limit);
    let c = i - g * u0;
    r.i = [i, -i, 0.0];
    r.j[0] = [g, -g, 0.0];
    r.j[1] = [-g, g, 0.0];
    r.ieq = [c, -c, 0.0];
    r.limited = l;
    r
}

fn diac_von(vbo: f64) -> f64 {
    (vbo - DIAC_DV).max(0.5 * vbo)
}

/// Current of a conducting diac at voltage `u`.
fn diac_i(u: f64, vbo: f64) -> f64 {
    let von = diac_von(vbo);
    let f = |w: f64| junc(w - von, DIAC_ION, VT, (-von / VT).exp()).0;
    f(u) - f(-u)
}

pub(super) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins, x: &[f64]) -> bool {
    let mut limited = false;
    match &c.kind {
        Kind::Diac { vbo } => {
            if c.q {
                let von = diac_von(*vbo);
                limited |= jn_off(m, c.nd[0], c.nd[1], x, &mut c.vl[0], DIAC_ION, VT, von);
                limited |= jn_off(m, c.nd[1], c.nd[0], x, &mut c.vl[1], DIAC_ION, VT, von);
            } else {
                m.g(n[0], n[1], 1e-9);
            }
        }
        Kind::Bridge => {
            for (j, (a, k)) in [(0, 2), (1, 2), (3, 0), (3, 1)].into_iter().enumerate() {
                limited |= jn(m, c.nd[a], c.nd[k], x, &mut c.vl[j], BJT_IS, VT);
            }
        }
        _ => {}
    }
    limited
}

pub(super) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    let v = |k: usize| volt(x, c.nd[k]);
    match &c.kind {
        Kind::Diac { vbo } => {
            let u = v(0) - v(1);
            let i = if c.q { diac_i(u, *vbo) } else { 1e-9 * u };
            (out[0], out[1]) = (i, -i);
        }
        Kind::Bridge => {
            let d = |a, k| jn_i(x, c.nd[a], c.nd[k]);
            let (f1, f2, f3, f4) = (d(0, 2), d(1, 2), d(3, 0), d(3, 1));
            out.copy_from_slice(&[f1 - f3, f2 - f4, -f1 - f2, f3 + f4]);
        }
        _ => {}
    }
}

/// Diac: fires at ±vbo, holds while its current stays above DIAC_IH.
pub(super) fn discrete(c: &Comp, x: &[f64]) -> Discrete {
    let Kind::Diac { vbo } = c.kind else { return None };
    let (mut q, mut fired) = (c.q, false);
    let u = volt(x, c.nd[0]) - volt(x, c.nd[1]);
    if q {
        q = diac_i(u, vbo).abs() >= DIAC_IH;
    } else if u.abs() >= vbo {
        (q, fired) = (true, true);
    }
    Some((q, c.clk, c.out, fired))
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn discrete_bridge_rectifies_into_motor() {
        // User's circuit: AC on nets a/m, output p(+)/l(-), C1 1µF and a DC motor on the output.
        let d = || Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 };
        let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        let motor = Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 };
        let c = ckt(&[
            (sine, &["a", "m"]),
            (d(), &["l", "a"]), // D1
            (d(), &["l", "m"]), // D2
            (d(), &["a", "p"]), // D3
            (d(), &["m", "p"]), // D4
            (Kind::Capacitor { farads: 1e-6 }, &["p", "l"]),
            (motor, &["p", "l"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        let (mut vmin, mut imin) = (f64::MAX, f64::MAX);
        for _ in 0..4000 {
            s.step(1e-5).unwrap();
            vmin = vmin.min(s.pin_voltage(6, 0) - s.pin_voltage(6, 1));
            for k in 1..=4 {
                imin = imin.min(s.pin_current(k, 0));
            }
        }
        // Inductive load: freewheeling through the bridge clamps the output at about -2 Vf.
        assert!(vmin > -2.0, "output went too negative: {vmin}");
        assert!(imin > -1e-6, "a diode conducted backwards: {imin}");
        assert!(s.state(6) > 0.0, "motor should spin forward");
        // Unloaded, the motor acts like a big capacitor (J/k² = 10 mF) peak-charged through the
        // bridge: speed creeps up towards (Vpeak - 2 Vf)/k and stays bounded, it does not run away.
        let mut w = vec![];
        for _ in 0..5 {
            run(&mut s, 1e-5, 20000);
            w.push(s.state(6));
        }
        println!("speed every 200 ms (rad/s): {w:?}");
        assert!(w.iter().all(|&x| x < 5.0 / 0.01), "speed above the no-diode bound: {w:?}");
        assert!(w[4] - w[3] < w[1] - w[0], "speed should level off: {w:?}");
    }

    #[test]
    fn unloaded_bridge_on_source_does_not_diverge() {
        // Source shorted through two forward diodes in series, no resistor (user's circuit).
        let d = || Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 };
        let sq = Kind::VoltageSource { wave: Waveform::Square, vpp: 10.0, offset: 0.0, freq: 2000.0, duty: 0.35, phase_deg: 0.0 };
        let c = ckt(&[(sq, &["a", "0"]), (d(), &["a", "m"]), (d(), &["m", "0"]), (d(), &["a", "m"]), (d(), &["m", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 200);
        assert!(s.pin_current(1, 0).is_finite());
    }

    #[test]
    fn diode_drop() {
        let c = ckt(&[(dc(5.0), &["a", "0"]), (res(1e3), &["a", "b"]), (Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let vd = s.pin_voltage(2, 0);
        assert!((0.6..0.7).contains(&vd), "{vd}");
    }

    #[test]
    fn bridge_rectifies() {
        let mut s = Simulator::new(&bridge_rc()).unwrap();
        run(&mut s, 1e-5, 6000); // 60 ms, 6 time constants
        let mut sum = 0.0;
        for _ in 0..100 {
            s.step(1e-5).unwrap();
            sum += s.pin_voltage(2, 0);
        }
        let dcv = sum / 100.0;
        assert!((3.3..4.0).contains(&dcv), "dc {dcv}");
        let sum: f64 = (0..4).map(|p| s.pin_current(1, p)).sum();
        assert!(sum.abs() < 1e-9);
    }

    #[test]
    fn schottky_drop() {
        let c = ckt(&[(dc(5.0), &["a", "0"]), (res(462.0), &["a", "b"]), (Kind::Schottky { is: 1e-8, n: 1.05, rs: 0.0 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let (vd, id) = (s.pin_voltage(2, 0), s.pin_current(2, 0));
        assert!((8e-3..12e-3).contains(&id), "{id}");
        assert!((0.2..0.4).contains(&vd), "{vd}");
        // Reverse: blocks.
        let c = ckt(&[(dc(-5.0), &["a", "0"]), (res(462.0), &["a", "b"]), (Kind::Schottky { is: 1e-8, n: 1.05, rs: 0.0 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        assert!(Simulator::new(&c).unwrap().pin_current(2, 0).abs() < 1e-6);
    }

    #[test]
    fn diode_1n4148_forward_drop_and_breakdown() {
        // 10 mA forced through the NXP model: Shockley drop + RS·I, inside the datasheet's VF ≤ 855 mV.
        let c = ckt(&[(Kind::CurrentSource { amps: 0.01 }, &["a", "0"]), (part("1N4148"), &["a", "0"]), (Kind::Ground, &["0"])]);
        let vf = Simulator::new(&c).unwrap().pin_voltage(1, 0);
        let want = 1.906 * VT * (0.01f64 / 4.352e-9 + 1.0).ln() + 0.6458 * 0.01;
        assert!((vf - want).abs() < 1e-6, "{vf} vs {want}");
        assert!((0.62..0.855).contains(&vf), "{vf}");
        // Reverse: the card's IBV = 100 µA flows at BV = 110 V (120 V through 100 kΩ ≈ 100 µA).
        let c = ckt(&[(dc(-120.0), &["a", "0"]), (res(1e5), &["a", "k"]), (part("1N4148"), &["k", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let (v, i) = (s.pin_voltage(2, 0), -s.pin_current(2, 0));
        let want = -(110.0 + 1.906 * VT * (i / 1e-4).ln() + 0.6458 * i);
        // Newton stops within reltol 1e-4 of the node voltage: ~11 mV at 110 V.
        assert!((v - want).abs() < 0.02 && (v + 110.0).abs() < 0.05, "{v} V at {i} A, want {want}");
        // Series resistance at high current: 1N4007 at 1 A, VF 0.91 V (datasheet ≤ 1.1 V).
        let c = ckt(&[(Kind::CurrentSource { amps: 1.0 }, &["a", "0"]), (part("1N4007"), &["a", "0"]), (Kind::Ground, &["0"])]);
        let vf = Simulator::new(&c).unwrap().pin_voltage(1, 0);
        let want = 1.80803 * VT * (1.0f64 / 7.02767e-9 + 1.0).ln() + 0.0341512;
        assert!((vf - want).abs() < 1e-6 && vf < 1.1, "{vf} vs {want}");
    }

    #[test]
    fn spice_import_simulates_like_the_card() {
        let lib = ".MODEL 1N4148 D(IS=4.352E-9 N=1.906 BV=110 IBV=0.0001 RS=0.6458 CJO=7.048E-13)\n\
                   .model IRF540 NMOS(Level=3 Kp=20.53u W=.68 L=2u Vto=3.879 Rd=17.6m)\n";
        let m: Vec<_> = parse_spice_models(lib).into_iter().map(Result::unwrap).collect();
        let c = ckt(&[(Kind::CurrentSource { amps: 0.01 }, &["a", "0"]), (m[0].kind.clone(), &["a", "0"]), (Kind::Ground, &["0"])]);
        let vf = Simulator::new(&c).unwrap().pin_voltage(1, 0);
        assert!((vf - (1.906 * VT * (0.01f64 / 4.352e-9 + 1.0).ln() + 0.006458)).abs() < 1e-6, "{vf}");
        // Saturation at VGS 5 V: k/2·(VGS − VTO)².
        let c = ckt(&[(dc(10.0), &["d", "0"]), (dc(5.0), &["g", "0"]), (m[1].kind.clone(), &["d", "g", "0"]), (Kind::Ground, &["0"])]);
        let id = Simulator::new(&c).unwrap().pin_current(2, 0);
        let want = 20.53e-6 * 0.68 / 2e-6 / 2.0 * (5.0f64 - 3.879).powi(2);
        assert!((id - want).abs() < 1e-6 * want, "{id} vs {want}");
    }

    #[test]
    fn bridge_ripple_matches_i_over_2fc() {
        // 12 V~ 50 Hz → bridge → 2200 µF ‖ 100 Ω: ripple ΔV ≈ I/(2fC), a little less because the
        // capacitor recharges for part of each half period (conduction angle ~0.3 rad here, ~10 %).
        let (f, cap, r) = (50.0, 2200e-6, 100.0);
        let c = ckt(&[(sine_rms(12.0, f), &["a", "b"]), (Kind::Bridge, &["a", "b", "p", "0"]), (Kind::Electrolytic { farads: cap, esr: 0.0 }, &["p", "0"]), (res(r), &["p", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 4e-4, 3500); // 1.4 s = 6 RC
        let (mut lo, mut hi, mut sum, n) = (f64::MAX, f64::MIN, 0.0, 10_000);
        for _ in 0..n {
            s.step(1e-5).unwrap();
            let v = s.pin_voltage(2, 0);
            (lo, hi, sum) = (lo.min(v), hi.max(v), sum + v);
        }
        let (ripple, i) = (hi - lo, sum / n as f64 / r);
        let ratio = ripple / (i / (2.0 * f * cap));
        println!("ripple {ripple:.3} V at {i:.4} A, I/(2fC) = {:.3} V, ratio {ratio:.3}, peak {hi:.2} V", i / (2.0 * f * cap));
        assert!((0.85..1.0).contains(&ratio), "ripple {ripple} V at {i} A: ratio {ratio}");
        assert!((14.5..15.8).contains(&hi), "peak {hi}"); // 12·√2 − 2 diode drops
    }

    #[test]
    fn center_tap_full_wave_rectifier() {
        // 230 V~ → 2 × 11.5 V, CT grounded, two diodes: full-wave output, halves in phase.
        let ct = Kind::CenterTapTransformer { lp: 10.0, ratio: 0.05 };
        let d = || part("1N4007");
        let c = ckt(&[(sine_rms(230.0, 50.0), &["l", "n"]), (ct, &["l", "n", "s1", "0", "s2"]), (d(), &["s1", "p"]), (d(), &["s2", "p"]), (res(100.0), &["p", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        let (mut hi, mut lo, mut humps, mut rising, mut prev) = (0.0f64, f64::MAX, 0, false, 0.0);
        for k in 0..2000 {
            s.step(2e-5).unwrap(); // 40 ms = 2 periods
            let vp = s.pin_voltage(0, 0) - s.pin_voltage(0, 1);
            let (h1, h2) = (s.pin_voltage(1, 2) - s.pin_voltage(1, 3), s.pin_voltage(1, 3) - s.pin_voltage(1, 4));
            assert!((h1 - 0.05 * vp).abs() < 1e-6 && (h2 - 0.05 * vp).abs() < 1e-6, "halves {h1} {h2} vs {vp}");
            let out = s.pin_voltage(4, 0);
            (hi, lo) = (hi.max(out), lo.min(out));
            if rising && out < prev && k > 0 {
                humps += 1;
            }
            (rising, prev) = (out > prev, out);
            sums_to_zero(&s, &c);
        }
        assert_eq!(humps, 4, "one hump per half period");
        assert!((14.5..16.3).contains(&hi) && lo > -0.01, "{lo}..{hi}");
    }

    #[test]
    fn diac_breaks_over_and_releases() {
        // 40 V through 10 kΩ: fires at 32 V, holds ~27 V while (40 − 27)/10k = 1.3 mA flows.
        let c = ckt(&[(dc(0.0), &["a", "0"]), (res(1e4), &["a", "d"]), (part("DB3"), &["d", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        let set = |s: &mut Simulator, v: f64| {
            let mut c2 = c.clone();
            c2.components[0].kind = dc(v);
            s.update_params(&c2);
            run(s, 1e-4, 5);
        };
        set(&mut s, 30.0);
        assert_eq!(s.state(2), 0.0);
        assert!((s.pin_voltage(2, 0) - 30.0).abs() < 0.01);
        set(&mut s, 40.0);
        assert_eq!(s.state(2), 1.0);
        assert!((s.pin_voltage(2, 0) - 27.0).abs() < 0.2, "{}", s.pin_voltage(2, 0));
        set(&mut s, 25.0); // below the on-state voltage: current stops, it turns off
        assert_eq!(s.state(2), 0.0);
        set(&mut s, -40.0);
        assert_eq!(s.state(2), 1.0, "symmetric");
        assert!((s.pin_voltage(2, 0) + 27.0).abs() < 0.2);
    }
}
