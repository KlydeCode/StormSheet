//! Bipolar transistors: NPN, PNP (Ebers-Moll transport model with the Early effect).

use super::{Comp, Nl};
use crate::engine::{Mna, ix, junc_x, lim, volt, xmax};
use circuit::{Kind, VT};

/// Junction capacitances, base-emitter and base-collector (a BC547B's CJE 11.5 pF, CJC 5.25 pF).
/// Without stored charge, two transistors in a loop (astable or bistable multivibrator, Schmitt
/// trigger) reach a point where the solution must jump while no nearby one exists, and Newton
/// cannot converge at any step. Backward Euler: they only need to make the flip continuous, and a
/// stiff 10 pF in a microsecond step would ring under the trapezoidal rule.
/// shortcut: constant, the same for every part; take CJE/CJC per part if fast switching ever matters.
const CJE: f64 = 10e-12;
const CJC: f64 = 5e-12;

/// Companion conductances of the junction capacitances for a step `h` (open at the t = 0 point).
/// State: s[0] = V(BE), s[1] = V(BC) at the last step; s[4..8] = (g, ih) of BE, then BC.
pub(super) fn companion(c: &mut Comp, h: f64, init: bool) {
    let (ge, gc) = if init { (0.0, 0.0) } else { (CJE / h, CJC / h) };
    (c.s[4], c.s[5], c.s[6], c.s[7]) = (ge, -ge * c.s[0], gc, -gc * c.s[1]);
}

pub(super) fn stamp_caps(m: &mut Mna, c: &Comp, nodes: [usize; 3]) {
    for (k, g, ih) in [(nodes[2], c.s[4], c.s[5]), (nodes[0], c.s[6], c.s[7])] {
        m.g(ix(nodes[1]), ix(k), g);
        m.src(ix(nodes[1]), ix(k), ih);
    }
}

/// Junction capacitance currents into (C, B, E) at `x`.
pub(super) fn cap_currents(c: &Comp, x: &[f64]) -> [f64; 3] {
    let v = |k: usize| volt(x, c.nd[k]);
    let ie = c.s[4] * (v(1) - v(2)) + c.s[5];
    let ic = c.s[6] * (v(1) - v(0)) + c.s[7];
    [-ic, ie + ic, -ie]
}

pub(super) fn commit(c: &mut Comp, x: &[f64]) {
    let v = |k: usize| volt(x, c.nd[k]);
    (c.s[0], c.s[1]) = (v(1) - v(2), v(1) - v(0));
}

/// NPN or PNP (pins C, B, E).
pub(super) fn nl(kind: &Kind, v: [f64; 3], vl: &mut [f64], limit: bool) -> Nl {
    let mut r = Nl::new();
    let (Kind::Npn { beta, is, br, vaf } | Kind::Pnp { beta, is, br, vaf }) = kind else { unreachable!() };
    let s = if matches!(kind, Kind::Npn { .. }) { 1.0 } else { -1.0 };
    let (bf, is, br, xm) = (*beta, *is, br.max(1e-3), xmax(*is));
    let (ube, l1) = lim(s * (v[1] - v[2]), &mut vl[0], VT, is, limit);
    let (ubc, l2) = lim(s * (v[1] - v[0]), &mut vl[1], VT, is, limit);
    let (f, gf) = junc_x(ube, is, VT, 1.0, xm);
    let (rr, gr) = junc_x(ubc, is, VT, 1.0, xm);
    // Early effect on the transport current, SPICE Gummel-Poon without high injection:
    // I_CT = (I_F − I_R)·(1 − V_BC/VAF); floored so a wild Newton iterate cannot flip it.
    let (e, de) = match 1.0 - ubc / vaf {
        q if *vaf > 0.0 && q > 0.05 => (q, -1.0 / vaf),
        _ if *vaf > 0.0 => (0.05, 0.0),
        _ => (1.0, 0.0),
    };
    let ic = (f - rr) * e - rr / br;
    let ib = f / bf + rr / br;
    // d/dVbe and d/dVbc of [ic, ib, ie].
    let a = [gf * e, gf / bf, -(gf * e + gf / bf)];
    let b0 = -gr * e + (f - rr) * de - gr / br;
    let bb = [b0, gr / br, -(b0 + gr / br)];
    let cur = [ic, ib, -(ic + ib)];
    for t in 0..3 {
        r.i[t] = s * cur[t];
        r.j[t] = [-bb[t], a[t] + bb[t], -a[t]];
        r.ieq[t] = s * cur[t] - s * a[t] * ube - s * bb[t] * ubc;
    }
    r.limited = l1 || l2;
    r
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn npn_common_emitter() {
        let c = ckt(&[
            (dc(10.0), &["vcc", "0"]),
            (dc(1.65), &["vb", "0"]),
            (res(1e3), &["vcc", "c"]),
            (res(1e5), &["vb", "b"]),
            (Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, &["c", "b", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        let vc = s.pin_voltage(4, 0);
        assert!((8.0..9.5).contains(&vc), "active {vc}");
        let mut c2 = c.clone();
        c2.components[1].kind = dc(1.75);
        s.update_params(&c2);
        s.step(1e-6).unwrap();
        assert!(s.pin_voltage(4, 0) < vc - 0.05, "amplifies");
        c2.components[1].kind = dc(30.0);
        s.update_params(&c2);
        s.step(1e-6).unwrap();
        assert!(s.pin_voltage(4, 0) < 0.3, "saturates {}", s.pin_voltage(4, 0));
    }

    #[test]
    fn bjt_common_emitter_bias_point() {
        // BC547B, divider bias 47k/10k on 12 V, RC 2.2k, RE 470.
        let (vcc, r1, r2, rc, re) = (12.0, 47e3, 10e3, 2.2e3, 470.0);
        let c = ckt(&[(dc(vcc), &["vcc", "0"]), (res(r1), &["vcc", "b"]), (res(r2), &["b", "0"]), (res(rc), &["vcc", "c"]), (res(re), &["e", "0"]), (part("BC547"), &["c", "b", "e"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let (vc, ve) = (s.pin_voltage(5, 0), s.pin_voltage(5, 2));
        // Analytic: Thevenin base drive, I_C = BF·I_B·(1 + V_CB/VAF), V_BE = VT·ln(I_C... /IS), fixed point.
        let (is, bf, vaf) = (2.39e-14, 294.3, 63.2);
        let (vth, rth) = (vcc * r2 / (r1 + r2), r1 * r2 / (r1 + r2));
        let (mut vbe, mut vcb, mut ib, mut icc) = (0.65, 5.0, 0.0, 0.0);
        for _ in 0..200 {
            let gain = bf * (1.0 + vcb / vaf);
            ib = (vth - vbe) / (rth + re * (1.0 + gain));
            icc = gain * ib;
            vbe = VT * (bf * ib / is + 1.0).ln();
            vcb = (vcc - icc * rc) - (vth - ib * rth);
        }
        let (vc_want, ve_want) = (vcc - icc * rc, (icc + ib) * re);
        assert!((vc - vc_want).abs() < 1e-3 && (ve - ve_want).abs() < 1e-4, "Vc {vc} vs {vc_want}, Ve {ve} vs {ve_want}");
        // The textbook estimate I_C ≈ (V_TH − 0.65)/(R_E + R_TH/β) holds within 3 %.
        assert!(((vcc - vc) / rc / ((vth - 0.65) / (re + rth / bf)) - 1.0).abs() < 0.03, "{vc}");
        sums_to_zero(&s, &c);
    }

    #[test]
    fn early_effect_and_channel_length_modulation() {
        // 2N2222 (VAF 100 V), 10 µA into the base, VCE held: I_C = BF·I_B·(1 + V_CB/VAF).
        let ic = |vce: f64| {
            let c = ckt(&[(Kind::CurrentSource { amps: 1e-5 }, &["b", "0"]), (dc(vce), &["c", "0"]), (part("2N2222"), &["c", "b", "0"]), (Kind::Ground, &["0"])]);
            let s = Simulator::new(&c).unwrap();
            (s.pin_current(2, 0), s.pin_voltage(2, 1))
        };
        for vce in [2.0, 10.0] {
            let (i, vbe) = ic(vce);
            let want = 200.0 * 1e-5 * (1.0 + (vce - vbe) / 100.0);
            assert!((i - want).abs() < 1e-6 * want, "VCE {vce}: {i} vs {want}");
        }
        // MOSFET λ: I_D = k/2·(VGS − VTO)²·(1 + λ·VDS).
        let nmos = Kind::NMos { vth: 2.0, k: 0.02, lambda: 0.02 };
        let c = ckt(&[(dc(10.0), &["d", "0"]), (dc(5.0), &["g", "0"]), (nmos, &["d", "g", "0"]), (Kind::Ground, &["0"])]);
        let id = Simulator::new(&c).unwrap().pin_current(2, 0);
        assert!((id - 0.01 * 9.0 * 1.2).abs() < 1e-9, "{id}");
        // P-channel IRF9540 fully on at VGS −10 V: RDS(on) 0.2 Ω.
        let c = ckt(&[(dc(10.0), &["s", "0"]), (res(10.0), &["d", "0"]), (part("IRF9540"), &["d", "0", "s"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let rds = (10.0 - s.pin_voltage(2, 0)) / s.pin_current(1, 0);
        assert!((rds - 0.2).abs() < 0.01, "{rds}");
    }
}
