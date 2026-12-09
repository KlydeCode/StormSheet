//! Field-effect transistors: NMOS, PMOS (SPICE level 1 with body diode), IGBT, and the N/P JFET,
//! which is the same square-law channel (Shichman-Hodges) with a gate junction.

use super::{BJT_IS, Nl};
use crate::engine::{fetlim, junc, lim, limvds};
use circuit::{Kind, VT};

const IGBT_KNEE: f64 = 0.7;

/// NMOS, PMOS, IGBT, N/P JFET (pins D, G, S; C, G, E for the IGBT).
pub(super) fn nl(kind: &Kind, v: [f64; 3], vl: &mut [f64], limit: bool) -> Nl {
    let mut r = Nl::new();
    // A Shichman-Hodges JFET is the square-law channel with threshold vp and k = 2 idss / vp².
    let (s, vth, k, lambda) = match kind {
        Kind::NMos { vth, k, lambda } => (1.0, *vth, *k, *lambda),
        Kind::PMos { vth, k, lambda } => (-1.0, *vth, *k, *lambda),
        Kind::NJfet { idss, vp } => (1.0, *vp, 2.0 * idss / (vp * vp), 0.0),
        Kind::PJfet { idss, vp } => (-1.0, *vp, 2.0 * idss / (vp * vp), 0.0),
        Kind::Igbt { vth, k } => (1.0, *vth, *k, 0.0),
        _ => unreachable!(),
    };
    // IGBT: the collector only conducts forward, above a diode-like knee.
    let knee = if matches!(kind, Kind::Igbt { .. }) { IGBT_KNEE } else { 0.0 };
    let vt = s * vth;
    let v0 = v;
    // Newton limiting of V(GS) and V(DS) as SPICE MOS1 does (in the N-channel frame, the last
    // limited values kept in vl[1], vl[2]); the channel is linearized at the limited voltages.
    // The IGBT only gets its gate limited: `limvds` cycles around its collector knee
    // (4 V → 2 V → 0.26 V → 4 V…). JFETs: their gate junction is limited below.
    let mut v = v;
    if limit && !matches!(kind, Kind::NJfet { .. } | Kind::PJfet { .. }) {
        let (ugs, uds) = (s * (v[1] - v[2]), s * (v[0] - v[2]));
        let (gs0, ds0) = (vl[1], vl[2]);
        let (ugs_l, uds_l) = if knee > 0.0 {
            (fetlim(ugs, gs0, vt), uds)
        } else if ds0 >= 0.0 {
            let gs = fetlim(ugs, gs0, vt);
            (gs, limvds(uds + gs - ugs, ds0))
        } else {
            let gd = fetlim(ugs - uds, gs0 - ds0, vt);
            let ds = -limvds(-(ugs - gd), -ds0);
            (gd + ds, ds)
        };
        (vl[1], vl[2]) = (ugs_l, uds_l);
        r.limited = (ugs_l - ugs).abs() > 1e-12 || (uds_l - uds).abs() > 1e-12;
        (v[1], v[0]) = (v[2] + s * ugs_l, v[2] + s * uds_l);
    }
    // Terminals D, G, S; swap D and S when the channel conducts backwards.
    let (d, g, sr) = if knee > 0.0 || s * (v[0] - v[2]) >= 0.0 { (0, 1, 2) } else { (2, 1, 0) };
    let vgs = s * (v[g] - v[sr]);
    // The IGBT knee is a softplus (width 50 mV): a hard corner has zero slope below it and
    // Newton then bounces between "off" and "far into saturation".
    let (vds, dvds) = if knee > 0.0 {
        let u = (s * (v[d] - v[sr]) - knee) / 0.05;
        if u > 30.0 { (0.05 * u, 1.0) } else { (0.05 * u.exp().ln_1p(), 1.0 / (1.0 + (-u).exp())) }
    } else {
        (s * (v[d] - v[sr]), 1.0)
    };
    let vov = vgs - vt;
    let (id, gm, gds) = if vov <= 0.0 {
        (0.0, 0.0, 0.0)
    } else if vds < vov {
        (k * (vov * vds - vds * vds / 2.0), k * vds, k * (vov - vds))
    } else {
        (k / 2.0 * vov * vov, k * vov, 0.0)
    };
    // Channel-length modulation (SPICE level 1): × (1 + λ·Vds) in both regions.
    let ml = 1.0 + lambda * vds;
    let (id, gm, gds) = (id * ml, gm * ml, gds * ml + id * lambda);
    let gds = gds * dvds;
    r.i[d] = s * id;
    r.i[sr] = -s * id;
    r.j[d][g] = gm;
    r.j[d][d] = gds;
    r.j[d][sr] = -gm - gds;
    for c in 0..3 {
        r.j[sr][c] = -r.j[d][c];
    }
    for t in [d, sr] {
        r.ieq[t] = r.i[t] - (0..3).map(|c| r.j[t][c] * v[c]).sum::<f64>();
    }
    // Junction from anode `a` to cathode `k` (N side: s = 1, the P side is `a`): the JFET's gate
    // to whichever terminal acts as source; a MOSFET's body diode, source to drain (SPICE level 1
    // with the bulk tied to the source: its bulk-drain junction, IS = 1e-14 A). Without it an
    // H-bridge or a synchronous buck in dead time, or a coil's current reversed through the
    // switch, could only flow through the channel turned on backwards, at about −Vth.
    let (a, k) = match kind {
        Kind::NJfet { .. } | Kind::PJfet { .. } => (g, sr),
        Kind::NMos { .. } | Kind::PMos { .. } => (2, 0),
        _ => return r,
    };
    let (w, l) = lim(s * (v0[a] - v0[k]), &mut vl[0], VT, BJT_IS, limit);
    let (f, gj) = junc(w, BJT_IS, VT, 1.0);
    r.i[a] += s * f;
    r.i[k] -= s * f;
    r.j[a][a] += gj;
    r.j[a][k] -= gj;
    r.j[k][a] -= gj;
    r.j[k][k] += gj;
    let c0 = s * (f - gj * w);
    r.ieq[a] += c0;
    r.ieq[k] -= c0;
    r.limited |= l;
    r
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn jfet_idss_and_pinch_off() {
        let c = ckt(&[(dc(10.0), &["d", "0"]), (dc(0.0), &["g", "0"]), (Kind::NJfet { idss: 0.01, vp: -2.0 }, &["d", "g", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        assert!((s.pin_current(2, 0) - 0.01).abs() < 1e-5, "{}", s.pin_current(2, 0));
        s.update_params(&with_kind(&c, 1, dc(-1.0))); // Id = idss (1 - vgs/vp)^2 = 2.5 mA
        s.step(1e-6).unwrap();
        assert!((s.pin_current(2, 0) - 0.0025).abs() < 1e-5, "{}", s.pin_current(2, 0));
        s.update_params(&with_kind(&c, 1, dc(-3.0)));
        s.step(1e-6).unwrap();
        assert!(s.pin_current(2, 0).abs() < 1e-6);
        // P-channel mirror: source at +10 V, drain to ground through the channel.
        let c = ckt(&[(dc(10.0), &["s", "0"]), (dc(10.0), &["g", "0"]), (Kind::PJfet { idss: 0.01, vp: 2.0 }, &["0", "g", "s"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_current(2, 2) - 0.01).abs() < 1e-5, "{}", s.pin_current(2, 2));
    }

    #[test]
    fn igbt_turns_on_above_vth() {
        let at = |vg| {
            let c = ckt(&[(dc(10.0), &["vc", "0"]), (res(100.0), &["vc", "c"]), (dc(vg), &["g", "0"]), (Kind::Igbt { vth: 5.0, k: 1.0 }, &["c", "g", "0"]), (Kind::Ground, &["0"])]);
            Simulator::new(&c).unwrap().pin_voltage(3, 0)
        };
        assert!((at(3.0) - 10.0).abs() < 1e-3, "off {}", at(3.0));
        let on = at(8.0);
        assert!(on > 0.6 && on < 0.8, "on {on}"); // pinned at the ~0.7 V knee
    }
}
