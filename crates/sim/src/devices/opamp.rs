//! Op-amps (ideal-supply `OpAmp`, five-pin `OpAmp5` with its own rails) and the comparator.

use super::{Comp, Discrete, GOUT, Nl, Pins};
use crate::engine::{Mna, ix, volt};
use circuit::Kind;

const GOP: f64 = 1.0; // op-amp output: 1 ohm

/// Op-amp with implicit supply (pins in+, in−, out): tanh between its rails, gain capped at `gcap`.
pub(super) fn nl(gain: f64, vpos: f64, vneg: f64, v: [f64; 3], gcap: f64) -> Nl {
    let mut r = Nl::new();
    let half = (vpos - vneg) / 2.0;
    let mid = (vpos + vneg) / 2.0;
    let g = gain.min(gcap);
    let vd = v[0] - v[1];
    let th = (g * vd / half).tanh();
    let f = mid + half * th;
    let fp = g * (1.0 - th * th);
    r.i[2] = GOP * (v[2] - f);
    r.j[2] = [-GOP * fp, GOP * fp, GOP];
    r.ieq[2] = -GOP * (f - fp * vd);
    r
}

/// Op-amp with its own rails: currents into [in+, in-, out, V+, V-] and their Jacobian at `v`.
/// The output stage current is drawn from V+ when sourcing and pushed into V- when sinking.
fn op5(v: [f64; 5], gain: f64) -> ([f64; 5], [[f64; 5]; 5]) {
    let half = ((v[3] - v[4]) / 2.0).max(1e-3);
    let u = gain * (v[0] - v[1]) / half;
    let th = u.tanh();
    let sech2 = 1.0 - th * th;
    let f = (v[3] + v[4]) / 2.0 + half * th;
    let fd = gain * sech2;
    let dh = th - u * sech2; // df/dhalf
    let (fp, fn_) = (0.5 + 0.5 * dh, 0.5 - 0.5 * dh);
    let io = GOP * (v[2] - f);
    let row = [-GOP * fd, GOP * fd, GOP, -GOP * fp, -GOP * fn_];
    let mut i = [0.0; 5];
    let mut j = [[0.0; 5]; 5];
    i[2] = io;
    j[2] = row;
    let sup = if io < 0.0 { 3 } else { 4 };
    i[sup] = -io;
    j[sup] = row.map(|r| -r);
    (i, j)
}

pub(super) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins, x: &[f64], gcap: f64) -> bool {
    match &c.kind {
        Kind::Comparator { .. } => {
            m.add(n[2], n[2], GOUT);
            m.rhs(n[2], GOUT * c.out[0]);
        }
        Kind::OpAmp5 { gain } => {
            let v = [0, 1, 2, 3, 4].map(|j| volt(x, c.nd[j]));
            let (i, jm) = op5(v, gain.min(gcap));
            for t in 0..5 {
                for u in 0..5 {
                    m.add(ix(c.nd[t]), ix(c.nd[u]), jm[t][u]);
                }
                m.rhs(ix(c.nd[t]), -(i[t] - (0..5).map(|u| jm[t][u] * v[u]).sum::<f64>()));
            }
        }
        _ => {}
    }
    false
}

pub(super) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    let v = |k: usize| volt(x, c.nd[k]);
    match &c.kind {
        Kind::Comparator { .. } => out[2] = GOUT * (v(2) - c.out[0]),
        Kind::OpAmp5 { gain } => {
            let (i, _) = op5([0, 1, 2, 3, 4].map(v), *gain);
            out.copy_from_slice(&i);
        }
        _ => {}
    }
}

/// Comparator: switches with ±1 mV hysteresis.
pub(super) fn discrete(c: &Comp, x: &[f64]) -> Discrete {
    let Kind::Comparator { vhigh, vlow } = c.kind else { return None };
    let mut out = c.out;
    let vd = volt(x, c.nd[0]) - volt(x, c.nd[1]);
    let q = vd > if c.q { -1e-3 } else { 1e-3 };
    out[0] = if q { vhigh } else { vlow };
    Some((q, c.clk, out, false))
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn opamp_gain_and_clip() {
        let op = Kind::OpAmp { gain: 1e5, vpos: 15.0, vneg: -15.0 };
        let c = ckt(&[(dc(0.5), &["in", "0"]), (res(1e3), &["inv", "0"]), (res(1e4), &["out", "inv"]), (op, &["in", "inv", "out"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(3, 2) - 5.5).abs() < 0.01, "{}", s.pin_voltage(3, 2));
        let mut c2 = c.clone();
        c2.components[0].kind = dc(2.0);
        s.update_params(&c2);
        s.step(1e-6).unwrap();
        assert!((14.9..=15.0001).contains(&s.pin_voltage(3, 2)), "{}", s.pin_voltage(3, 2));
        c2.components[0].kind = dc(-2.0);
        s.update_params(&c2);
        s.step(1e-6).unwrap();
        assert!((-15.0001..=-14.9).contains(&s.pin_voltage(3, 2)), "{}", s.pin_voltage(3, 2));
    }

    #[test]
    fn comparator_switches() {
        let cmp = Kind::Comparator { vhigh: 5.0, vlow: 0.0 };
        let c = ckt(&[(dc(1.0), &["p", "0"]), (dc(2.0), &["n", "0"]), (cmp, &["p", "n", "o"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-6, 3);
        assert!(s.pin_voltage(2, 2).abs() < 0.01);
        s.update_params(&with_kind(&c, 0, dc(3.0)));
        run(&mut s, 1e-6, 3);
        assert!((s.pin_voltage(2, 2) - 5.0).abs() < 0.01);
        s.update_params(&with_kind(&c, 0, dc(-3.0)));
        run(&mut s, 1e-6, 3);
        assert!(s.pin_voltage(2, 2).abs() < 0.01);
    }

    #[test]
    fn opamp5_clamps_to_supply_pins() {
        let op = Kind::OpAmp5 { gain: 1e5 };
        let c = ckt(&[
            (dc(9.0), &["vp", "0"]),
            (dc(-3.0), &["vn", "0"]),
            (dc(1.0), &["in", "0"]),
            (op, &["in", "0", "o", "vp", "vn"]),
            (res(1e3), &["o", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        let hi = s.pin_voltage(3, 2);
        assert!((8.99..=9.0001).contains(&hi), "{hi}");
        // Sourcing 9 mA: drawn from V+.
        assert!((s.pin_current(3, 3) - 9e-3).abs() < 1e-4, "{}", s.pin_current(3, 3));
        s.update_params(&with_kind(&c, 2, dc(-1.0)));
        s.step(1e-6).unwrap();
        let lo = s.pin_voltage(3, 2);
        assert!((-3.0001..=-2.99).contains(&lo), "{lo}");
        assert!((s.pin_current(3, 4) - (-3e-3)).abs() < 1e-4, "{}", s.pin_current(3, 4));
        // Unity-gain follower inside the rails.
        let c = ckt(&[(dc(9.0), &["vp", "0"]), (dc(-3.0), &["vn", "0"]), (dc(2.0), &["in", "0"]), (op_follower(), &["in", "o", "o", "vp", "vn"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(3, 2) - 2.0).abs() < 1e-3, "{}", s.pin_voltage(3, 2));
    }

    fn op_follower() -> Kind {
        Kind::OpAmp5 { gain: 1e5 }
    }
}
