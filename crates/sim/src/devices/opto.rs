//! Optocoupler (LED and phototransistor); its LED is shared with the opto-triac (`thyristor`).

use super::{Comp, Pins};
use crate::engine::{Mna, junc, lim, volt};
use circuit::{Kind, VT};

const OPTO_VF: f64 = 1.2;
const OPTO_VSAT: f64 = 0.1; // tanh scale of the phototransistor: ~0.2 V reaches 96 % of ctr·I_LED

/// Optocoupler LED: (is, vt) of the same exponential as `Kind::Led`.
pub(super) fn opto_led() -> (f64, f64) {
    let vt = 2.0 * VT;
    (1e-2 * (-OPTO_VF / vt).exp(), vt)
}

pub(super) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins, x: &[f64]) -> bool {
    let Kind::Optocoupler { ctr } = c.kind else { return false };
    let (is, vt) = opto_led();
    let (w, l) = lim(volt(x, c.nd[0]) - volt(x, c.nd[1]), &mut c.vl[0], vt, is, true);
    let (f, gd) = junc(w, is, vt, 1.0);
    m.g(n[0], n[1], gd);
    m.src(n[0], n[1], f - gd * w);
    // Collector current ctr·I_LED·tanh(Vce/Vsat), linearized in (Vd, Vce).
    let vce = volt(x, c.nd[2]) - volt(x, c.nd[3]);
    let th = (vce / OPTO_VSAT).tanh();
    let (gdd, gce) = (ctr * gd * th, ctr * f * (1.0 - th * th) / OPTO_VSAT);
    let ieq = ctr * f * th - gdd * w - gce * vce;
    for (r, sg) in [(2, 1.0), (3, -1.0)] {
        m.add(n[r], n[0], sg * gdd);
        m.add(n[r], n[1], -sg * gdd);
        m.add(n[r], n[2], sg * gce);
        m.add(n[r], n[3], -sg * gce);
        m.rhs(n[r], -sg * ieq);
    }
    l
}

pub(super) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    let Kind::Optocoupler { ctr } = c.kind else { return };
    let v = |k: usize| volt(x, c.nd[k]);
    let (is, vt) = opto_led();
    let f = junc(v(0) - v(1), is, vt, 1.0).0;
    let ic = ctr * f * ((v(2) - v(3)) / OPTO_VSAT).tanh();
    out.copy_from_slice(&[f, -f, ic, -ic]);
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn optocoupler_transfers_current_with_ctr() {
        let c = ckt(&[(dc(5.0), &["a", "0"]), (res(380.0), &["a", "an"]), (dc(10.0), &["vc", "0"]), (res(1e3), &["vc", "c"]), (Kind::Optocoupler { ctr: 0.5 }, &["an", "0", "c", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let (il, ic) = (s.pin_current(4, 0), s.pin_current(4, 2));
        assert!(il > 5e-3 && (ic / il - 0.5).abs() < 0.02, "led {il} collector {ic}");
        assert!((s.pin_voltage(4, 0) - 1.2).abs() < 0.15, "vf {}", s.pin_voltage(4, 0));
    }
}
