//! Regulators: linear (78xx/79xx, LM317, LDO), buck (LM2596, averaged), TL431 shunt reference,
//! LM35 temperature sensor.

use super::{Comp, Nl, Pins};
use crate::engine::{Mna, volt};
use circuit::Kind;

pub(crate) const BUCK_ROUT: f64 = 0.02; // LM2596 load regulation order of magnitude
pub(crate) const BUCK_DROP: f64 = 1.5; // LM2596: switch saturation + inductor drop at 100 % duty
const TL_GM: f64 = 10.0; // TL431 transconductance, A/V (0.1 Ω dynamic impedance with REF tied to K)
const TL_W: f64 = 1e-4; // width of its turn-on, A
const TL_IB: f64 = 5e-4; // bias current it draws once V(K−A) is up (the datasheet's I_min, 0.4–1 mA)
const TL_VK: f64 = 0.2; // V(K−A) below which it cannot sink
const LM35_G: f64 = 10.0; // LM35 output: 0.1 Ω
const LM35_GQ: f64 = 56e-6 / 5.0; // quiescent 56 µA at 5 V, as a conductance

/// Output of a series regulator for `vd` = IN − GND: `vout` (either sign) once |vd| exceeds
/// |vout| + dropout, else |vd| − dropout with the sign of vout (0 below the dropout); and its slope.
fn reg_out(vd: f64, vout: f64, dropout: f64) -> (f64, f64) {
    let s = if vout < 0.0 { -1.0 } else { 1.0 };
    let u = s * vd - dropout;
    if u <= 0.0 { (0.0, 0.0) } else if u >= vout.abs() { (vout, 0.0) } else { (s * u, 1.0) }
}

/// Quiescent current IN → GND of a series regulator for `vd` = IN − GND, and its slope: `iq`
/// (negative for a negative regulator) once |vd| ≥ 1 V, fading linearly to 0 at 0 V. Without
/// an input there is nothing to draw it from: a constant source would pull it backwards through
/// the rectifier at the operating point of an unpowered supply.
fn quiescent(vd: f64, vout: f64, iq: f64) -> (f64, f64) {
    let u = if vout < 0.0 { -vd } else { vd };
    if u <= 0.0 { (0.0, 0.0) } else if u >= 1.0 { (if vout < 0.0 { -iq } else { iq }, 0.0) } else { (iq * vd, iq) }
}

/// Averaged buck converter: input current P_out / (eff · V_in) for output voltage `f` and output
/// branch current `br` (negative when it sources), and its slopes d/dvd (with df/dvd = `fp`) and d/dbr.
fn buck_in(vd: f64, f: f64, fp: f64, br: f64, eff: f64) -> (f64, f64, f64) {
    let (e, vin) = (eff.clamp(0.05, 1.0), vd.max(1.0));
    let dvin = if vd > 1.0 { 1.0 } else { 0.0 };
    (-f * br / (e * vin), -br / e * (fp * vin - f * dvin) / (vin * vin), -f / (e * vin))
}

/// LM35 target output for supply `w` = Vs − GND (fades out from 4 V down to 3 V), and its slope.
/// shortcut: 0 V below 0 °C (basic single-supply circuit); the pull-down-to-negative-rail circuit
/// that reads negative temperatures is not modelled.
fn lm35_out(w: f64, temp_c: f64) -> (f64, f64) {
    let t = 0.01 * temp_c.max(0.0);
    let u = w - 3.0;
    if u <= 0.0 { (0.0, 0.0) } else if u >= 1.0 { (t, 0.0) } else { (t * u, t) }
}

/// Softplus w·ln(1 + e^(x/w)) (0 far below 0, x far above) and its slope.
fn softplus(x: f64, w: f64) -> (f64, f64) {
    let z = x / w;
    if z > 30.0 { (x, 1.0) } else { (w * z.exp().ln_1p(), 1.0 / (1.0 + (-z).exp())) }
}

/// TL431 (pins K, A, REF): sinks K→A what holds REF − A at vref, once V(K−A) is up.
pub(super) fn tl431_nl(vref: f64, v: [f64; 3]) -> Nl {
    let mut r = Nl::new();
    let (sp, dsp) = softplus(TL_GM * (v[2] - v[1] - vref), TL_W);
    let (kp, dkp) = softplus(v[0] - v[1], 0.05);
    let th = (kp / TL_VK).tanh();
    let (ic, ku, dku) = (TL_IB + sp, th, (1.0 - th * th) / TL_VK * dkp);
    let i = ic * ku;
    let (dk, dr) = (ic * dku, TL_GM * dsp * ku);
    r.i = [i, -i, 0.0];
    r.j[0] = [dk, -(dk + dr), dr];
    r.j[1] = [-dk, dk + dr, -dr];
    for t in 0..2 {
        r.ieq[t] = r.i[t] - (0..3).map(|c| r.j[t][c] * v[c]).sum::<f64>();
    }
    r
}

pub(super) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins, x: &[f64]) -> bool {
    match &c.kind {
        Kind::Regulator { vout, dropout, iq } => {
            let k = Some(c.br);
            let vd = volt(x, c.nd[0]) - volt(x, c.nd[1]);
            let (f, fp) = reg_out(vd, *vout, *dropout);
            m.add(n[2], k, 1.0);
            m.add(n[0], k, -1.0);
            m.add(k, n[2], 1.0);
            m.add(k, n[1], -1.0 + fp);
            m.add(k, n[0], -fp);
            m.rhs(k, f - fp * vd);
            // A negative regulator's quiescent current flows from GND out of IN.
            let (i, g) = quiescent(vd, *vout, *iq);
            m.g(n[0], n[1], g);
            m.src(n[0], n[1], i - g * vd);
        }
        Kind::BuckRegulator { vout, eff } => {
            // Output: ideal source OUT − GND, its current returns through GND; input: P_out / (eff·V_in).
            let k = Some(c.br);
            let vd = volt(x, c.nd[0]) - volt(x, c.nd[1]);
            let (f, fp) = reg_out(vd, vout.max(0.0), BUCK_DROP);
            m.add(n[2], k, 1.0);
            m.add(n[1], k, -1.0);
            // Output resistance: keeps OUT shorted to GND solvable (an ideal source there is singular).
            m.add(k, k, -BUCK_ROUT);
            m.add(k, n[2], 1.0);
            m.add(k, n[1], -1.0 + fp);
            m.add(k, n[0], -fp);
            m.rhs(k, f - fp * vd);
            let br = x[c.br];
            let (i, dv, db) = buck_in(vd, f, fp, br, *eff);
            for (row, sg) in [(n[0], 1.0), (n[1], -1.0)] {
                m.add(row, n[0], sg * dv);
                m.add(row, n[1], -sg * dv);
                m.add(row, k, sg * db);
                m.rhs(row, -sg * (i - dv * vd - db * br));
            }
        }
        Kind::TempSensor { temp_c } => {
            // OUT driven to the target through 0.1 Ω, the current drawn from +Vs.
            let w = volt(x, c.nd[0]) - volt(x, c.nd[2]);
            let (t, tp) = lm35_out(w, *temp_c);
            for (row, sg) in [(n[1], 1.0), (n[0], -1.0)] {
                m.add(row, n[1], sg * LM35_G);
                m.add(row, n[2], sg * LM35_G * (tp - 1.0));
                m.add(row, n[0], -sg * LM35_G * tp);
                m.rhs(row, sg * LM35_G * (t - tp * w));
            }
            m.g(n[0], n[2], LM35_GQ);
        }
        _ => {}
    }
    false
}

pub(super) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    let v = |k: usize| volt(x, c.nd[k]);
    let br = || if c.br < x.len() { x[c.br] } else { 0.0 };
    match &c.kind {
        Kind::Regulator { vout, iq, .. } => {
            let iq = quiescent(v(0) - v(1), *vout, *iq).0;
            out.copy_from_slice(&[-br() + iq, -iq, br()]);
        }
        Kind::BuckRegulator { vout, eff } => {
            let vd = v(0) - v(1);
            let (f, fp) = reg_out(vd, vout.max(0.0), BUCK_DROP);
            let i = buck_in(vd, f, fp, br(), *eff).0;
            out.copy_from_slice(&[i, -br() - i, br()]);
        }
        Kind::TempSensor { temp_c } => {
            let i = LM35_G * (v(1) - v(2) - lm35_out(v(0) - v(2), *temp_c).0);
            let iq = LM35_GQ * (v(0) - v(2));
            out.copy_from_slice(&[iq - i, i, -iq]);
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn regulator_7805() {
        let reg = Kind::Regulator { vout: 5.0, dropout: 2.0, iq: 1e-3 };
        let c = ckt(&[(dc(12.0), &["i", "0"]), (reg, &["i", "0", "o"]), (res(100.0), &["o", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 2) - 5.0).abs() < 1e-6, "{}", s.pin_voltage(1, 2));
        // Input current = load current + quiescent.
        assert!((s.pin_current(1, 0) - (0.05 + 1e-3)).abs() < 1e-6, "{}", s.pin_current(1, 0));
        s.update_params(&with_kind(&c, 0, dc(6.0)));
        s.step(1e-6).unwrap();
        assert!((s.pin_voltage(1, 2) - 4.0).abs() < 1e-6, "{}", s.pin_voltage(1, 2));
        s.update_params(&with_kind(&c, 0, dc(1.0)));
        s.step(1e-6).unwrap();
        assert!(s.pin_voltage(1, 2).abs() < 1e-6, "no output below dropout: {}", s.pin_voltage(1, 2));
    }

    #[test]
    fn lm317_divider_sets_output() {
        // OUT = 1.25·(1 + R2/R1) + I_ADJ·R2 with the GND pin as ADJ.
        let c = ckt(&[(dc(15.0), &["i", "0"]), (part("LM317"), &["i", "adj", "o"]), (res(240.0), &["o", "adj"]), (res(720.0), &["adj", "0"]), (res(100.0), &["o", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let want = 1.25 * (1.0 + 720.0 / 240.0) + 50e-6 * 720.0;
        assert!((s.pin_voltage(1, 2) - want).abs() < 1e-6, "{} vs {want}", s.pin_voltage(1, 2));
        sums_to_zero(&s, &c);
    }

    #[test]
    fn regulator_7905_negative() {
        let reg = Kind::Regulator { vout: -5.0, dropout: 2.0, iq: 1e-3 };
        let c = ckt(&[(dc(-12.0), &["i", "0"]), (reg, &["i", "0", "o"]), (res(100.0), &["o", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 2) + 5.0).abs() < 1e-6, "{}", s.pin_voltage(1, 2));
        // The load current enters OUT and leaves by IN, with the quiescent current from GND.
        assert!((s.pin_current(1, 2) - 0.05).abs() < 1e-6, "{}", s.pin_current(1, 2));
        assert!((s.pin_current(1, 0) + 0.05 + 1e-3).abs() < 1e-6, "{}", s.pin_current(1, 0));
        sums_to_zero(&s, &c);
        s.update_params(&with_kind(&c, 0, dc(-6.0)));
        s.step(1e-6).unwrap();
        assert!((s.pin_voltage(1, 2) + 4.0).abs() < 1e-6, "dropout: {}", s.pin_voltage(1, 2));
        s.update_params(&with_kind(&c, 0, dc(12.0)));
        s.step(1e-6).unwrap();
        assert!(s.pin_voltage(1, 2).abs() < 1e-6, "positive input: off, {}", s.pin_voltage(1, 2));
    }

    #[test]
    fn lm317_with_240_720_divider() {
        let reg = Kind::Regulator { vout: 1.25, dropout: 2.0, iq: 50e-6 };
        let c = ckt(&[(dc(15.0), &["i", "0"]), (reg, &["i", "adj", "o"]), (res(240.0), &["o", "adj"]), (res(720.0), &["adj", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let want = 1.25 + 720.0 * (1.25 / 240.0 + 50e-6); // 5.036 V
        let vo = s.pin_voltage(1, 2);
        assert!((vo - want).abs() < 1e-4 && (4.95..5.1).contains(&vo), "{vo} vs {want}");
        sums_to_zero(&s, &c);
        // Below Vout + dropout it follows the input.
        let s = Simulator::new(&with_kind(&c, 0, dc(6.0))).unwrap();
        assert!((s.pin_voltage(1, 2) - 4.0).abs() < 1e-4, "{}", s.pin_voltage(1, 2));
    }

    #[test]
    fn ldo_ams1117_low_dropout() {
        let ldo = Kind::Regulator { vout: 3.3, dropout: 1.1, iq: 5e-3 };
        let c = ckt(&[(dc(5.0), &["i", "0"]), (ldo, &["i", "0", "o"]), (res(33.0), &["o", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 2) - 3.3).abs() < 1e-6, "{}", s.pin_voltage(1, 2));
        let s = Simulator::new(&with_kind(&c, 0, dc(4.2))).unwrap();
        assert!((s.pin_voltage(1, 2) - 3.1).abs() < 1e-6, "{}", s.pin_voltage(1, 2));
    }

    #[test]
    fn tl431_reference_and_divider() {
        let tl = Kind::ShuntRef { vref: 2.495 };
        // REF tied to K: a 2.495 V reference, 4.3 mA through 2.2 kΩ.
        let c = ckt(&[(dc(12.0), &["v", "0"]), (res(2200.0), &["v", "k"]), (tl.clone(), &["k", "0", "k"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let vk = s.pin_voltage(2, 0);
        assert!((vk - 2.495).abs() < 2e-3, "{vk}");
        assert!(s.pin_current(2, 0) > 4e-3, "sinks K→A: {}", s.pin_current(2, 0));
        sums_to_zero(&s, &c);
        // 10 k / 10 k from K to REF to A: 2 × vref.
        let c = ckt(&[(dc(12.0), &["v", "0"]), (res(1000.0), &["v", "k"]), (tl.clone(), &["k", "0", "r"]), (res(1e4), &["k", "r"]), (res(1e4), &["r", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(2, 0) - 4.99).abs() < 0.01, "{}", s.pin_voltage(2, 0));
        sums_to_zero(&s, &c);
        // Starved (0.2 mA, under its bias): no regulation.
        let c = ckt(&[(dc(12.0), &["v", "0"]), (res(5e4), &["v", "k"]), (tl, &["k", "0", "k"]), (Kind::Ground, &["0"])]);
        let vk = Simulator::new(&c).unwrap().pin_voltage(2, 0);
        assert!(vk < 2.3, "{vk}");
    }

    #[test]
    fn buck_power_balance() {
        let buck = Kind::BuckRegulator { vout: 5.0, eff: 0.85 };
        for vin in [8.0, 12.0, 24.0] {
            let c = ckt(&[(dc(vin), &["i", "0"]), (buck.clone(), &["i", "0", "o"]), (res(10.0), &["o", "0"]), (Kind::Ground, &["0"])]);
            let s = Simulator::new(&c).unwrap();
            let vo = s.pin_voltage(1, 2);
            assert!((vo - 5.0).abs() < 0.02, "{vin} V: {vo}"); // BUCK_ROUT load drop
            let (pin, pout) = (vin * s.pin_current(1, 0), vo * vo / 10.0);
            assert!((pin * 0.85 - pout).abs() < 1e-2 * pout, "{vin} V: in {pin} W, out {pout} W");
            sums_to_zero(&s, &c);
        }
        // Under Vout + 1.5 V it is in dropout.
        let c = ckt(&[(dc(6.0), &["i", "0"]), (buck, &["i", "0", "o"]), (res(10.0), &["o", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 2) - 4.5).abs() < 0.02, "{}", s.pin_voltage(1, 2));
    }

    #[test]
    fn lm35_output_and_supply() {
        let c = ckt(&[(dc(5.0), &["v", "0"]), (Kind::TempSensor { temp_c: 25.0 }, &["v", "o", "0"]), (res(1e4), &["o", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 1) - 0.25).abs() < 1e-4, "{}", s.pin_voltage(1, 1));
        // The output current comes from +Vs, with the 56 µA quiescent.
        assert!((s.pin_current(1, 0) - (25e-6 + 56e-6)).abs() < 1e-6, "{}", s.pin_current(1, 0));
        sums_to_zero(&s, &c);
        s.update_params(&with_kind(&c, 1, Kind::TempSensor { temp_c: 100.0 }));
        s.step(1e-6).unwrap();
        assert!((s.pin_voltage(1, 1) - 1.0).abs() < 1e-4, "{}", s.pin_voltage(1, 1));
        // Needs Vs ≥ 4 V.
        s.update_params(&with_kind(&with_kind(&c, 1, Kind::TempSensor { temp_c: 100.0 }), 0, dc(3.0)));
        s.step(1e-6).unwrap();
        assert!(s.pin_voltage(1, 1).abs() < 1e-4, "{}", s.pin_voltage(1, 1));
    }
}
