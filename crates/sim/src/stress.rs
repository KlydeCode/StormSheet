//! Live stress evaluation: average dissipation, current and voltage peaks against each
//! component's `Rating`. Call `update` after every `Simulator::step`.

use crate::Simulator;
use circuit::{Circuit, Kind};

/// Averaging time of power and current (covers several mains periods).
const AVG_TAU: f64 = 0.1;
/// Decay of the held voltage peaks.
const PEAK_TAU: f64 = 1.0;
/// Reverse voltage an electrolytic capacitor tolerates.
const REVERSE_LIMIT: f64 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StressKind {
    OverVoltage,
    ReverseVoltage,
    OverCurrent,
    OverPower,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StressIssue {
    /// Component index in the circuit.
    pub comp: usize,
    pub what: StressKind,
    /// Measured value (V, A or W) and the limit it exceeds.
    pub value: f64,
    pub limit: f64,
}

#[derive(Clone, Copy, Debug)]
struct State {
    power: f64,
    current: f64,
    vpeak: f64,
    reverse: f64,
}

pub struct Stress {
    s: Vec<State>,
    /// Limits copied from the circuit at the last update.
    limits: Vec<circuit::Rating>,
    electrolytic: Vec<bool>,
}

/// Pins whose voltage difference is checked against `vmax` (VCE, VDS, supply pins…).
fn vpair(k: &Kind) -> Option<(usize, usize)> {
    use Kind::*;
    match k {
        Npn { .. } | Pnp { .. } | NMos { .. } | PMos { .. } | NJfet { .. } | PJfet { .. } | Igbt { .. } => Some((0, 2)),
        Timer555 => Some((7, 0)),
        OpAmp5 { .. } => Some((3, 4)),
        Optocoupler { .. } => Some((2, 3)),
        Bridge => Some((2, 3)),
        _ if k.pin_offsets().len() >= 2 => Some((0, 1)),
        _ => None,
    }
}

impl Stress {
    pub fn new(circuit: &Circuit) -> Self {
        let mut s = Stress { s: vec![], limits: vec![], electrolytic: vec![] };
        s.resize(circuit);
        s
    }

    fn resize(&mut self, circuit: &Circuit) {
        let n = circuit.components.len();
        let st = State { power: 0.0, current: 0.0, vpeak: 0.0, reverse: 0.0 };
        self.s.resize(n, st);
        self.limits.resize(n, circuit::Rating::NONE);
        self.electrolytic.resize(n, false);
    }

    /// Fold in the simulator state after a step of `dt` seconds.
    pub fn update(&mut self, sim: &Simulator, circuit: &Circuit, dt: f64) {
        if self.s.len() != circuit.components.len() {
            self.resize(circuit); // circuit edited without a new Stress: allocates once
        }
        let a_avg = 1.0 - (-dt / AVG_TAU).exp();
        let decay = (-dt / PEAK_TAU).exp();
        for (i, c) in circuit.components.iter().enumerate() {
            let st = &mut self.s[i];
            let (mut p, mut imax) = (0.0, 0.0f64);
            for k in 0..c.kind.pin_offsets().len() {
                let cur = sim.pin_current(i, k);
                p += sim.pin_voltage(i, k) * cur;
                imax = imax.max(cur.abs());
            }
            st.power += (p - st.power) * a_avg;
            st.current += (imax - st.current) * a_avg;
            let v = vpair(&c.kind).map_or(0.0, |(a, b)| sim.pin_voltage(i, a) - sim.pin_voltage(i, b));
            st.vpeak = (st.vpeak * decay).max(v.abs());
            st.reverse = (st.reverse * decay).max(-v);
            let r = &c.rating;
            self.limits[i] = *r;
            self.electrolytic[i] = matches!(c.kind, Kind::Electrolytic { .. });
        }
    }

    /// Average dissipation of component `i`, W (negative for a source delivering power).
    pub fn power(&self, i: usize) -> f64 {
        self.s.get(i).map_or(0.0, |s| s.power)
    }

    /// Every limit exceeded right now.
    pub fn issues(&self) -> Vec<StressIssue> {
        let mut out = vec![];
        for (comp, (s, r)) in self.s.iter().zip(&self.limits).enumerate() {
            let mut check = |what, value: f64, limit: Option<f64>| {
                if let Some(limit) = limit.filter(|&l| value > l) {
                    out.push(StressIssue { comp, what, value, limit });
                }
            };
            check(StressKind::OverVoltage, s.vpeak, r.vmax);
            if self.electrolytic[comp] {
                check(StressKind::ReverseVoltage, s.reverse, Some(REVERSE_LIMIT));
            }
            check(StressKind::OverCurrent, s.current, r.imax);
            check(StressKind::OverPower, s.power, r.pmax);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testutil::ckt;
    use circuit::{Rating, Waveform};

    fn dc(v: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: v, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
    }

    /// Simulate the (static) circuit, then run the stress evaluation for `secs` of averaging time.
    fn run(c: &Circuit, secs: f64) -> Stress {
        let mut sim = Simulator::new(c).unwrap();
        sim.step(1e-3).unwrap();
        let mut st = Stress::new(c);
        // DC circuit: the electrical state is settled, only the averaging filters need the time.
        for _ in 0..(secs as usize) {
            st.update(&sim, c, 1.0);
        }
        st
    }

    fn has(st: &Stress, comp: usize, what: StressKind) -> bool {
        st.issues().iter().any(|i| i.comp == comp && i.what == what)
    }

    #[test]
    fn resistor_overpower() {
        for (v, over) in [(20.0, true), (10.0, false)] {
            let mut c = ckt(&[(dc(v), &["a", "0"]), (Kind::Resistor { ohms: 1e3 }, &["a", "0"]), (Kind::Ground, &["0"])]);
            c.components[1].rating = Rating::presets(&c.components[1].kind)[0].1; // 0,25 W
            let st = run(&c, 5.0);
            assert!((st.power(1) - v * v / 1e3).abs() < 1e-3, "{}", st.power(1));
            assert_eq!(has(&st, 1, StressKind::OverPower), over, "{v} V");
            assert!(!has(&st, 1, StressKind::OverVoltage));
        }
    }

    #[test]
    fn regulator_overpower_not_overcurrent() {
        // 12 V → 5 V linear regulator into 10 Ω: 3,5 W dissipated, 0,5 A.
        let mut c = ckt(&[
            (dc(12.0), &["in", "0"]),
            (Kind::Regulator { vout: 5.0, dropout: 2.0, iq: 0.0 }, &["in", "0", "out"]),
            (Kind::Resistor { ohms: 10.0 }, &["out", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        c.components[1].rating = Rating { vmax: Some(35.0), imax: Some(1.0), pmax: Some(2.0) };
        let st = run(&c, 5.0);
        assert!((st.power(1) - 3.5).abs() < 0.02, "{}", st.power(1));
        assert!(has(&st, 1, StressKind::OverPower));
        assert!(!has(&st, 1, StressKind::OverCurrent) && !has(&st, 1, StressKind::OverVoltage));
    }

    #[test]
    fn electrolytic_reverse_and_overvoltage() {
        let mut c = ckt(&[(dc(5.0), &["a", "0"]), (Kind::Electrolytic { farads: 1e-6, esr: 0.1 }, &["0", "a"]), (Kind::Electrolytic { farads: 1e-6, esr: 0.1 }, &["a", "0"]), (Kind::Ground, &["0"])]);
        c.components[2].rating = Rating { vmax: Some(4.0), ..Rating::NONE };
        let st = run(&c, 2.0);
        assert!(has(&st, 1, StressKind::ReverseVoltage));
        assert!(!has(&st, 2, StressKind::ReverseVoltage));
        let ov = st.issues().into_iter().find(|i| i.comp == 2 && i.what == StressKind::OverVoltage).unwrap();
        assert!((ov.value - 5.0).abs() < 0.01 && ov.limit == 4.0);
    }

    #[test]
    fn bjt_vce_and_current() {
        // NPN saturated by its base resistor: VCE small, IC ≈ 12 V / 100 Ω over 100 mA.
        let mut c = ckt(&[
            (dc(12.0), &["v", "0"]),
            (Kind::Resistor { ohms: 100.0 }, &["v", "c"]),
            (Kind::Resistor { ohms: 1e3 }, &["v", "b"]),
            (Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, &["c", "b", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        c.components[3].rating = Rating { vmax: Some(1.0), imax: Some(0.1), ..Rating::NONE };
        let st = run(&c, 2.0);
        assert!(has(&st, 3, StressKind::OverCurrent));
        assert!(!has(&st, 3, StressKind::OverVoltage), "VCE(sat) is checked, not VCB");
    }
}
