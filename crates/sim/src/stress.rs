//! Live stress evaluation: average dissipation, junction temperature (first-order thermal RC) and
//! overstress against each component's `Rating`. Call `update` after every `Simulator::step`.

use crate::Simulator;
use circuit::{Circuit, Kind, RTH_CS, heatsink};

/// Averaging time of power and current (covers several mains periods).
const AVG_TAU: f64 = 0.1;
/// Decay of the held voltage peaks.
const PEAK_TAU: f64 = 1.0;
/// Thermal time constant without a heatsink (small package in free air, ~1 J/K × RθJA).
// shortcut: one constant for every package, upgrade if Rating ever carries the package's own τ.
const TAU_FREE_AIR: f64 = 30.0;
/// Reverse voltage an electrolytic capacitor tolerates.
const REVERSE_LIMIT: f64 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StressKind {
    OverVoltage,
    ReverseVoltage,
    OverCurrent,
    OverPower,
    OverTemp,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StressIssue {
    /// Component index in the circuit.
    pub comp: usize,
    pub what: StressKind,
    /// Measured value (V, A, W or °C) and the limit it exceeds.
    pub value: f64,
    pub limit: f64,
}

#[derive(Clone, Copy, Debug)]
struct State {
    power: f64,
    current: f64,
    vpeak: f64,
    reverse: f64,
    tj: f64,
    /// Rated junction-to-ambient path is known (the last update had a thermal resistance).
    thermal: bool,
}

pub struct Stress {
    ambient: f64,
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
        let mut s = Stress { ambient: 25.0, s: vec![], limits: vec![], electrolytic: vec![] };
        s.resize(circuit);
        s
    }

    fn resize(&mut self, circuit: &Circuit) {
        let n = circuit.components.len();
        let st = State { power: 0.0, current: 0.0, vpeak: 0.0, reverse: 0.0, tj: self.ambient, thermal: false };
        self.s.resize(n, st);
        self.limits.resize(n, circuit::Rating::NONE);
        self.electrolytic.resize(n, false);
    }

    /// Ambient temperature, °C (default 25).
    pub fn set_ambient(&mut self, celsius: f64) {
        for s in &mut self.s {
            s.tj += celsius - self.ambient;
        }
        self.ambient = celsius;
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
            let hs = c.heatsink.as_deref().and_then(heatsink);
            let path = match (hs, r.rth_jc) {
                (Some(h), Some(jc)) => Some((jc + RTH_CS + h.rth_sa, h.tau_s)),
                _ => r.rth_ja.map(|ja| (ja, TAU_FREE_AIR)),
            };
            st.thermal = path.is_some();
            if let Some((rth, tau)) = path {
                let target = self.ambient + st.power.max(0.0) * rth;
                st.tj += (target - st.tj) * (1.0 - (-dt / tau).exp());
            }
            self.limits[i] = *r;
            self.electrolytic[i] = matches!(c.kind, Kind::Electrolytic { .. });
        }
    }

    /// Average dissipation of component `i`, W (negative for a source delivering power).
    pub fn power(&self, i: usize) -> f64 {
        self.s.get(i).map_or(0.0, |s| s.power)
    }

    /// Junction temperature of component `i`, °C, when its rating gives a thermal resistance.
    pub fn tj(&self, i: usize) -> Option<f64> {
        self.s.get(i).filter(|s| s.thermal).map(|s| s.tj)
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
            if s.thermal {
                check(StressKind::OverTemp, s.tj, r.tj_max);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::ckt;
    use circuit::{Rating, Waveform, rating};

    fn dc(v: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: v, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
    }

    /// Simulate the (static) circuit, then run the stress evaluation for `secs` of thermal time.
    fn run(c: &Circuit, secs: f64) -> Stress {
        let mut sim = Simulator::new(c).unwrap();
        sim.step(1e-3).unwrap();
        let mut st = Stress::new(c);
        // DC circuit: the electrical state is settled, only the thermal filters need the time.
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
            assert!(st.tj(1).is_none());
        }
    }

    #[test]
    fn regulator_junction_temperature() {
        let build = |sink: Option<&str>| {
            let mut c = ckt(&[
                (dc(12.0), &["in", "0"]),
                (Kind::Regulator { vout: 5.0, dropout: 2.0, iq: 0.0 }, &["in", "0", "out"]),
                (Kind::Resistor { ohms: 10.0 }, &["out", "0"]),
                (Kind::Ground, &["0"]),
            ]);
            c.components[1].rating = Rating { vmax: Some(35.0), imax: Some(1.0), ..rating::TO220 };
            c.components[1].heatsink = sink.map(String::from);
            run(&c, 3000.0)
        };
        let free = build(None);
        assert!((free.power(1) - 3.5).abs() < 0.02, "{}", free.power(1));
        let tj = free.tj(1).unwrap();
        assert!((tj - (25.0 + 3.5 * 62.5)).abs() < 2.0, "{tj}");
        assert!(has(&free, 1, StressKind::OverTemp));
        assert!(!has(&free, 1, StressKind::OverCurrent) && !has(&free, 1, StressKind::OverVoltage));
        let sunk = build(Some("Fischer SK 104 50,8"));
        let tj = sunk.tj(1).unwrap();
        assert!((tj - (25.0 + 3.5 * (3.0 + RTH_CS + 9.0))).abs() < 1.0, "{tj}");
        assert!(sunk.issues().is_empty(), "{:?}", sunk.issues());
        // Hotter room, hotter junction: 14,4 mW in a TO-220 at 50 °C.
        let mut c = ckt(&[(dc(12.0), &["in", "0"]), (Kind::Resistor { ohms: 1e4 }, &["in", "0"]), (Kind::Ground, &["0"])]);
        c.components[1].rating = rating::TO220;
        let mut sim = Simulator::new(&c).unwrap();
        sim.step(1e-3).unwrap();
        let mut st = Stress::new(&c);
        st.set_ambient(50.0);
        assert!(st.tj(1).is_none(), "no thermal state before the first update");
        for _ in 0..300 {
            st.update(&sim, &c, 1.0);
        }
        assert!((st.tj(1).unwrap() - (50.0 + 0.0144 * 62.5)).abs() < 0.01);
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
        c.components[3].rating = Rating { vmax: Some(1.0), imax: Some(0.1), ..rating::TO92 };
        let st = run(&c, 2.0);
        assert!(has(&st, 3, StressKind::OverCurrent));
        assert!(!has(&st, 3, StressKind::OverVoltage), "VCE(sat) is checked, not VCB");
    }
}
