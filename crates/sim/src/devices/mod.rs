//! Device models, one file per family: each has its stamp (`stamp`, or `nl` for the three-terminal
//! nonlinear models linearized by `nl3`), its pin currents (`current`) and its tests. This file
//! holds the per-part state `Comp`, the dispatch by `Kind`, and the helpers several families share
//! (silicon junctions, contacts and their arcs).

mod bjt;
mod diode;
mod logic;
mod magnetic;
mod mos;
mod opamp;
mod opto;
mod passive;
mod regulator;
mod sources;
mod thyristor;

pub(crate) use magnetic::MOTOR_B;
#[cfg(test)]
pub(crate) use {diode::ZENER_IBV, passive::CRY_C1, regulator::{BUCK_DROP, BUCK_ROUT}};

use crate::engine::{Mna, ix, junc, volt};
use circuit::{Kind, VT};

/// Most pins of any kind (12-way connector).
pub(crate) const MAX_PINS: usize = 12;
pub(crate) const GOUT: f64 = 0.1; // logic outputs: 10 ohm
pub(crate) const BJT_IS: f64 = 1e-14; // also the silicon diode of bridges, thyristors, gate junctions

pub(crate) struct Comp {
    pub(crate) kind: Kind,
    pub(crate) nd: Vec<usize>,
    pub(crate) br: usize,
    /// Reactive state: voltage across and current through (C, L, transformer magnetizing).
    pub(crate) v: f64,
    pub(crate) i: f64,
    /// Companion model: i = g*v + ih.
    pub(crate) g: f64,
    pub(crate) ih: f64,
    /// Limited junction voltages for Newton; contact arcs use two per contact (4 contacts at most).
    pub(crate) vl: [f64; 8],
    /// Latched/logic state: flip-flop Q, fuse blown, relay energized, thyristor/triac on, 555 and comparator output.
    pub(crate) q: bool,
    pub(crate) clk: bool,
    /// The last trapezoidal step flipped the derivative (coil voltage, capacitor current) without
    /// moving the state (see `unring`).
    pub(crate) ring: bool,
    /// Target output voltages of logic outputs.
    pub(crate) out: [f64; 2],
    /// Kind-specific state: fuse overload time, motor speed (0), crystal BVD state.
    pub(crate) s: [f64; 10],
    /// Truncation error history of each `states` entry at the last accepted step: value,
    /// derivative, and the derivative's divided difference over that step.
    pub(crate) lte: [[f64; 3]; 2],
}

/// Event logic result: next (q, clk, out), and whether a diac just fired.
type Discrete = Option<(bool, bool, [f64; 2], bool)>;

/// Pin rows of a part (`ix` of each node), as `build` passes them.
type Pins = [Option<usize>; MAX_PINS];

/// True for the kinds whose pin currents do not sum to 0: the missing current flows to/from
/// ground (node 0) through an implicit supply.
pub fn implicit_ground(k: &Kind) -> bool {
    matches!(k, Kind::OpAmp { .. } | Kind::Logic { .. } | Kind::DFlipFlop { .. } | Kind::Comparator { .. } | Kind::LogicInput { .. } | Kind::Clock { .. } | Kind::Rail { .. })
}

/// Extra MNA unknowns (branch currents) of a part.
pub(crate) fn branches(k: &Kind) -> usize {
    match k {
        Kind::VoltageSource { .. } | Kind::Ammeter | Kind::Transformer { .. } | Kind::Battery { .. } | Kind::Regulator { .. } | Kind::BuckRegulator { .. } | Kind::Rail { .. } => 1,
        Kind::SymSupply { .. } | Kind::CenterTapTransformer { .. } => 2,
        _ => 0,
    }
}

/// Parts that need Newton iterations.
pub(crate) fn nonlinear(k: &Kind) -> bool {
    matches!(
        k,
        Kind::Diode { .. } | Kind::Led { .. } | Kind::Zener { .. } | Kind::Npn { .. } | Kind::Pnp { .. } | Kind::NMos { .. } | Kind::PMos { .. } | Kind::OpAmp { .. }
            | Kind::Bridge | Kind::Regulator { .. } | Kind::Thyristor { .. } | Kind::Triac { .. } | Kind::Schottky { .. } | Kind::NJfet { .. } | Kind::PJfet { .. } | Kind::OpAmp5 { .. }
            | Kind::Igbt { .. } | Kind::Optocoupler { .. } | Kind::Varistor { .. } | Kind::Diac { .. }
            | Kind::ShuntRef { .. } | Kind::BuckRegulator { .. } | Kind::TempSensor { .. } | Kind::OptoTriac { .. }
    )
}

/// Coils and motors: the parts that can push an open contact past its arc voltage.
pub(crate) fn inductive(k: &Kind) -> bool {
    matches!(
        k,
        Kind::Inductor { .. } | Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } | Kind::DcMotor { .. } | Kind::UniversalMotor { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. }
    )
}

/// Stamp part `c` (index `idx`) at iterate `x`, time `t`. Returns true if a junction voltage was limited.
#[allow(clippy::too_many_arguments)]
pub(crate) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins, x: &[f64], t: f64, idx: usize, gcap: f64) -> bool {
    match c.kind {
        Kind::Resistor { .. } | Kind::Lamp { .. } | Kind::Buzzer { .. } | Kind::Speaker { .. } | Kind::Fuse { .. } | Kind::Ldr { .. } | Kind::Thermistor { .. } | Kind::Switch { .. } | Kind::PushButton { .. }
        | Kind::Potentiometer { .. } | Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } | Kind::Crystal { .. } | Kind::Varistor { .. } | Kind::SwitchSpdt { .. } => passive::stamp(m, c, n, x),
        Kind::DcMotor { .. } | Kind::UniversalMotor { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } | Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } => magnetic::stamp(m, c, n),
        Kind::Diac { .. } | Kind::Bridge => diode::stamp(m, c, n, x),
        Kind::LogicInput { .. } | Kind::Clock { .. } | Kind::Timer555 | Kind::Logic { .. } | Kind::DFlipFlop { .. } => logic::stamp(m, c, n, t),
        Kind::Optocoupler { .. } => opto::stamp(m, c, n, x),
        Kind::Battery { .. } | Kind::SymSupply { .. } | Kind::VoltageSource { .. } | Kind::Ammeter | Kind::Rail { .. } | Kind::CurrentSource { .. } => sources::stamp(m, c, n, t, idx),
        Kind::Regulator { .. } | Kind::BuckRegulator { .. } | Kind::TempSensor { .. } => regulator::stamp(m, c, n, x),
        Kind::OptoTriac { .. } | Kind::Thyristor { .. } | Kind::Triac { .. } => thyristor::stamp(m, c, n, x),
        Kind::Comparator { .. } | Kind::OpAmp5 { .. } => opamp::stamp(m, c, n, x, gcap),
        _ => {
            let nodes = [c.nd[0], c.nd.get(1).copied().unwrap_or(0), c.nd.get(2).copied().unwrap_or(0)];
            let v = nodes.map(|k| volt(x, k));
            let mut limited = false;
            if let Some(d) = nl3(&c.kind, v, &mut c.vl, true, gcap) {
                limited |= d.limited;
                for t in 0..3 {
                    for j in 0..3 {
                        m.add(ix(nodes[t]), ix(nodes[j]), d.j[t][j]);
                    }
                    m.rhs(ix(nodes[t]), -d.ieq[t]);
                }
            }
            if matches!(c.kind, Kind::Npn { .. } | Kind::Pnp { .. }) {
                bjt::stamp_caps(m, c, nodes);
            }
            limited
        }
    }
}

/// Currents into each pin of part `c` at solution `x` (`out` comes zeroed), contact arcs aside.
pub(crate) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    match c.kind {
        Kind::Resistor { .. } | Kind::Lamp { .. } | Kind::Buzzer { .. } | Kind::Speaker { .. } | Kind::Fuse { .. } | Kind::Ldr { .. } | Kind::Thermistor { .. } | Kind::Switch { .. } | Kind::PushButton { .. }
        | Kind::Potentiometer { .. } | Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } | Kind::Crystal { .. } | Kind::Varistor { .. } | Kind::SwitchSpdt { .. } => passive::current(c, x, out),
        Kind::DcMotor { .. } | Kind::UniversalMotor { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } | Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } => magnetic::current(c, x, out),
        Kind::Diac { .. } | Kind::Bridge => diode::current(c, x, out),
        Kind::LogicInput { .. } | Kind::Clock { .. } | Kind::Timer555 | Kind::Logic { .. } | Kind::DFlipFlop { .. } => logic::current(c, x, out),
        Kind::Optocoupler { .. } => opto::current(c, x, out),
        Kind::Battery { .. } | Kind::SymSupply { .. } | Kind::VoltageSource { .. } | Kind::Ammeter | Kind::Rail { .. } | Kind::CurrentSource { .. } => sources::current(c, x, out),
        Kind::Regulator { .. } | Kind::BuckRegulator { .. } | Kind::TempSensor { .. } => regulator::current(c, x, out),
        Kind::OptoTriac { .. } | Kind::Thyristor { .. } | Kind::Triac { .. } => thyristor::current(c, x, out),
        Kind::Comparator { .. } | Kind::OpAmp5 { .. } => opamp::current(c, x, out),
        _ => {
            let nodes = [c.nd[0], c.nd.get(1).copied().unwrap_or(0), c.nd.get(2).copied().unwrap_or(0)];
            let vs = nodes.map(|k| volt(x, k));
            if let Some(d) = nl3(&c.kind, vs, &mut [0.0; 2], false, f64::INFINITY) {
                for (o, i) in out.iter_mut().zip(d.i) {
                    *o = i;
                }
            }
            if matches!(c.kind, Kind::Npn { .. } | Kind::Pnp { .. }) {
                for (o, i) in out.iter_mut().zip(bjt::cap_currents(c, x)) {
                    *o += i;
                }
            }
        }
    }
}

/// Event logic of a part at solution `x`. None for parts without discrete state. Pure, so the
/// stepper can probe interpolated solutions.
pub(crate) fn discrete(c: &Comp, x: &[f64], init: bool) -> Discrete {
    match c.kind {
        Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } => magnetic::discrete(c, x),
        Kind::Diac { .. } => diode::discrete(c, x),
        Kind::Thyristor { .. } | Kind::Triac { .. } | Kind::OptoTriac { .. } => thyristor::discrete(c, x),
        Kind::Comparator { .. } => opamp::discrete(c, x),
        Kind::Timer555 | Kind::Logic { .. } | Kind::DFlipFlop { .. } => logic::discrete(c, x, init),
        _ => None,
    }
}

/// Companion model of a reactive part for a step of length `h` (`be`: backward Euler; `init`: the
/// t = 0 operating point).
pub(crate) fn companion(c: &mut Comp, h: f64, be: bool, init: bool) {
    match c.kind {
        Kind::Npn { .. } | Kind::Pnp { .. } => bjt::companion(c, h, init),
        Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } | Kind::Crystal { .. } => passive::companion(c, h, be),
        Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } | Kind::UniversalMotor { .. } | Kind::DcMotor { .. } => magnetic::companion(c, h, be),
        _ => {}
    }
}

/// Store a part's reactive state after a solved step. Returns true if a fuse blew.
pub(crate) fn commit(c: &mut Comp, x: &[f64], h: f64, be: bool) -> bool {
    match c.kind {
        Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } | Kind::Crystal { .. } | Kind::Fuse { .. } => passive::commit(c, x, h, be),
        Kind::Npn { .. } | Kind::Pnp { .. } => {
            bjt::commit(c, x);
            false
        }
        Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } | Kind::DcMotor { .. } | Kind::UniversalMotor { .. } => {
            magnetic::commit(c, x, h, be);
            false
        }
        _ => false,
    }
}

/// Linearized three-terminal model.
struct Nl {
    /// Currents into each terminal at the (limited) operating point.
    i: [f64; 3],
    j: [[f64; 3]; 3],
    ieq: [f64; 3],
    limited: bool,
}

impl Nl {
    fn new() -> Self {
        Nl { i: [0.0; 3], j: [[0.0; 3]; 3], ieq: [0.0; 3], limited: false }
    }
}

/// Linearized model of a nonlinear device at terminal voltages `v`.
/// With `limit` false the exact operating point is used and `vl` is left alone.
fn nl3(kind: &Kind, v: [f64; 3], vl: &mut [f64], limit: bool, gcap: f64) -> Option<Nl> {
    Some(match kind {
        Kind::Diode { .. } | Kind::Led { .. } | Kind::Zener { .. } | Kind::Schottky { .. } => diode::nl(kind, v, vl, limit),
        Kind::Npn { .. } | Kind::Pnp { .. } => bjt::nl(kind, v, vl, limit),
        Kind::NMos { .. } | Kind::PMos { .. } | Kind::NJfet { .. } | Kind::PJfet { .. } | Kind::Igbt { .. } => mos::nl(kind, v, vl, limit),
        Kind::ShuntRef { vref } => regulator::tl431_nl(*vref, v),
        Kind::OpAmp { gain, vpos, vneg } => opamp::nl(*gain, *vpos, *vneg, v, gcap),
        _ => return None,
    })
}

pub(crate) fn sgn(x: f64) -> f64 {
    if x > 0.0 { 1.0 } else if x < 0.0 { -1.0 } else { 0.0 }
}

/// Junction from node `a` to node `k` (exponential, with Newton limiting), stamped at iterate `x`.
/// Returns true if the voltage was limited.
fn jn(m: &mut Mna, a: usize, k: usize, x: &[f64], old: &mut f64, is: f64, vt: f64) -> bool {
    jn_off(m, a, k, x, old, is, vt, 0.0)
}

/// `jn` shifted by `off` volts: is·(e^((v − off)/vt) − e^(−off/vt)), `is` flowing at v = off.
#[allow(clippy::too_many_arguments)]
fn jn_off(m: &mut Mna, a: usize, k: usize, x: &[f64], old: &mut f64, is: f64, vt: f64, off: f64) -> bool {
    let (w, l) = crate::engine::lim(volt(x, a) - volt(x, k) - off, old, vt, is, true);
    let (f, g) = junc(w, is, vt, (-off / vt).exp());
    m.g(ix(a), ix(k), g);
    m.src(ix(a), ix(k), f - g * (w + off));
    l
}

/// Exact current of a silicon junction from node `a` to node `k`.
fn jn_i(x: &[f64], a: usize, k: usize) -> f64 {
    junc(volt(x, a) - volt(x, k), BJT_IS, VT, 1.0).0
}

/// Trapezoidal ringing: once an inductor's current stops changing (its diode turned off, its contact
/// opened), the trapezoidal rule flips its voltage sign every step, forever; likewise the current of a
/// capacitor whose voltage gets pinned (a regulator entering regulation). Two steps in a row whose
/// state change is under a tenth of the derivative swing mark it (a resolved wave never flips twice in
/// a row): restart from the backward-Euler derivative `d` of the step, the mean of the two.
fn unring(d: &mut f64, d0: f64, ring: &mut bool, trap: bool) {
    let flip = trap && (*d + d0).abs() < 0.1 * (*d - d0).abs();
    if flip && *ring {
        *d = (*d + d0) / 2.0;
    }
    *ring = flip;
}

/// Contacts of a part, as pin pairs.
pub(crate) fn contacts(k: &Kind) -> &'static [(usize, usize)] {
    match k {
        Kind::Switch { .. } | Kind::PushButton { .. } => &[(0, 1)],
        Kind::Relay { .. } => &[(2, 3)],
        Kind::RelaySpdt { .. } => &[(2, 3), (2, 4)],
        Kind::RelayDpdt { .. } => &[(2, 3), (2, 4), (5, 6), (5, 7)],
        Kind::SwitchSpdt { .. } => &[(0, 1), (0, 2)],
        _ => &[],
    }
}

/// Conductance of a closed (1 mΩ) or open (1 GΩ) contact.
fn contact(on: bool) -> f64 {
    if on { 1e3 } else { 1e-9 }
}

/// Contact arc: an opening contact breaks down instead of acting as a 1 GΩ gap, so a coil or motor
/// cut without a flyback diode spikes to a few hundred volts (1 mA at 500 V, ×e every 20 V, ~20 A
/// at 700 V), not to the L·i/h of a step (60 kV for 1 H, 0.6 A, 10 µs). Two antiparallel junctions.
/// shortcut: the gap never widens, so a contact left open also holds only ~500 V (in circuits with a
/// coil or motor); model the gap's recovery over time if kilovolt circuits are ever needed.
const ARC_VT: f64 = 20.0;
const ARC_IS: f64 = 1.388_794_386_496_402e-14; // 1e-3·e^(-500/20)

pub(crate) fn arc(m: &mut Mna, a: usize, b: usize, x: &[f64], vl: &mut [f64]) -> bool {
    let l = jn(m, a, b, x, &mut vl[0], ARC_IS, ARC_VT);
    jn(m, b, a, x, &mut vl[1], ARC_IS, ARC_VT) | l
}

pub(crate) fn arc_i(x: &[f64], a: usize, b: usize) -> f64 {
    let u = volt(x, a) - volt(x, b);
    junc(u, ARC_IS, ARC_VT, 1.0).0 - junc(-u, ARC_IS, ARC_VT, 1.0).0
}
