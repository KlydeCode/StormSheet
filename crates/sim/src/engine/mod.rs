//! The solver: `Simulator` (state, construction from the netlist, results), the MNA system
//! (`mna`), Newton-Raphson (`newton`) and time stepping (`step`). Device models are in `devices`.

mod mna;
mod newton;
mod step;

pub(crate) use mna::{Mna, ix, volt, vsrc};
pub(crate) use newton::{fetlim, junc, junc_x, lim, limvds, pnjlim, xmax};

use crate::SimError;
use crate::devices::{self, Comp, MAX_PINS, implicit_ground};
use circuit::{Circuit, Kind, Start};

pub struct Simulator {
    time: f64,
    comps: Vec<Comp>,
    nn: usize,
    m: Mna,
    x: Vec<f64>,
    /// Scratch vectors: Newton iterate, Newton solution, state saved before a step, solve noise.
    xi: Vec<f64>,
    xn: Vec<f64>,
    xs: Vec<f64>,
    xe: Vec<f64>,
    pin_i: Vec<Vec<f64>>,
    nonlinear: bool,
    /// Contacts arc when forced open (see `devices::arc`).
    arcs: bool,
    has_opamp: bool,
    gcap: f64,
    /// Backward-Euler steps still to take, after a start or a discrete change (see `prepare`).
    be: u8,
    /// One node per galvanically isolated island (e.g. a transformer secondary) with no path to
    /// ground: tied to ground so its common-mode voltage is defined. No current flows in the tie.
    tie: Vec<usize>,
    /// A diac fired in the last `prepare`: the next steps start at REFINE_H.
    refine: bool,
    /// Newton tolerance, relative; also the truncation error allowed per step (`set_reltol`).
    reltol: f64,
    /// Longest step the truncation error allows now (∞ until a reactive state constrains it).
    h_lte: f64,
    /// Length of the backward-Euler micro-steps after a discrete change (0: not chosen yet).
    h_be: f64,
    /// Extra micro-steps taken since the discrete change (see `settled`).
    be_n: u8,
    /// Length of the last accepted step.
    h_prev: f64,
    /// Consistent derivative points behind the current time: 0 just after a discrete change,
    /// 1 after one step (first-order error estimate), 2 (divided differences, trapezoidal estimate).
    hist: u8,
    /// Peak-held amplitude of the volt / ampere / rad/s signals (decays over SCALE_HOLD): the
    /// tolerances are relative to it, so a state crossing zero keeps a sensible tolerance.
    scale: [f64; 3],
    /// Precision of the event being located (0 = none in progress).
    ev_tol: f64,
    /// The solution changed since the event logic last ran (it runs once per accepted step).
    fresh: bool,
    /// A fuse blew in the last `commit`.
    blown: bool,
    /// Parts whose state `commit` changes, parts with event logic, sources that vary in time.
    dyn_idx: Vec<usize>,
    ev_idx: Vec<usize>,
    src_idx: Vec<usize>,
    /// `dyn_idx` states saved before a `commit` that may be rejected: v, i, s, q, ring; and `be`.
    snap: Vec<(f64, f64, [f64; 10], bool, bool)>,
    snap_be: u8,
    /// Accepted steps, rejected attempts, LU factorizations (reported by the bench).
    pub(crate) stats: [u64; 3],
}

/// Galvanically isolated islands (pins joined through each part, except across transformer,
/// relay and optocoupler barriers) that do not reach ground: one matrix index per island.
fn floating_islands(comps: &[Comp], node_count: usize) -> Vec<usize> {
    let mut p: Vec<usize> = (0..node_count).collect();
    let mut join = |a: usize, b: usize| {
        let (ra, rb) = (circuit::uf_find(&mut p, a), circuit::uf_find(&mut p, b));
        p[ra] = rb;
    };
    for c in comps {
        let groups: &[&[usize]] = match c.kind {
            Kind::Transformer { .. } | Kind::Relay { .. } | Kind::Optocoupler { .. } | Kind::OptoTriac { .. } => &[&[0, 1], &[2, 3]],
            Kind::RelaySpdt { .. } | Kind::CenterTapTransformer { .. } => &[&[0, 1], &[2, 3, 4]],
            Kind::RelayDpdt { .. } => &[&[0, 1], &[2, 3, 4], &[5, 6, 7]],
            Kind::Connector { .. } => continue, // every pin is its own net
            _ => &[],
        };
        if groups.is_empty() {
            for &n in &c.nd[1.min(c.nd.len())..] {
                join(c.nd[0], n);
            }
            if implicit_ground(&c.kind) && !c.nd.is_empty() {
                join(c.nd[0], 0);
            }
        }
        for g in groups {
            for &k in &g[1..] {
                join(c.nd[g[0]], c.nd[k]);
            }
        }
    }
    let g = circuit::uf_find(&mut p, 0);
    let mut seen = vec![false; node_count];
    let mut tie = vec![];
    for n in 1..node_count {
        let r = circuit::uf_find(&mut p, n);
        if r != g && !seen[r] {
            seen[r] = true;
            tie.push(n - 1);
        }
    }
    tie
}

impl Simulator {
    /// Build from a circuit (uses `circuit.netlist()`); component indices match `circuit.components`.
    /// Starts as the circuit's `start` setting says.
    pub fn new(circuit: &Circuit) -> Result<Self, SimError> {
        Self::with_start(circuit, circuit.start)
    }

    /// `new`, with the start chosen here: from the DC operating point, or power switched on at t = 0.
    /// An operating point that cannot be found falls back to the power-on start.
    pub fn with_start(circuit: &Circuit, start: Start) -> Result<Self, SimError> {
        let net = circuit.netlist();
        let nn = net.node_count.saturating_sub(1);
        let mut nb = 0;
        let comps: Vec<Comp> = circuit
            .components
            .iter()
            .zip(&net.pin_nodes)
            .map(|(c, nd)| {
                let branches = devices::branches(&c.kind);
                assert!(nd.len() <= MAX_PINS, "{:?}: more than {MAX_PINS} pins", c.kind);
                let br = if branches > 0 { nn + nb } else { usize::MAX };
                nb += branches;
                Comp { kind: c.kind.clone(), nd: nd.clone(), br, v: 0.0, i: 0.0, g: 0.0, ih: 0.0, vl: [0.0; 8], q: false, clk: false, ring: false, out: [0.0; 2], s: [0.0; 10], lte: [[0.0; 3]; 2] }
            })
            .collect();
        let n = nn + nb;
        // Only a coil or a motor can push an open contact past its arc voltage.
        let inductive = comps.iter().any(|c| devices::inductive(&c.kind));
        let arcs = inductive && comps.iter().any(|c| !devices::contacts(&c.kind).is_empty());
        let mut s = Simulator {
            time: 0.0,
            arcs,
            nonlinear: arcs || comps.iter().any(|c| devices::nonlinear(&c.kind)),
            has_opamp: comps.iter().any(|c| matches!(c.kind, Kind::OpAmp { .. } | Kind::OpAmp5 { .. })),
            pin_i: comps.iter().map(|c| vec![0.0; c.nd.len()]).collect(),
            comps,
            nn,
            m: Mna { n, a: vec![0.0; n * n], b: vec![0.0; n], key: vec![], lu: vec![0.0; n * n], piv: vec![0; n], nz: Vec::with_capacity(n) },
            x: vec![0.0; n],
            xi: vec![0.0; n],
            xn: vec![0.0; n],
            xs: vec![0.0; n],
            xe: vec![0.0; n],
            gcap: f64::INFINITY,
            be: 0,
            tie: vec![],
            refine: false,
            reltol: 1e-4,
            h_lte: f64::INFINITY,
            h_be: 0.0,
            be_n: 0,
            h_prev: 0.0,
            hist: 0,
            scale: [0.0; 3],
            ev_tol: 0.0,
            fresh: false,
            blown: false,
            dyn_idx: vec![],
            ev_idx: vec![],
            src_idx: vec![],
            snap: vec![],
            snap_be: 0,
            stats: [0; 3],
        };
        s.tie = floating_islands(&s.comps, net.node_count);
        s.index();
        if start == Start::OperatingPoint && s.operating_point().is_err() {
            return Self::with_start(circuit, Start::PowerOn);
        }
        // t=0+: capacitors held at their voltage, coils at their current (0 at power-on, else the
        // operating point's). Repeat so gate chains settle.
        let has_logic = s.comps.iter().any(|c| matches!(c.kind, Kind::Logic { .. } | Kind::DFlipFlop { .. } | Kind::Timer555 | Kind::Comparator { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. }));
        // At least twice: the first nanosecond may charge a capacitor across a source at once (an
        // impulse current); the next one sees the settled derivatives (0 A in that capacitor).
        for _ in 0..if has_logic { 8 } else { 2 } {
            // 1 ns: capacitors act as 0 V shorts without 1e6 S stamps that cancel out on floating nodes.
            s.prepare(1e-9, true);
            s.solve_robust(0.0, true)?;
            s.commit(1e-9, true);
        }
        // Every derivative is now consistent with t = 0+ (capacitor currents, coil voltages): the
        // integration starts trapezoidal, from a valid history point.
        (s.be, s.hist, s.h_lte) = (0, 0, f64::INFINITY);
        s.accept_history(1e-9, false);
        s.finish();
        Ok(s)
    }

    /// DC operating point, sources at their t = 0 value: backward-Euler steps at t = 0 growing ×10
    /// from 1 µs to OP_H (pseudo-transient continuation), then at OP_H until the solution stops
    /// moving. Their companions tend to the DC models (capacitors open, coils and windings shorts,
    /// motors at their steady speed) and each step starts from the last solution, which Newton needs
    /// on hard circuits. States (capacitor voltages, coil currents) are left at the operating point,
    /// then nudged (`perturb`) so an oscillator, an unstable equilibrium there, starts. A relaxation
    /// oscillator (555, relay buzzer) has no operating point: it keeps flipping, and starts from
    /// wherever the last step left it.
    fn operating_point(&mut self) -> Result<(), SimError> {
        const OP_H: f64 = 1e3;
        let mut h = 1e-6;
        for _ in 0..30 {
            self.xs.copy_from_slice(&self.x);
            self.prepare(h, true);
            self.solve_robust(0.0, false)?;
            self.commit(h, true);
            // No time passes: a fuse does not heat (it would blow over OP_H at its rated current).
            for c in self.comps.iter_mut().filter(|c| matches!(c.kind, Kind::Fuse { .. })) {
                (c.s[0], c.q) = (0.0, false);
            }
            self.blown = false;
            let moved = self.x.iter().zip(&self.xs).any(|(a, b)| (a - b).abs() > 1e-9 + 1e-9 * a.abs().max(b.abs()));
            if h >= OP_H && !moved {
                break;
            }
            h = (h * 10.0).min(OP_H);
        }
        self.perturb();
        Ok(())
    }

    /// Deterministic nudge of every capacitor's voltage, tens of nV of different sizes and signs (as
    /// noise does in a real circuit), so a symmetric oscillator leaves its operating point.
    fn perturb(&mut self) {
        let mut k = 0.0;
        for c in self.comps.iter_mut() {
            if matches!(c.kind, Kind::Capacitor { .. } | Kind::Electrolytic { .. }) {
                k += 1.0;
                c.v += 1e-8 * k * if k % 2.0 == 0.0 { -1.0 } else { 1.0 };
            }
        }
    }

    /// Refresh parameters (values, switch states, source settings) without resetting state.
    /// Only valid when the topology (components, rotations, wires) is unchanged.
    pub fn update_params(&mut self, circuit: &Circuit) {
        let mut changed = false;
        for (c, new) in self.comps.iter_mut().zip(&circuit.components) {
            if c.kind != new.kind {
                c.kind = new.kind.clone();
                changed = true;
            }
        }
        if changed {
            self.discontinuity();
            self.index();
        }
    }

    /// Accuracy: Newton's relative tolerance, and the truncation error allowed per internal step
    /// relative to the circuit's signal amplitudes. Default 1e-4; 1e-3 is faster, 1e-5 more precise.
    pub fn set_reltol(&mut self, reltol: f64) {
        if reltol.is_finite() && reltol > 0.0 {
            self.reltol = reltol.clamp(1e-7, 1e-1);
        }
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// Voltage of a node relative to ground (node 0).
    pub fn node_voltage(&self, node: usize) -> f64 {
        if node == 0 || node > self.nn { 0.0 } else { self.x[node - 1] }
    }

    /// Voltage at pin `pin` of component `comp`.
    pub fn pin_voltage(&self, comp: usize, pin: usize) -> f64 {
        self.comps.get(comp).and_then(|c| c.nd.get(pin)).map_or(0.0, |&n| self.node_voltage(n))
    }

    /// Current flowing INTO the component through pin `pin` (amperes). Sums to 0 per component,
    /// except the parts whose supply is implicit and returns through ground (node 0): `OpAmp`,
    /// `Logic`, `DFlipFlop`, `Comparator`, `LogicInput`, `Clock` and `Rail` (see `implicit_ground`).
    pub fn pin_current(&self, comp: usize, pin: usize) -> f64 {
        self.pin_i.get(comp).and_then(|p| p.get(pin)).copied().unwrap_or(0.0)
    }

    /// Internal state of a component, meaning documented per `Kind` in core (fuse blown = 1,
    /// relay (SPDT, DPDT too) energized = 1, motor speed in rad/s, thyristor/triac/diac conducting = 1); 0 otherwise.
    pub fn state(&self, comp: usize) -> f64 {
        let Some(c) = self.comps.get(comp) else { return 0.0 };
        match c.kind {
            Kind::Fuse { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } | Kind::Thyristor { .. } | Kind::Triac { .. } | Kind::Diac { .. } | Kind::OptoTriac { .. } => f64::from(c.q),
            Kind::DcMotor { .. } | Kind::UniversalMotor { .. } => c.s[0],
            _ => 0.0,
        }
    }

    /// Pin currents from the final solution.
    fn finish(&mut self) {
        let x = &self.x;
        for (c, out) in self.comps.iter_mut().zip(self.pin_i.iter_mut()) {
            out.fill(0.0);
            devices::current(c, x, out);
        }
        if self.arcs {
            for (c, out) in self.comps.iter().zip(self.pin_i.iter_mut()) {
                for &(a, b) in devices::contacts(&c.kind) {
                    let i = devices::arc_i(x, c.nd[a], c.nd[b]);
                    out[a] += i;
                    out[b] -= i;
                }
            }
        }
    }
}
