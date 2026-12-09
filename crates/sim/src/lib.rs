//! StormSheet real-time simulator. CONTRACT used by the app: keep these signatures.
//! Implementation: modified nodal analysis, transient with companion models (trapezoidal,
//! backward Euler for two steps after a change or a discrete event), Newton-Raphson for nonlinear
//! parts, event logic for gates/flip-flops/relays (evaluated at the start of each internal step).
//! `step(dt)` picks its internal steps itself (local truncation error control, SPICE-style), so a
//! result does not depend on the dt the caller uses; threshold events (555, relay, comparator…)
//! are located inside the step, not at its end.
//!
//! Waveform convention (like a bench function generator): every wave swings offset ± vpp/2.
//! A 0/5 V logic clock is vpp 5, offset 2.5.

use circuit::{Circuit, Gate, Kind, VT, Waveform};

pub mod stress;

#[derive(Debug, Clone, PartialEq)]
pub enum SimError {
    /// Message in French, shown to the user (e.g. "Pas de masse dans le circuit").
    Invalid(String),
    /// The solver failed (singular matrix, no convergence).
    Diverged(String),
}

const GMIN: f64 = 1e-12;
const GOUT: f64 = 0.1; // logic outputs: 10 ohm
const GOP: f64 = 1.0; // op-amp output: 1 ohm
const BJT_IS: f64 = 1e-14; // also the silicon diode of bridges, thyristors, gate junctions
const MOTOR_B: f64 = 1e-8; // motor viscous friction, N·m·s
const CRY_C1: f64 = 1e-14; // crystal motional capacitance
const CRY_CP: f64 = 5e-12; // crystal shunt capacitance
/// Fuse melting model: heat θ = (I/In)² low-passed over FUSE_TAU, melts at FUSE_THETA, so it holds
/// forever under 1.8·In and is adiabatic (I²t) far above: 10·In melts in 0.033·τ, i.e. ~10 ms for
/// a fast "F" fuse and ~100 ms for a slow-blow "T" one (IEC 60127 curves).
const FUSE_THETA: f64 = 3.24;
const FUSE_TAU_F: f64 = 0.3;
const FUSE_TAU_T: f64 = 3.0;
const BUCK_ROUT: f64 = 0.02; // LM2596 load regulation order of magnitude
const BUCK_DROP: f64 = 1.5; // LM2596: switch saturation + inductor drop at 100 % duty
const TL_GM: f64 = 10.0; // TL431 transconductance, A/V (0.1 Ω dynamic impedance with REF tied to K)
const TL_W: f64 = 1e-4; // width of its turn-on, A
const TL_IB: f64 = 5e-4; // bias current it draws once V(K−A) is up (the datasheet's I_min, 0.4–1 mA)
const TL_VK: f64 = 0.2; // V(K−A) below which it cannot sink
const LM35_G: f64 = 10.0; // LM35 output: 0.1 Ω
const LM35_GQ: f64 = 56e-6 / 5.0; // quiescent 56 µA at 5 V, as a conductance
const OPTO_TRIAC_IH: f64 = 1e-4; // MOC3021 holding current
const ZENER_IBV: f64 = 1e-3; // breakdown current at a Zener's vz or a diode's bv
const VAR_ALPHA: f64 = 30.0; // varistor nonlinearity: I ∝ V^α around its 1 mA voltage
const DIAC_DV: f64 = 5.0; // diac breakback: conducts at vbo − 5 V (DB3: ΔV ≥ 5 V)
const DIAC_ION: f64 = 1e-2; // diac on-state current at vbo − DIAC_DV, ×e per VT above
const DIAC_IH: f64 = 1e-3; // diac turns off below this current
const REFINE_H: f64 = 1e-5; // step that resolves a diac's pulse (see `attempt`)
/// Truncation error control: absolute tolerances of the volt, ampere and rad/s states.
const ATOL: [f64; 3] = [1e-6, 1e-9, 1e-6];
/// Tolerances allowed to the first-order error estimate h/2·|Δx'| that stands in for the
/// trapezoidal one on the first step after a jump. It overestimates that step's error on smooth
/// signals, but under a PWM every half-period is such a step, so it must not exceed one: at 50
/// (before), a 50 kHz converter stepped in calls of 5 periods took each half-period in one
/// unchecked step and its output drifted 0.15 %.
const K1: f64 = 1.0;
/// Decay time of the signal amplitudes the tolerances are relative to (see `Simulator::scale`).
const SCALE_HOLD: f64 = 0.1;
/// A located event lands within this fraction of the step that first saw it.
const EV_FRAC: f64 = 0.01;
/// Backward-Euler micro-steps after a discrete change: this fraction of the step (see `discontinuity`).
const BE_FRAC: f64 = 1e-4;
/// At most this many extra micro-steps (each twice as long) while the derivatives still move.
const BE_EXTRA: u8 = 8;

struct Comp {
    kind: Kind,
    nd: Vec<usize>,
    br: usize,
    /// Reactive state: voltage across and current through (C, L, transformer magnetizing).
    v: f64,
    i: f64,
    /// Companion model: i = g*v + ih.
    g: f64,
    ih: f64,
    /// Limited junction voltages for Newton; contact arcs use two per contact (4 contacts at most).
    vl: [f64; 8],
    /// Latched/logic state: flip-flop Q, fuse blown, relay energized, thyristor/triac on, 555 and comparator output.
    q: bool,
    clk: bool,
    /// The last trapezoidal step flipped the derivative (coil voltage, capacitor current) without
    /// moving the state (see `unring`).
    ring: bool,
    /// Target output voltages of logic outputs.
    out: [f64; 2],
    /// Kind-specific state: fuse overload time, motor speed (0), crystal BVD state.
    s: [f64; 10],
    /// Truncation error history of each `states` entry at the last accepted step: value,
    /// derivative, and the derivative's divided difference over that step.
    lte: [[f64; 3]; 2],
}

/// The states whose truncation error steers the step: (value, time derivative, scale class:
/// 0 volt, 1 ampere, 2 rad/s). Read after `commit`, so they are the end-of-step values.
/// shortcut: the crystal (MHz) and the universal motor's speed (explicit back-EMF) are left out;
/// the source-period cap of `step` bounds them. Add them if they are ever driven off-resonance.
fn states(c: &Comp) -> [Option<(f64, f64, usize)>; 2] {
    match c.kind {
        Kind::Capacitor { farads } | Kind::Electrolytic { farads, .. } if farads > 0.0 => [Some((c.v, c.i / farads, 0)), None],
        Kind::Inductor { henries: l } | Kind::Transformer { lp: l, .. } | Kind::CenterTapTransformer { lp: l, .. } if l > 0.0 => [Some((c.i, c.v / l, 1)), None],
        Kind::Relay { coil_ohms, .. } | Kind::RelaySpdt { coil_ohms, .. } | Kind::RelayDpdt { coil_ohms, .. } if coil_ohms > 0.0 => [Some((c.i, c.v / (coil_ohms * 1e-4), 1)), None],
        Kind::UniversalMotor { henries, .. } if henries > 0.0 => [Some((c.i, c.v / henries, 1)), None],
        Kind::DcMotor { henries, k, inertia, load, .. } if henries > 0.0 && inertia > 0.0 => {
            let (w, t) = (c.s[0], k * c.i);
            // Stuck by Coulomb friction: no acceleration until the torque beats the load.
            let net = if w != 0.0 { t - load * sgn(w) } else if t.abs() <= load { 0.0 } else { t - load * sgn(t) };
            [Some((c.i, c.v / henries, 1)), Some((w, (net - MOTOR_B * w) / inertia, 2))]
        }
        _ => [None, None],
    }
}

/// True if the source steps (square edge, sawtooth reset, new noise sample, clock edge) in (t0, t1].
fn jumps(kind: &Kind, t0: f64, t1: f64) -> bool {
    let seg = |t: f64| match *kind {
        Kind::VoltageSource { wave, freq, duty, phase_deg, .. } | Kind::Rail { wave, freq, duty, phase_deg, .. } => {
            let ph = freq * t + phase_deg / 360.0;
            match wave {
                Waveform::Square => 2.0 * ph.floor() + if ph - ph.floor() >= duty { 1.0 } else { 0.0 },
                Waveform::Sawtooth | Waveform::Noise => ph.floor(),
                _ => 0.0,
            }
        }
        Kind::Clock { freq, .. } => (2.0 * freq * t).floor(),
        _ => 0.0,
    };
    seg(t0) != seg(t1)
}

/// Next edge of a source's `jumps` after `t0`, and the margin ε each side of it at which the old
/// and the new value are told apart (far above rounding in the phase, far below any step). ∞
/// without edges.
fn next_edge(kind: &Kind, t0: f64) -> (f64, f64) {
    // Edges at phase fl + duty and fl + 1 (duty 1: integers only), the phase counted at f.
    let (f, ph, duty) = match *kind {
        Kind::VoltageSource { wave, freq, duty, phase_deg, .. } | Kind::Rail { wave, freq, duty, phase_deg, .. } if freq > 0.0 => match wave {
            Waveform::Square if duty > 0.0 && duty < 1.0 => (freq, freq * t0 + phase_deg / 360.0, duty),
            Waveform::Sawtooth | Waveform::Noise => (freq, freq * t0 + phase_deg / 360.0, 1.0),
            _ => return (f64::INFINITY, 0.0),
        },
        Kind::Clock { freq, .. } if freq > 0.0 => (2.0 * freq, 2.0 * freq * t0, 1.0),
        _ => return (f64::INFINITY, 0.0),
    };
    let fl = ph.floor();
    let t = t0 + (if ph - fl < duty { fl + duty } else { fl + 1.0 } - ph) / f;
    (t, (1e-13 * t.abs()).max(1e-12 / f))
}

/// Outcome of one internal step attempt.
enum Try {
    Done,
    /// Rejected (truncation error, event to locate, step cap changed): try again, with this
    /// length if given, else with the step `h_lte` now allows.
    Again(Option<f64>),
}

struct Mna {
    n: usize,
    a: Vec<f64>,
    b: Vec<f64>,
    /// Linear circuits: the last factored matrix (before factoring), its LU factors and pivots.
    /// When the new matrix equals `key`, the factors are reused: one O(n²) solve instead of O(n³).
    key: Vec<f64>,
    lu: Vec<f64>,
    piv: Vec<usize>,
    /// Scratch: column indices of the pivot row's nonzeros.
    nz: Vec<usize>,
}

impl Mna {
    fn add(&mut self, r: Option<usize>, c: Option<usize>, v: f64) {
        if let (Some(r), Some(c)) = (r, c) {
            self.a[r * self.n + c] += v;
        }
    }
    fn rhs(&mut self, r: Option<usize>, v: f64) {
        if let Some(r) = r {
            self.b[r] += v;
        }
    }
    fn g(&mut self, p: Option<usize>, q: Option<usize>, g: f64) {
        self.add(p, p, g);
        self.add(q, q, g);
        self.add(p, q, -g);
        self.add(q, p, -g);
    }
    /// Constant current `i` leaving node p through the element into node q.
    fn src(&mut self, p: Option<usize>, q: Option<usize>, i: f64) {
        self.rhs(p, -i);
        self.rhs(q, i);
    }
}

/// Most pins of any kind (12-way connector).
const MAX_PINS: usize = 12;

fn ix(node: usize) -> Option<usize> {
    node.checked_sub(1)
}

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
    /// Contacts arc when forced open (see `arc`).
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
    stats: [u64; 3],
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

fn wave(kind: &Kind, t: f64, seed: usize) -> f64 {
    let (Kind::VoltageSource { wave, vpp, offset, freq, duty, phase_deg } | Kind::Rail { wave, vpp, offset, freq, duty, phase_deg }) = kind else { return 0.0 };
    let ph = freq * t + phase_deg / 360.0;
    let f = ph - ph.floor();
    let w = match wave {
        Waveform::Dc => return *offset,
        Waveform::Sine => (std::f64::consts::TAU * ph).sin(),
        // Stateless PRNG: one uniform value per 1/freq interval, hashed from (component, interval),
        // so it is reproducible and unaffected by step cutting.
        Waveform::Noise => {
            let mut z = (seed as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (ph.floor() as i64 as u64).wrapping_mul(0xD6E8_FEB8_6659_FD93);
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            (z >> 11) as f64 / (1u64 << 52) as f64 - 1.0
        }
        Waveform::Square => {
            if f < *duty { 1.0 } else { -1.0 }
        }
        Waveform::Triangle => {
            if f < 0.5 { -1.0 + 4.0 * f } else { 3.0 - 4.0 * f }
        }
        Waveform::Sawtooth => -1.0 + 2.0 * f,
    };
    offset + vpp / 2.0 * w
}

/// True for the kinds whose pin currents do not sum to 0: the missing current flows to/from
/// ground (node 0) through an implicit supply.
pub fn implicit_ground(k: &Kind) -> bool {
    matches!(k, Kind::OpAmp { .. } | Kind::Logic { .. } | Kind::DFlipFlop { .. } | Kind::Comparator { .. } | Kind::LogicInput { .. } | Kind::Clock { .. } | Kind::Rail { .. })
}

fn gate_out(g: Gate, a: bool, b: bool) -> bool {
    match g {
        Gate::And => a && b,
        Gate::Or => a || b,
        Gate::Not => !a,
        Gate::Nand => !(a && b),
        Gate::Nor => !(a || b),
        Gate::Xor => a ^ b,
        Gate::Xnor => !(a ^ b),
        Gate::Buffer => a,
    }
}

/// Resistance of the purely resistive two-pin kinds.
fn resistance(k: &Kind, blown: bool) -> Option<f64> {
    Some(match k {
        Kind::Resistor { ohms } | Kind::Lamp { ohms, .. } | Kind::Buzzer { ohms } | Kind::Speaker { ohms } => ohms.max(1e-6),
        Kind::Fuse { .. } => if blown { 1e9 } else { 1e-2 },
        Kind::Ldr { r_dark, r_light, light } => {
            let l = light.clamp(0.0, 1.0);
            ((1.0 - l) * r_dark.ln() + l * r_light.ln()).exp()
        }
        Kind::Thermistor { r25, beta, temp_c } => r25 * (beta * (1.0 / (temp_c + 273.15) - 1.0 / 298.15)).exp(),
        Kind::Switch { closed: c } | Kind::PushButton { pressed: c } => {
            if *c { 1e-3 } else { 1e9 }
        }
        _ => return None,
    })
}

/// Series resistance of a capacitor (the electrolytic's ESR), 0 for any other kind.
fn esr(k: &Kind) -> f64 {
    if let Kind::Electrolytic { esr, .. } = k { esr.max(0.0) } else { 0.0 }
}

/// Output of a series regulator for `vd` = IN − GND: `vout` (either sign) once |vd| exceeds
/// |vout| + dropout, else |vd| − dropout with the sign of vout (0 below the dropout); and its slope.
fn reg_out(vd: f64, vout: f64, dropout: f64) -> (f64, f64) {
    let s = if vout < 0.0 { -1.0 } else { 1.0 };
    let u = s * vd - dropout;
    if u <= 0.0 { (0.0, 0.0) } else if u >= vout.abs() { (vout, 0.0) } else { (s * u, 1.0) }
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

fn sgn(x: f64) -> f64 {
    if x > 0.0 { 1.0 } else if x < 0.0 { -1.0 } else { 0.0 }
}

/// Conductance of a closed (1 mΩ) or open (1 GΩ) contact.
fn contact(on: bool) -> f64 {
    if on { 1e3 } else { 1e-9 }
}

const OPTO_VF: f64 = 1.2;
const OPTO_VSAT: f64 = 0.1; // tanh scale of the phototransistor: ~0.2 V reaches 96 % of ctr·I_LED
const IGBT_KNEE: f64 = 0.7;

/// Optocoupler LED: (is, vt) of the same exponential as `Kind::Led`.
fn opto_led() -> (f64, f64) {
    let vt = 2.0 * VT;
    (1e-2 * (-OPTO_VF / vt).exp(), vt)
}

/// SPICE3 `DEVfetlim`: limits a Newton step of a FET's gate voltage `vnew` (from `vold`, threshold
/// `vto`), so an iterate cannot jump from "off" to "far on" and back: a square law evaluated there
/// (k·Vov², hundreds of amperes for a power MOSFET) sends the next iterate further still.
fn fetlim(vnew: f64, vold: f64, vto: f64) -> f64 {
    let vtsthi = (2.0 * (vold - vto)).abs() + 2.0;
    let vtstlo = vtsthi / 2.0 + 2.0;
    let vtox = vto + 3.5;
    let delv = vnew - vold;
    if vold >= vto {
        if vold >= vtox {
            if delv <= 0.0 {
                // Going off.
                if vnew >= vtox { if -delv > vtstlo { vold - vtstlo } else { vnew } } else { vnew.max(vto + 2.0) }
            } else if delv >= vtsthi {
                vold + vtsthi
            } else {
                vnew
            }
        } else if delv <= 0.0 {
            vnew.max(vto - 0.5)
        } else {
            vnew.min(vto + 4.0)
        }
    } else if delv <= 0.0 {
        if -delv > vtsthi { vold - vtsthi } else { vnew }
    } else if vnew <= vto + 0.5 {
        if delv > vtstlo { vold + vtstlo } else { vnew }
    } else {
        vto + 0.5
    }
}

/// SPICE3 `DEVlimvds`: limits a Newton step of a FET's drain-source voltage.
fn limvds(vnew: f64, vold: f64) -> f64 {
    if vold >= 3.5 {
        if vnew > vold { vnew.min(3.0 * vold + 2.0) } else if vnew < 3.5 { vnew.max(2.0) } else { vnew }
    } else if vnew > vold {
        vnew.min(4.0)
    } else {
        vnew.max(-0.5)
    }
}

fn pnjlim(vnew: f64, vold: f64, vt: f64, vcrit: f64) -> f64 {
    if vnew > vcrit && (vnew - vold).abs() > 2.0 * vt {
        if vold > 0.0 {
            let arg = 1.0 + (vnew - vold) / vt;
            if arg > 0.0 { vold + vt * arg.ln() } else { vcrit }
        } else {
            vt * (vnew / vt).ln()
        }
    } else {
        vnew
    }
}

/// Exponential junction: current and conductance. `e0` makes the current 0 at the rest point.
fn junc(w: f64, is: f64, vt: f64, e0: f64) -> (f64, f64) {
    junc_x(w, is, vt, e0, 40.0)
}

/// `junc`, continued linearly past x = w/vt = `xmax` (SPICE-style), so current and slope stay
/// consistent and a source shorted through diodes gives a huge but finite current.
fn junc_x(w: f64, is: f64, vt: f64, e0: f64, xmax: f64) -> (f64, f64) {
    let x = w / vt;
    let (e, de) = if x > xmax { let em = xmax.exp(); (em * (1.0 + x - xmax), em) } else { (x.exp(), x.exp()) };
    (is * (e - e0), is * de / vt)
}

/// Where a SPICE junction of saturation current `is` goes linear: x = 40 for the default 1e-14 A
/// (2.4 kA), later for smaller `is` so a tiny-IS model (Darlington, power part) keeps its exponential.
fn xmax(is: f64) -> f64 {
    40f64.max((1e-14 * 40f64.exp() / is).ln())
}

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

/// Varistor as two antiparallel junctions: (is, vt) with 1 mA at `volts`, ×e every volts/α.
fn varistor(volts: f64) -> (f64, f64) {
    (1e-3 * (-VAR_ALPHA).exp(), volts.abs().max(1.0) / VAR_ALPHA)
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

struct Nl {
    /// Currents into each terminal at the (limited) operating point.
    i: [f64; 3],
    j: [[f64; 3]; 3],
    ieq: [f64; 3],
    limited: bool,
}

fn lim(w: f64, old: &mut f64, vt: f64, is: f64, limit: bool) -> (f64, bool) {
    if !limit {
        return (w, false);
    }
    let vcrit = vt * (vt / (std::f64::consts::SQRT_2 * is)).ln();
    let l = pnjlim(w, *old, vt, vcrit);
    *old = l;
    (l, (l - w).abs() > 1e-12)
}

/// Linearized model of a nonlinear device at terminal voltages `v`.
/// With `limit` false the exact operating point is used and `vl` is left alone.
fn nl3(kind: &Kind, v: [f64; 3], vl: &mut [f64], limit: bool, gcap: f64) -> Option<Nl> {
    let mut r = Nl { i: [0.0; 3], j: [[0.0; 3]; 3], ieq: [0.0; 3], limited: false };
    match kind {
        Kind::Diode { .. } | Kind::Led { .. } | Kind::Zener { .. } | Kind::Schottky { .. } => {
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
        }
        Kind::Npn { beta, is, br, vaf } | Kind::Pnp { beta, is, br, vaf } => {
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
        }
        Kind::NMos { .. } | Kind::PMos { .. } | Kind::NJfet { .. } | Kind::PJfet { .. } | Kind::Igbt { .. } => {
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
                _ => return Some(r),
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
        }
        Kind::ShuntRef { vref } => {
            // Pins K, A, REF: sinks K→A what holds REF − A at vref, once V(K−A) is up.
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
        }
        Kind::OpAmp { gain, vpos, vneg } => {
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
        }
        _ => return None,
    }
    Some(r)
}

/// Junction from node `a` to node `k` (exponential, with Newton limiting), stamped at iterate `x`.
/// Returns true if the voltage was limited.
fn jn(m: &mut Mna, a: usize, k: usize, x: &[f64], old: &mut f64, is: f64, vt: f64) -> bool {
    jn_off(m, a, k, x, old, is, vt, 0.0)
}

/// `jn` shifted by `off` volts: is·(e^((v − off)/vt) − e^(−off/vt)), `is` flowing at v = off.
#[allow(clippy::too_many_arguments)]
fn jn_off(m: &mut Mna, a: usize, k: usize, x: &[f64], old: &mut f64, is: f64, vt: f64, off: f64) -> bool {
    let (w, l) = lim(volt(x, a) - volt(x, k) - off, old, vt, is, true);
    let (f, g) = junc(w, is, vt, (-off / vt).exp());
    m.g(ix(a), ix(k), g);
    m.src(ix(a), ix(k), f - g * (w + off));
    l
}

/// Event logic of a part at solution `x`: its next (q, clk, out), and whether a diac just fired.
/// None for parts without discrete state. Pure, so `pending` can probe interpolated solutions.
fn discrete(c: &Comp, x: &[f64], init: bool) -> Option<(bool, bool, [f64; 2], bool)> {
    let (mut q, mut clk, mut out, mut fired) = (c.q, c.clk, c.out, false);
    let v = |k: usize| volt(x, c.nd[k]);
    match c.kind {
        Kind::RelayDpdt { pull_in, latching: true, .. } => {
            let vc = v(0) - v(1);
            if vc >= pull_in {
                q = true;
            } else if vc <= -pull_in {
                q = false;
            }
        }
        Kind::Diac { vbo } => {
            let u = v(0) - v(1);
            if q {
                q = diac_i(u, vbo).abs() >= DIAC_IH;
            } else if u.abs() >= vbo {
                (q, fired) = (true, true);
            }
        }
        Kind::Relay { pull_in, .. } | Kind::RelaySpdt { pull_in, .. } | Kind::RelayDpdt { pull_in, .. } => {
            let vc = (v(0) - v(1)).abs();
            q = vc >= if q { 0.5 * pull_in } else { pull_in };
        }
        Kind::Thyristor { igt, ih } | Kind::Triac { igt, ih } => {
            let tri = matches!(c.kind, Kind::Triac { .. });
            let (a, k, g) = (c.nd[0], c.nd[1], c.nd[2]);
            let (ig, iak) = if tri { (jn_i(x, g, k) - jn_i(x, k, g), jn_i(x, a, k) - jn_i(x, k, a)) } else { (jn_i(x, g, k), jn_i(x, a, k)) };
            if q {
                // Holding current; the on-state solution of the last step gave iak.
                q = if tri { iak.abs() >= ih } else { iak >= ih };
            } else if ig.abs() > igt && (tri || v(0) > v(1)) {
                q = true;
            }
        }
        Kind::OptoTriac { ift } => {
            let (is, vt) = opto_led();
            let led = junc(v(0) - v(1), is, vt, 1.0).0;
            // On-state current from the last solution; re-fires every half-wave while the LED is lit.
            q = led >= ift || q && (jn_i(x, c.nd[3], c.nd[2]) - jn_i(x, c.nd[2], c.nd[3])).abs() >= OPTO_TRIAC_IH;
        }
        Kind::Timer555 => {
            let w = |k: usize| v(k) - v(0);
            let up = w(4);
            if w(7) < 1.0 || w(3) < 0.7 || w(5) > up {
                q = false;
            } else if w(1) < up / 2.0 {
                q = true;
            }
        }
        Kind::Comparator { vhigh, vlow } => {
            let vd = v(0) - v(1);
            q = vd > if q { -1e-3 } else { 1e-3 };
            out[0] = if q { vhigh } else { vlow };
        }
        Kind::Logic { gate, vhigh } => {
            let hi = |k: usize| v(k) > vhigh / 2.0;
            let b = c.nd.len() > 2 && hi(1);
            out[0] = if gate_out(gate, hi(0), b) { vhigh } else { 0.0 };
        }
        Kind::DFlipFlop { vhigh } => {
            let now = v(1) > vhigh / 2.0;
            if !init && now && !clk {
                q = v(0) > vhigh / 2.0;
            }
            clk = now;
            out = if q { [vhigh, 0.0] } else { [0.0, vhigh] };
        }
        _ => return None,
    }
    Some((q, clk, out, fired))
}

/// Contacts of a part, as pin pairs.
fn contacts(k: &Kind) -> &'static [(usize, usize)] {
    match k {
        Kind::Switch { .. } | Kind::PushButton { .. } => &[(0, 1)],
        Kind::Relay { .. } => &[(2, 3)],
        Kind::RelaySpdt { .. } => &[(2, 3), (2, 4)],
        Kind::RelayDpdt { .. } => &[(2, 3), (2, 4), (5, 6), (5, 7)],
        Kind::SwitchSpdt { .. } => &[(0, 1), (0, 2)],
        _ => &[],
    }
}

/// Contact arc: an opening contact breaks down instead of acting as a 1 GΩ gap, so a coil or motor
/// cut without a flyback diode spikes to a few hundred volts (1 mA at 500 V, ×e every 20 V, ~20 A
/// at 700 V), not to the L·i/h of a step (60 kV for 1 H, 0.6 A, 10 µs). Two antiparallel junctions.
/// shortcut: the gap never widens, so a contact left open also holds only ~500 V (in circuits with a
/// coil or motor); model the gap's recovery over time if kilovolt circuits are ever needed.
const ARC_VT: f64 = 20.0;
const ARC_IS: f64 = 1.388_794_386_496_402e-14; // 1e-3·e^(-500/20)

fn arc(m: &mut Mna, a: usize, b: usize, x: &[f64], vl: &mut [f64]) -> bool {
    let l = jn(m, a, b, x, &mut vl[0], ARC_IS, ARC_VT);
    jn(m, b, a, x, &mut vl[1], ARC_IS, ARC_VT) | l
}

fn arc_i(x: &[f64], a: usize, b: usize) -> f64 {
    let u = volt(x, a) - volt(x, b);
    junc(u, ARC_IS, ARC_VT, 1.0).0 - junc(-u, ARC_IS, ARC_VT, 1.0).0
}

/// Exact current of a silicon junction from node `a` to node `k`.
fn jn_i(x: &[f64], a: usize, k: usize) -> f64 {
    junc(volt(x, a) - volt(x, k), BJT_IS, VT, 1.0).0
}

/// Branch-current column and row of an ideal voltage constraint v(p) - v(q) = rhs.
fn vsrc(m: &mut Mna, p: Option<usize>, q: Option<usize>, br: usize) {
    let k = Some(br);
    m.add(p, k, 1.0);
    m.add(q, k, -1.0);
    m.add(k, p, 1.0);
    m.add(k, q, -1.0);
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

/// Companion of R + L (+ emf `e`) in series, as i = c.g * v + c.ih (v across the whole branch).
fn series_rl(c: &mut Comp, r: f64, l: f64, e: f64, h: f64, be: bool) {
    let gl = if be { h / l } else { h / (2.0 * l) };
    let ihl = if be { c.i } else { c.i + gl * c.v };
    c.g = gl / (1.0 + gl * r);
    c.ih = (ihl - gl * e) / (1.0 + gl * r);
    c.s[1] = r;
    c.s[2] = e;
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

/// In-place LU with partial pivoting: U on and above the diagonal, the multipliers below it (at the
/// position their row had at that step), row swaps in `piv`. Only the nonzeros of the pivot row are
/// eliminated: MNA matrices are sparse, so this is far below n³ for big circuits.
fn lu_factor(a: &mut [f64], piv: &mut [usize], nz: &mut Vec<usize>, n: usize) -> bool {
    for k in 0..n {
        let (mut p, mut mx) = (k, a[k * n + k].abs());
        for r in k + 1..n {
            let v = a[r * n + k].abs();
            if v > mx {
                (mx, p) = (v, r);
            }
        }
        if !mx.is_finite() {
            return false;
        }
        if mx < 1e-15 {
            // Floating node/sub-circuit (e.g. bridge output with all diodes off): tie it to the
            // reference through gmin instead of failing, as SPICE does.
            a[k * n + k] = GMIN;
            p = k;
        }
        piv[k] = p;
        if p != k {
            for c in k..n {
                a.swap(k * n + c, p * n + c);
            }
        }
        nz.clear();
        nz.extend((k + 1..n).filter(|&c| a[k * n + c] != 0.0));
        let d = a[k * n + k];
        for r in k + 1..n {
            let f = a[r * n + k] / d;
            a[r * n + k] = f;
            if f != 0.0 {
                for &c in nz.iter() {
                    a[r * n + c] -= f * a[k * n + c];
                }
            }
        }
    }
    true
}

/// Solve with the factors of `lu_factor`; `b` becomes the solution.
fn lu_solve(a: &[f64], piv: &[usize], b: &mut [f64], n: usize) {
    for k in 0..n {
        b.swap(k, piv[k]);
        for r in k + 1..n {
            let f = a[r * n + k];
            if f != 0.0 {
                b[r] -= f * b[k];
            }
        }
    }
    for k in (0..n).rev() {
        let row = &a[k * n..(k + 1) * n];
        let mut s = -0.0; // what `Iterator::sum` starts from
        for c in k + 1..n {
            if row[c] != 0.0 {
                s += row[c] * b[c];
            }
        }
        b[k] = (b[k] - s) / row[k];
    }
}

fn volt(x: &[f64], n: usize) -> f64 {
    if n == 0 { 0.0 } else { x[n - 1] }
}

/// Stamp the whole circuit at iterate `x`, with contact arcs if `arcs`. Returns true if a junction
/// voltage was limited.
fn build(m: &mut Mna, comps: &mut [Comp], x: &[f64], t: f64, gcap: f64, arcs: bool) -> bool {
    m.a.fill(0.0);
    m.b.fill(0.0);
    let mut limited = false;
    for (idx, c) in comps.iter_mut().enumerate() {
        let mut n = [None; MAX_PINS];
        for (o, &k) in n.iter_mut().zip(&c.nd) {
            *o = ix(k);
        }
        if arcs {
            for (j, &(a, b)) in contacts(&c.kind).iter().enumerate() {
                limited |= arc(m, c.nd[a], c.nd[b], x, &mut c.vl[2 * j..]);
            }
        }
        if let Some(r) = resistance(&c.kind, c.q) {
            m.g(n[0], n[1], 1.0 / r);
            continue;
        }
        match &c.kind {
            Kind::Potentiometer { ohms, pos } => {
                m.g(n[0], n[2], 1.0 / (ohms * pos).max(1e-3));
                m.g(n[1], n[2], 1.0 / (ohms * (1.0 - pos)).max(1e-3));
            }
            Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } | Kind::DcMotor { .. } | Kind::UniversalMotor { .. } => {
                m.g(n[0], n[1], c.g);
                m.src(n[0], n[1], c.ih);
            }
            Kind::Crystal { .. } => {
                m.g(n[0], n[1], c.g + c.s[3]);
                m.src(n[0], n[1], c.ih + c.s[4]);
            }
            Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } => {
                m.g(n[0], n[1], c.g);
                m.src(n[0], n[1], c.ih);
                // Even contacts are NO (closed when energized), odd ones NC.
                for (j, &(a, b)) in contacts(&c.kind).iter().enumerate() {
                    m.g(n[a], n[b], contact(c.q == (j % 2 == 0)));
                }
            }
            Kind::Varistor { volts } => {
                let (is, vt) = varistor(*volts);
                limited |= jn(m, c.nd[0], c.nd[1], x, &mut c.vl[0], is, vt);
                limited |= jn(m, c.nd[1], c.nd[0], x, &mut c.vl[1], is, vt);
            }
            Kind::Diac { vbo } => {
                if c.q {
                    let von = diac_von(*vbo);
                    limited |= jn_off(m, c.nd[0], c.nd[1], x, &mut c.vl[0], DIAC_ION, VT, von);
                    limited |= jn_off(m, c.nd[1], c.nd[0], x, &mut c.vl[1], DIAC_ION, VT, von);
                } else {
                    m.g(n[0], n[1], 1e-9);
                }
            }
            Kind::SwitchSpdt { to_b } => {
                m.g(n[0], n[1], contact(!*to_b));
                m.g(n[0], n[2], contact(*to_b));
            }
            Kind::LogicInput { high, vhigh } => {
                c.out[0] = if *high { *vhigh } else { 0.0 };
                m.add(n[0], n[0], GOUT);
                m.rhs(n[0], GOUT * c.out[0]);
            }
            Kind::Clock { freq, vhigh } => {
                c.out[0] = if (freq * t).fract() < 0.5 { *vhigh } else { 0.0 };
                m.add(n[0], n[0], GOUT);
                m.rhs(n[0], GOUT * c.out[0]);
            }
            Kind::Optocoupler { ctr } => {
                let (is, vt) = opto_led();
                let (w, l) = lim(volt(x, c.nd[0]) - volt(x, c.nd[1]), &mut c.vl[0], vt, is, true);
                limited |= l;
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
            }
            Kind::Battery { volts, r_int } => {
                vsrc(m, n[0], n[1], c.br);
                m.add(Some(c.br), Some(c.br), -*r_int);
                m.rhs(Some(c.br), *volts);
            }
            Kind::SymSupply { volts } => {
                vsrc(m, n[0], n[1], c.br);
                m.rhs(Some(c.br), *volts);
                vsrc(m, n[2], n[1], c.br + 1);
                m.rhs(Some(c.br + 1), -*volts);
            }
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
                m.src(n[0], n[1], if *vout < 0.0 { -iq } else { *iq });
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
            Kind::OptoTriac { .. } => {
                let (is, vt) = opto_led();
                limited |= jn(m, c.nd[0], c.nd[1], x, &mut c.vl[0], is, vt);
                if c.q {
                    limited |= jn(m, c.nd[3], c.nd[2], x, &mut c.vl[1], BJT_IS, VT);
                    limited |= jn(m, c.nd[2], c.nd[3], x, &mut c.vl[2], BJT_IS, VT);
                } else {
                    m.g(n[2], n[3], 1e-9);
                }
            }
            Kind::Bridge => {
                for (j, (a, k)) in [(0, 2), (1, 2), (3, 0), (3, 1)].into_iter().enumerate() {
                    limited |= jn(m, c.nd[a], c.nd[k], x, &mut c.vl[j], BJT_IS, VT);
                }
            }
            Kind::Thyristor { .. } => {
                let (a, k, g) = (c.nd[0], c.nd[1], c.nd[2]);
                if c.q {
                    limited |= jn(m, a, k, x, &mut c.vl[0], BJT_IS, VT);
                } else {
                    m.g(n[0], n[1], 1e-9);
                }
                limited |= jn(m, g, k, x, &mut c.vl[1], BJT_IS, VT);
            }
            Kind::Triac { .. } => {
                let (a, k, g) = (c.nd[0], c.nd[1], c.nd[2]);
                if c.q {
                    limited |= jn(m, a, k, x, &mut c.vl[0], BJT_IS, VT);
                    limited |= jn(m, k, a, x, &mut c.vl[1], BJT_IS, VT);
                } else {
                    m.g(n[0], n[1], 1e-9);
                }
                limited |= jn(m, g, k, x, &mut c.vl[2], BJT_IS, VT);
                limited |= jn(m, k, g, x, &mut c.vl[3], BJT_IS, VT);
            }
            Kind::Timer555 => {
                m.g(n[7], n[4], 1.0 / 5e3); // internal 5k/5k/5k divider: VCC-CTRL 5k, CTRL-GND 10k
                m.g(n[4], n[0], 1.0 / 1e4);
                m.g(n[3], n[7], 1e-5); // RESET pulled up
                if c.q {
                    m.g(n[2], n[7], GOUT);
                    m.src(n[2], n[7], 1.5 * GOUT);
                } else {
                    m.g(n[2], n[0], GOUT);
                    m.src(n[2], n[0], -0.1 * GOUT);
                    m.g(n[6], n[0], 0.1); // discharge transistor
                }
            }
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
            Kind::Transformer { ratio, .. } | Kind::CenterTapTransformer { ratio, .. } => {
                let nr = *ratio;
                m.g(n[0], n[1], c.g);
                m.src(n[0], n[1], c.ih);
                // One ideal winding per secondary (S1-CT and CT-S2 for a centre tap): v = nr·v(P1−P2),
                // its branch current enters the first pin and is reflected ×nr into the primary.
                let windings: &[(usize, usize)] = if matches!(c.kind, Kind::Transformer { .. }) { &[(2, 3)] } else { &[(2, 3), (3, 4)] };
                for (j, &(p, q)) in windings.iter().enumerate() {
                    let k = Some(c.br + j);
                    m.add(n[0], k, -nr);
                    m.add(n[1], k, nr);
                    m.add(n[p], k, 1.0);
                    m.add(n[q], k, -1.0);
                    m.add(k, n[p], 1.0);
                    m.add(k, n[q], -1.0);
                    m.add(k, n[0], -nr);
                    m.add(k, n[1], nr);
                }
            }
            Kind::VoltageSource { .. } | Kind::Ammeter => {
                let k = Some(c.br);
                m.add(n[0], k, 1.0);
                m.add(n[1], k, -1.0);
                m.add(k, n[0], 1.0);
                m.add(k, n[1], -1.0);
                m.rhs(k, wave(&c.kind, t, idx));
            }
            Kind::Rail { .. } => {
                let k = Some(c.br);
                if n[0].is_some() {
                    m.add(n[0], k, 1.0);
                    m.add(k, n[0], 1.0);
                    m.rhs(k, wave(&c.kind, t, idx));
                } else {
                    // shortcut: rail pin picked as the implicit reference (circuit without ground, see
                    // `Circuit::netlist`): no constraint, no current; upgrade by making a Rail imply ground in core.
                    m.add(k, k, 1.0);
                }
            }
            Kind::CurrentSource { amps } => m.src(n[0], n[1], -amps),
            Kind::Logic { .. } => {
                let o = n[c.nd.len() - 1];
                m.add(o, o, GOUT);
                m.rhs(o, GOUT * c.out[0]);
            }
            Kind::DFlipFlop { .. } => {
                for (o, tg) in [(n[2], c.out[0]), (n[3], c.out[1])] {
                    m.add(o, o, GOUT);
                    m.rhs(o, GOUT * tg);
                }
            }
            kind => {
                let nodes = [c.nd[0], c.nd.get(1).copied().unwrap_or(0), c.nd.get(2).copied().unwrap_or(0)];
                let v = nodes.map(|k| volt(x, k));
                if let Some(d) = nl3(kind, v, &mut c.vl, true, gcap) {
                    limited |= d.limited;
                    for t in 0..3 {
                        for j in 0..3 {
                            m.add(ix(nodes[t]), ix(nodes[j]), d.j[t][j]);
                        }
                        m.rhs(ix(nodes[t]), -d.ieq[t]);
                    }
                }
            }
        }
    }
    limited
}

impl Simulator {
    /// Build from a circuit (uses `circuit.netlist()`); component indices match `circuit.components`.
    pub fn new(circuit: &Circuit) -> Result<Self, SimError> {
        let net = circuit.netlist();
        let nn = net.node_count.saturating_sub(1);
        let mut nb = 0;
        let comps: Vec<Comp> = circuit
            .components
            .iter()
            .zip(&net.pin_nodes)
            .map(|(c, nd)| {
                let branches = match c.kind {
                    Kind::VoltageSource { .. } | Kind::Ammeter | Kind::Transformer { .. } | Kind::Battery { .. } | Kind::Regulator { .. } | Kind::BuckRegulator { .. } | Kind::Rail { .. } => 1,
                    Kind::SymSupply { .. } | Kind::CenterTapTransformer { .. } => 2,
                    _ => 0,
                };
                assert!(nd.len() <= MAX_PINS, "{:?}: more than {MAX_PINS} pins", c.kind);
                let br = if branches > 0 { nn + nb } else { usize::MAX };
                nb += branches;
                Comp { kind: c.kind.clone(), nd: nd.clone(), br, v: 0.0, i: 0.0, g: 0.0, ih: 0.0, vl: [0.0; 8], q: false, clk: false, ring: false, out: [0.0; 2], s: [0.0; 10], lte: [[0.0; 3]; 2] }
            })
            .collect();
        let n = nn + nb;
        let is_nl = |k: &Kind| {
            matches!(
                k,
                Kind::Diode { .. } | Kind::Led { .. } | Kind::Zener { .. } | Kind::Npn { .. } | Kind::Pnp { .. } | Kind::NMos { .. } | Kind::PMos { .. } | Kind::OpAmp { .. }
                    | Kind::Bridge | Kind::Regulator { .. } | Kind::Thyristor { .. } | Kind::Triac { .. } | Kind::Schottky { .. } | Kind::NJfet { .. } | Kind::PJfet { .. } | Kind::OpAmp5 { .. }
                    | Kind::Igbt { .. } | Kind::Optocoupler { .. } | Kind::Varistor { .. } | Kind::Diac { .. }
                    | Kind::ShuntRef { .. } | Kind::BuckRegulator { .. } | Kind::TempSensor { .. } | Kind::OptoTriac { .. }
            )
        };
        // Only a coil or a motor can push an open contact past its arc voltage.
        let inductive = comps.iter().any(|c| {
            matches!(
                c.kind,
                Kind::Inductor { .. } | Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } | Kind::DcMotor { .. } | Kind::UniversalMotor { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. }
            )
        });
        let arcs = inductive && comps.iter().any(|c| !contacts(&c.kind).is_empty());
        let mut s = Simulator {
            time: 0.0,
            arcs,
            nonlinear: arcs || comps.iter().any(|c| is_nl(&c.kind)),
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
        // t=0+: capacitors held at 0 V, inductors open. Repeat so gate chains settle.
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

    /// Advance simulated time by `dt` seconds. The internal steps are chosen here: at most 1/50 of
    /// the fastest source period, short enough for the truncation error tolerance, cut to locate
    /// events; equal steps while that allows (a linear circuit then reuses its LU factors).
    pub fn step(&mut self, dt: f64) -> Result<(), SimError> {
        if dt <= 0.0 || self.m.n == 0 && self.comps.is_empty() {
            self.time += dt.max(0.0);
            return Ok(());
        }
        let fmax = self
            .src_idx
            .iter()
            .filter_map(|&i| match self.comps[i].kind {
                // Square, sawtooth, noise and clock are flat or straight between their edges, which
                // the steps land on: only the smooth waves need points along the period.
                Kind::VoltageSource { wave: Waveform::Sine | Waveform::Triangle, freq, .. } | Kind::Rail { wave: Waveform::Sine | Waveform::Triangle, freq, .. } => Some(freq),
                _ => None,
            })
            .fold(0.0, f64::max);
        let hsrc = if fmax > 0.0 { 1.0 / (50.0 * fmax) } else { f64::INFINITY };
        // Real-time guard: a call never takes more than ~1e4 truncation-limited steps.
        let hmin = dt * 1e-4;
        // A run of `k` equal steps `h` covers what is left of dt.
        let (mut left, mut h, mut k) = (dt, 0.0, 0usize);
        let (mut force, mut fails): (Option<f64>, u32) = (None, 0);
        while left > 0.0 {
            let hmax = self.h_lte.max(hmin).min(hsrc);
            if k == 0 || h > hmax * (1.0 + 1e-9) || 2.0 * h <= hmax && k > 1 {
                let n = (left / hmax * (1.0 - 1e-9)).ceil().max(1.0);
                (h, k) = (left / n, n as usize);
            }
            let (mut hs, mut forced) = match force.take() {
                Some(f) if f < left => (f, true),
                _ => (h, false),
            };
            // Source edges (square, sawtooth, noise, clock) are breakpoints: no step crosses one, or
            // the jump would be smeared over it (a relay released half a step early). A step lands
            // at the edge − ε with the old value, and the micro-steps of a discontinuity carry the
            // jump. A call ending on an edge stops at − ε: the jump, and the arcs or impulses it
            // sets off, start the next call instead of being its last sample.
            let (tb, eps) = self.src_idx.iter().map(|&i| next_edge(&self.comps[i].kind, self.time)).fold((f64::INFINITY, 0.0), |a, b| if b.0 < a.0 { b } else { a });
            // Also while the micro-steps of the last jump still run (they restart here): clamped to
            // land at edge − ε where it already is, the step would be 0 (C/h = ∞, "Matrice
            // singulière"). A retry after a failed solve keeps its halved step, still across the edge.
            if tb - self.time <= 2.0 * eps {
                if left <= 4.0 * eps && left < dt {
                    break;
                }
                self.discontinuity();
                self.h_be = if forced { hs } else { (BE_FRAC * h).min(left / 2.0) }.max(2.0 * eps);
                (hs, forced) = (self.h_be, true);
            } else if self.time + hs > tb - eps {
                (hs, forced) = (tb - eps - self.time, true);
            }
            match self.attempt(hs, hmin) {
                Ok(Try::Done) => {
                    fails = 0;
                    if forced {
                        (left, k) = (left - hs, 0);
                    } else {
                        k -= 1;
                        left = if k == 0 { 0.0 } else { left - hs };
                    }
                }
                Ok(Try::Again(f)) => (force, k) = (f, 0),
                // Newton failed: halve the step (SPICE-style step cutting), up to 8 times in a row.
                Err(e) if fails >= 8 => return Err(e),
                Err(_) => {
                    fails += 1;
                    (force, k, self.h_lte) = (Some(hs / 2.0), 0, hs / 2.0);
                }
            }
        }
        self.finish();
        Ok(())
    }

    /// One internal step of length `h`: solve, locate a pending event, check the truncation error,
    /// commit. `hmin`: steps this short are accepted whatever their error.
    fn attempt(&mut self, h: f64, hmin: f64) -> Result<Try, SimError> {
        self.prepare(h, false);
        // A diac just fired: its pulse into a thyristor or triac gate lasts microseconds, far below a
        // mains-frequency step (400 µs), and averaged over the step it would never reach I_GT.
        if std::mem::take(&mut self.refine) {
            self.h_lte = self.h_lte.min(REFINE_H);
        }
        if h > self.h_lte.max(hmin) * (1.0 + 1e-9) {
            return Ok(Try::Again(None));
        }
        // Micro-steps after a discrete change (see `discontinuity`).
        if self.be > 0 {
            // Also when the micro-steps began in a call that had only a sliver left before the edge
            // (2ε, 1e-15 s): steps that short barely move a stiff state, so `settled` could not be met.
            self.h_be = self.h_be.max(BE_FRAC * h).max(1e-13 * self.time.abs());
            if h > self.h_be * (1.0 + 1e-9) {
                return Ok(Try::Again(Some(self.h_be)));
            }
        }
        let t1 = self.time + h;
        let jump = self.src_idx.iter().any(|&i| jumps(&self.comps[i].kind, self.time, t1));
        self.xs.copy_from_slice(&self.x);
        if let Err(e) = self.solve_robust(t1, false) {
            self.x.copy_from_slice(&self.xs);
            return Err(e);
        }
        // Event inside the step (a threshold crossed between its two ends): cut the step there, so
        // the event happens at its time and not at the end of whatever step the caller chose.
        // Not after a source jump (the jump itself is only resolved to the step) nor right after
        // another event (the solution jumped at the start: nothing to interpolate).
        if !jump && self.hist > 0 && !self.ev_idx.is_empty() && self.pending(false) {
            if self.ev_tol == 0.0 {
                self.ev_tol = EV_FRAC * h;
            }
            let th = self.locate();
            if (1.0 - th) * h > self.ev_tol {
                self.x.copy_from_slice(&self.xs);
                self.stats[1] += 1;
                return Ok(Try::Again(Some(th * h + self.ev_tol / 2.0)));
            }
        }
        let be = self.be > 0;
        self.save();
        self.commit(h, be);
        // Backward-Euler steps restart after a discontinuity: their first derivative may still be
        // an impulse (a capacitor switched onto a source), so they are sized (`discontinuity`), not checked.
        if !jump && !be && self.hist > 0 {
            let (r, trap) = self.error(h);
            // Optimal step ratio for an error growing as h^(order+1): r^(-1/3) trapezoidal, r^(-1/2) first order.
            let ratio = |r: f64| 0.9 / if trap { r.cbrt() } else { r.sqrt() };
            // hmin·(1 + 1e-6): a step resized to hmin lands a rounding hair above it; rejecting it
            // again recomputed the same step forever (step() never returned, the app froze).
            if r > 1.0 && h > hmin * (1.0 + 1e-6) {
                self.restore();
                self.x.copy_from_slice(&self.xs);
                self.h_lte = h * ratio(r).clamp(0.1, 0.9);
                self.stats[1] += 1;
                return Ok(Try::Again(None));
            }
            // Next step: grow at most ×2; a step that was cut short for another reason says
            // nothing against the longer one allowed before.
            let f = if r < 0.09 { 2.0 } else { ratio(r).min(2.0) };
            self.h_lte = if f < 1.0 { h * f } else { self.h_lte.max(h * f) };
        }
        self.time = t1;
        // The trapezoidal rule restarts only from settled derivatives: one more micro-step, twice as
        // long, while they still move (see `settled`).
        if be && self.be == 1 && self.hist > 0 && self.be_n < BE_EXTRA && !self.settled(h) {
            (self.be_n, self.h_be) = (self.be_n + 1, 2.0 * self.h_be);
        } else {
            self.be = self.be.saturating_sub(1);
        }
        self.accept_history(h, jump || be);
        self.stats[0] += 1;
        if std::mem::take(&mut self.blown) {
            self.discontinuity();
        }
        Ok(Try::Done)
    }

    /// A discrete change (event, source edge, parameter edit, fuse): no derivative history across
    /// it, and two backward-Euler micro-steps of 1e-4 of the step (`attempt`): the first takes the
    /// impulse of a capacitor switched onto a source, the second leaves consistent derivatives (more
    /// while they are not, see `settled`), so the trapezoidal rule restarts under truncation-error control. (Full-length backward-Euler
    /// steps cannot be checked through such an impulse, and unchecked they made a 555 run 0.5 % slow
    /// and a relay's contacts read 3 % late.)
    fn discontinuity(&mut self) {
        (self.be, self.hist, self.ev_tol, self.h_be, self.be_n) = (2, 0, 0.0, 0.0, 0);
    }

    /// After a backward-Euler micro-step of length `h` (`commit` done, `accept_history` not yet): are
    /// the derivatives settled, each moving since the last micro-step by under a tenth of itself, or
    /// at the slope it had over the last one within a tenth (a smooth ramp, e.g. a capacitor's
    /// current growing from 0 with its charging coil's), or by less than a step of 1/BE_FRAC
    /// micro-steps can carry within the tolerance? A stiff
    /// transient started by the discrete change may still be decaying geometrically, e.g. a coil's
    /// current cut by a MOSFET turning off, forced to zero through GMIN alone (τ = L·GMIN, 1e-15 s for
    /// 1 mH): two micro-steps leave its voltage at hundreds of volts, and the trapezoidal rule
    /// restarted from that rings, swinging the drain far below ground.
    fn settled(&self, h: f64) -> bool {
        let h_nom = self.h_be / (BE_FRAC * f64::from(1u32 << self.be_n));
        self.dyn_idx.iter().all(|&i| {
            let c = &self.comps[i];
            states(c).iter().zip(&c.lte).all(|(st, &[x0, d0, s0])| {
                let Some((x1, d1, k)) = *st else { return true };
                let dd = (d1 - d0).abs();
                dd <= 0.1 * d0.abs() || ((d1 - d0) / h - s0).abs() <= 0.1 * s0.abs() || h_nom / 2.0 * dd <= self.reltol * self.scale[k].max(x0.abs()).max(x1.abs()) + ATOL[k]
            })
        })
    }

    /// Index lists: parts with `commit` state, with event logic, sources that vary in time.
    fn index(&mut self) {
        let (mut d, mut e, mut s) = (vec![], vec![], vec![]);
        for (i, c) in self.comps.iter().enumerate() {
            match c.kind {
                Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } | Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } | Kind::DcMotor { .. } | Kind::UniversalMotor { .. } | Kind::Crystal { .. } | Kind::Fuse { .. } => d.push(i),
                Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } => {
                    d.push(i);
                    e.push(i);
                }
                Kind::VoltageSource { wave, .. } | Kind::Rail { wave, .. } if wave != Waveform::Dc => s.push(i),
                Kind::Clock { .. } => s.push(i),
                _ if discrete(c, &self.x, false).is_some() => e.push(i),
                _ => {}
            }
        }
        (self.dyn_idx, self.ev_idx, self.src_idx) = (d, e, s);
        self.snap.reserve(self.dyn_idx.len());
    }

    /// Would the event logic change a part's state at the solution `x` (`interp`: the scratch
    /// `xi`, else the current solution)?
    fn pending(&self, interp: bool) -> bool {
        let x = if interp { &self.xi } else { &self.x };
        self.ev_idx.iter().any(|&i| {
            let c = &self.comps[i];
            discrete(c, x, false).is_some_and(|(q, _, out, _)| q != c.q || out != c.out)
        })
    }

    /// Fraction of the step at which the event logic first changes along the straight line from
    /// the step's start `xs` to its end `x` (bisection; the start itself has no pending event).
    fn locate(&mut self) -> f64 {
        let (mut lo, mut hi) = (0.0, 1.0);
        while hi - lo > 1e-4 {
            let mid = 0.5 * (lo + hi);
            for ((xi, a), b) in self.xi.iter_mut().zip(&self.xs).zip(&self.x) {
                *xi = a + mid * (b - a);
            }
            if self.pending(true) { hi = mid } else { lo = mid }
        }
        hi
    }

    fn save(&mut self) {
        self.snap.clear();
        for &i in &self.dyn_idx {
            let c = &self.comps[i];
            self.snap.push((c.v, c.i, c.s, c.q, c.ring));
        }
        self.snap_be = self.be;
    }

    fn restore(&mut self) {
        for (&i, &(v, cur, s, q, ring)) in self.dyn_idx.iter().zip(&self.snap) {
            let c = &mut self.comps[i];
            (c.v, c.i, c.s, c.q, c.ring) = (v, cur, s, q, ring);
        }
        (self.be, self.blown) = (self.snap_be, false);
    }

    /// Truncation error of the trapezoidal step just committed, over its tolerance (worst state),
    /// and whether it is the trapezoidal estimate: h³/12·|x'''| from divided differences of the
    /// derivative over this step and the last. Without an older point (first step after a jump)
    /// the first-order term h/2·|Δx'| stands in, allowed K1 tolerances.
    fn error(&self, h: f64) -> (f64, bool) {
        let trap = self.hist >= 2;
        let (c3, c1) = (h * h * h / 6.0 / (h + self.h_prev), h / 2.0 / K1);
        let mut r: f64 = 0.0;
        for &i in &self.dyn_idx {
            let c = &self.comps[i];
            for (st, &[x0, d0, dd]) in states(c).iter().zip(&c.lte) {
                let Some((x1, d1, k)) = *st else { continue };
                let tol = self.reltol * self.scale[k].max(x0.abs()).max(x1.abs()) + ATOL[k];
                let e = if trap { c3 * ((d1 - d0) / h - dd).abs() } else { c1 * (d1 - d0).abs() };
                if e.is_finite() {
                    r = r.max(e / tol);
                }
            }
        }
        (r, trap)
    }

    /// After an accepted step: derivative history, signal amplitudes, and the solution is fresh.
    /// `restart`: the step's derivatives do not continue the older ones (source jump, backward Euler).
    fn accept_history(&mut self, h: f64, restart: bool) {
        let decay = 1.0 / (1.0 + h / SCALE_HOLD);
        let mut inst = [0.0f64; 3];
        for (k, v) in self.x.iter().enumerate() {
            let c = usize::from(k >= self.nn);
            inst[c] = inst[c].max(v.abs());
        }
        for &i in &self.dyn_idx {
            let c = &mut self.comps[i];
            let st = states(c);
            for (st, lte) in st.iter().zip(c.lte.iter_mut()) {
                if let Some((x1, d1, k)) = *st {
                    *lte = [x1, d1, (d1 - lte[1]) / h];
                    inst[k] = inst[k].max(x1.abs());
                }
            }
        }
        for (s, i) in self.scale.iter_mut().zip(inst) {
            *s = (*s * decay).max(i);
        }
        self.hist = if restart { 1 } else { (self.hist + 1).min(2) };
        self.h_prev = h;
        self.fresh = true;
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

    /// Per-step setup: gate outputs, flip-flop latching, relay/thyristor states (from the last
    /// solution), then companion models. A discrete change makes this step backward Euler.
    fn prepare(&mut self, h: f64, init: bool) {
        // Events once per accepted solution: a rejected step tried again must not re-run them
        // (a thyristor that just fired would read the off-state current and drop out).
        if init || std::mem::take(&mut self.fresh) {
            let mut event = false;
            for &i in &self.ev_idx {
                let c = &mut self.comps[i];
                if let Some((q, clk, out, fired)) = discrete(c, &self.x, init) {
                    event |= q != c.q || out != c.out;
                    (c.q, c.clk, c.out) = (q, clk, out);
                    self.refine |= fired && !init;
                }
            }
            if event {
                self.discontinuity();
            }
        }
        // The t = 0 nanoseconds are backward Euler: a capacitor charged at once must not carry its
        // impulse current on into a trapezoidal history.
        let be = init || self.be > 0;
        for c in self.comps.iter_mut() {
            match c.kind {
                Kind::Capacitor { farads } | Kind::Electrolytic { farads, .. } => {
                    let g = if be { farads / h } else { 2.0 * farads / h };
                    let ih = if be { -g * c.v } else { -(g * c.v + c.i) };
                    // ESR in series: i = g·(v − esr·i) + ih.
                    let d = 1.0 + g * esr(&c.kind);
                    (c.g, c.ih) = (g / d, ih / d);
                }
                Kind::Inductor { henries: l } | Kind::Transformer { lp: l, .. } | Kind::CenterTapTransformer { lp: l, .. } => {
                    c.g = if be { h / l } else { h / (2.0 * l) };
                    c.ih = if be { c.i } else { c.i + c.g * c.v };
                }
                Kind::Relay { coil_ohms, .. } | Kind::RelaySpdt { coil_ohms, .. } | Kind::RelayDpdt { coil_ohms, .. } => series_rl(c, coil_ohms, coil_ohms * 1e-4, 0.0, h, be),
                // Back-EMF k·i·ω with ω from the last step: a resistance k·ω (ω ≥ 0).
                Kind::UniversalMotor { ohms, henries, k, .. } => series_rl(c, ohms + k * c.s[0], henries, 0.0, h, be),
                Kind::DcMotor { ohms, henries, k, inertia, load } => {
                    let w = c.s[0];
                    if load > 0.0 && w == 0.0 {
                        // Stuck by Coulomb friction: no back-EMF; `commit` releases it when |k·i| > load.
                        series_rl(c, ohms, henries, 0.0, h, be);
                    } else {
                        // Speed folded into the branch, w_new = s3 + s4·i_new, so e = k·w_new is a
                        // resistance k·s4 behind an EMF k·s3. Trapezoidal on the torque k·i − B·w
                        // (the load is constant over the step), backward Euler on `be` steps.
                        let tl = load * sgn(w);
                        let (d, a, b) = if be {
                            (inertia + h * MOTOR_B, inertia * w - h * tl, h * k)
                        } else {
                            (inertia + h / 2.0 * MOTOR_B, inertia * w + h / 2.0 * (k * c.i - MOTOR_B * w) - h * tl, h / 2.0 * k)
                        };
                        (c.s[3], c.s[4]) = (a / d, b / d);
                        series_rl(c, ohms + k * b / d, henries, k * a / d, h, be);
                    }
                }
                Kind::Crystal { freq, q } => {
                    let w0 = std::f64::consts::TAU * freq;
                    let l = 1.0 / (w0 * w0 * CRY_C1);
                    let r = w0 * l / q;
                    let gl = if be { h / l } else { h / (2.0 * l) };
                    let ihl = if be { c.i } else { c.i + gl * c.v };
                    let gc = if be { CRY_C1 / h } else { 2.0 * CRY_C1 / h };
                    let ihc = if be { -gc * c.s[0] } else { -(gc * c.s[0] + c.i) };
                    let (rl, rc) = (1.0 / gl, 1.0 / gc);
                    let (el, ec) = (-ihl * rl, -ihc * rc);
                    let rt = r + rl + rc;
                    (c.g, c.ih) = (1.0 / rt, -(el + ec) / rt);
                    (c.s[5], c.s[6], c.s[7], c.s[8]) = (rl, el, rc, ec);
                    let gp = if be { CRY_CP / h } else { 2.0 * CRY_CP / h };
                    c.s[3] = gp;
                    c.s[4] = if be { -gp * c.s[1] } else { -(gp * c.s[1] + c.s[2]) };
                }
                _ => {}
            }
        }
    }

    /// Store reactive state after a solved step.
    /// `be`: the step was backward Euler.
    fn commit(&mut self, h: f64, be: bool) {
        for c in self.comps.iter_mut() {
            let vt = || volt(&self.x, c.nd[0]) - volt(&self.x, c.nd[1]);
            let v0 = c.v;
            match c.kind {
                Kind::Capacitor { .. } | Kind::Electrolytic { .. } => {
                    let i0 = c.i;
                    let v = vt();
                    c.i = c.g * v + c.ih;
                    c.v = v - esr(&c.kind) * c.i;
                    unring(&mut c.i, i0, &mut c.ring, !be);
                }
                Kind::Inductor { .. } | Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } => {
                    c.v = vt();
                    c.i = c.g * c.v + c.ih;
                    unring(&mut c.v, v0, &mut c.ring, !be);
                }
                Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } | Kind::DcMotor { .. } | Kind::UniversalMotor { .. } => {
                    let v = vt();
                    c.i = c.g * v + c.ih;
                    c.v = v - c.s[1] * c.i - c.s[2];
                    unring(&mut c.v, v0, &mut c.ring, !be);
                    let mech = match c.kind {
                        Kind::DcMotor { load, .. } if load == 0.0 || c.s[0] != 0.0 => {
                            // The speed `prepare` folded into the branch; friction cannot reverse it.
                            let (w, wn) = (c.s[0], c.s[3] + c.s[4] * c.i);
                            c.s[0] = if load > 0.0 && wn * w < 0.0 { 0.0 } else { wn };
                            None
                        }
                        Kind::DcMotor { k, inertia, load, .. } => Some((k * c.i, inertia, load)),
                        Kind::UniversalMotor { k, inertia, load, .. } => Some((k * c.i * c.i, inertia, load)),
                        _ => None,
                    };
                    if let Some((torque, inertia, load)) = mech {
                        let w = c.s[0];
                        let wn = (inertia * w + h * (torque - load * if w == 0.0 { sgn(torque) } else { sgn(w) })) / (inertia + h * MOTOR_B);
                        // Friction cannot reverse the rotor: it stops at zero, and stays there while torque ≤ load.
                        let stops = load > 0.0 && (if w == 0.0 { torque.abs() <= load } else { wn * w < 0.0 });
                        c.s[0] = if stops { 0.0 } else { wn };
                    }
                }
                Kind::Crystal { .. } => {
                    let v = vt();
                    c.i = c.g * v + c.ih;
                    c.v = c.s[5] * c.i + c.s[6];
                    c.s[0] = c.s[7] * c.i + c.s[8];
                    c.s[2] = c.s[3] * v + c.s[4];
                    c.s[1] = v;
                }
                Kind::Fuse { amps, slow } => {
                    if let Some(r) = resistance(&c.kind, c.q) {
                        c.i = vt() / r; // with the state this step was solved with, before it may blow
                        let heat = (c.i / amps.max(1e-9)).powi(2);
                        let tau = if slow { FUSE_TAU_T } else { FUSE_TAU_F };
                        c.s[0] += (heat - c.s[0]) * -(-h / tau).exp_m1();
                        if !c.q && c.s[0] >= FUSE_THETA {
                            c.q = true;
                            self.blown = true;
                        }
                    }
                }
                _ => {}
            }
        }
    }

    fn newton(&mut self, t: f64) -> Result<(), SimError> {
        let n = self.m.n;
        let maxit = if self.nonlinear { 100 } else { 1 };
        self.xi.copy_from_slice(&self.x);
        for it in 0..maxit {
            let limited = build(&mut self.m, &mut self.comps, &self.xi, t, self.gcap, self.arcs);
            let m = &mut self.m;
            for k in 0..self.nn {
                m.a[k * n + k] += GMIN;
            }
            for &k in &self.tie {
                m.a[k * n + k] += 1e-3;
            }
            // Slow to converge: estimate the rounding noise of the solve, |A⁻¹|·eps·(|A||x| + |b|). A part
            // held only by blocked junctions (~1e-11 S) beside a closed contact (1e3 S) has cond(A) ~ 1e14,
            // so its voltage is only defined to ~0.1 mV: Newton must not ask for more than that.
            let noisy = it >= 8;
            if noisy {
                for (r, e) in self.xe.iter_mut().enumerate() {
                    let row = &m.a[r * n..(r + 1) * n];
                    *e = f64::EPSILON * (m.b[r].abs() + row.iter().zip(&self.xi).map(|(a, x)| (a * x).abs()).sum::<f64>());
                }
            }
            // A linear circuit's matrix only changes with h, parameters or switch states: reuse its LU.
            if self.nonlinear || m.key != m.a {
                if !self.nonlinear {
                    m.key.clone_from(&m.a);
                }
                std::mem::swap(&mut m.a, &mut m.lu); // `build` clears `a` anyway
                self.stats[2] += 1;
                if !lu_factor(&mut m.lu, &mut m.piv, &mut m.nz, n) {
                    m.key.clear();
                    return Err(SimError::Diverged("Matrice singulière : vérifiez le câblage du circuit".into()));
                }
            }
            self.xn.copy_from_slice(&m.b);
            lu_solve(&m.lu, &m.piv, &mut self.xn, n);
            if noisy {
                lu_solve(&m.lu, &m.piv, &mut self.xe, n);
            }
            let (x, xn) = (&mut self.xi, &self.xn);
            if xn.iter().any(|v| !v.is_finite()) {
                return Err(SimError::Diverged("La simulation a divergé (valeurs non finies)".into()));
            }
            if !self.nonlinear {
                self.x.copy_from_slice(xn);
                return Ok(());
            }
            let mut ok = !limited;
            for k in 0..n {
                // reltol default 1e-4 (SPICE uses 1e-3): a sub-circuit floating behind blocked diodes is so
                // ill-conditioned that rounding noise (~µV) would otherwise never meet a 1e-6 reltol.
                let tol = if k < self.nn { 1e-6 } else { 1e-9 } + self.reltol * xn[k].abs().max(x[k].abs()) + if noisy { self.xe[k].abs() } else { 0.0 };
                ok &= (xn[k] - x[k]).abs() <= tol;
            }
            if ok {
                self.x.copy_from_slice(xn);
                return Ok(());
            }
            let w = if it >= 30 { 0.5 } else { 1.0 };
            for k in 0..n {
                x[k] += w * (xn[k] - x[k]);
            }
        }
        Err(SimError::Diverged("La simulation n'a pas convergé".into()))
    }

    /// Newton from the previous solution; on failure restart from zero, with gain continuation
    /// when there are op-amps (their saturated regions defeat plain Newton).
    fn solve_robust(&mut self, t: f64, force_restart: bool) -> Result<(), SimError> {
        // newton leaves `x` untouched on failure.
        if !force_restart && self.newton(t).is_ok() {
            return Ok(());
        }
        self.x.fill(0.0);
        for c in self.comps.iter_mut() {
            c.vl = [0.0; 8];
        }
        if self.has_opamp {
            let gmax = self.comps.iter().filter_map(|c| if let Kind::OpAmp { gain, .. } | Kind::OpAmp5 { gain } = c.kind { Some(gain) } else { None }).fold(1.0, f64::max);
            let mut g = 1.0;
            while g < gmax * 2.0 {
                self.gcap = g;
                if let Err(e) = self.newton(t) {
                    self.gcap = f64::INFINITY;
                    return Err(e);
                }
                g *= 2.0; // x2: the tanh knee moves with g, so each stage starts inside it
            }
            self.gcap = f64::INFINITY;
        }
        self.newton(t)
    }

    /// Pin currents from the final solution.
    fn finish(&mut self) {
        let x = &self.x;
        for (c, out) in self.comps.iter_mut().zip(self.pin_i.iter_mut()) {
            let v = |k: usize| volt(x, c.nd[k]);
            let br = || if c.br < x.len() { x[c.br] } else { 0.0 };
            out.fill(0.0);
            if let Kind::Fuse { .. } = c.kind {
                (out[0], out[1]) = (c.i, -c.i);
                continue;
            }
            if let Some(r) = resistance(&c.kind, c.q) {
                let i = (v(0) - v(1)) / r;
                (out[0], out[1]) = (i, -i);
                continue;
            }
            match &c.kind {
                Kind::Potentiometer { ohms, pos } => {
                    let ia = (v(0) - v(2)) / (ohms * pos).max(1e-3);
                    let ib = (v(1) - v(2)) / (ohms * (1.0 - pos)).max(1e-3);
                    out.copy_from_slice(&[ia, ib, -(ia + ib)]);
                }
                Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } | Kind::DcMotor { .. } | Kind::UniversalMotor { .. } => (out[0], out[1]) = (c.i, -c.i),
                Kind::Crystal { .. } => {
                    let i = c.i + c.s[2];
                    (out[0], out[1]) = (i, -i);
                }
                Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } => {
                    (out[0], out[1]) = (c.i, -c.i);
                    for (j, &(a, b)) in contacts(&c.kind).iter().enumerate() {
                        let i = (v(a) - v(b)) * contact(c.q == (j % 2 == 0));
                        out[a] += i;
                        out[b] -= i;
                    }
                }
                Kind::Varistor { volts } => {
                    let (is, vt) = varistor(*volts);
                    let u = v(0) - v(1);
                    let i = junc(u, is, vt, 1.0).0 - junc(-u, is, vt, 1.0).0;
                    (out[0], out[1]) = (i, -i);
                }
                Kind::Diac { vbo } => {
                    let u = v(0) - v(1);
                    let i = if c.q { diac_i(u, *vbo) } else { 1e-9 * u };
                    (out[0], out[1]) = (i, -i);
                }
                Kind::CenterTapTransformer { ratio, .. } => {
                    let (j1, j2) = (br(), x[c.br + 1]);
                    let i1 = c.i - ratio * (j1 + j2);
                    out.copy_from_slice(&[i1, -i1, j1, j2 - j1, -j2]);
                }
                Kind::SwitchSpdt { to_b } => {
                    let (ia, ib) = ((v(0) - v(1)) * contact(!*to_b), (v(0) - v(2)) * contact(*to_b));
                    out.copy_from_slice(&[ia + ib, -ia, -ib]);
                }
                Kind::LogicInput { .. } | Kind::Clock { .. } => out[0] = GOUT * (v(0) - c.out[0]),
                Kind::Optocoupler { ctr } => {
                    let (is, vt) = opto_led();
                    let f = junc(v(0) - v(1), is, vt, 1.0).0;
                    let ic = ctr * f * ((v(2) - v(3)) / OPTO_VSAT).tanh();
                    out.copy_from_slice(&[f, -f, ic, -ic]);
                }
                Kind::Battery { .. } => (out[0], out[1]) = (br(), -br()),
                Kind::SymSupply { .. } => {
                    let (a, b) = (br(), x[c.br + 1]);
                    out.copy_from_slice(&[a, -(a + b), b]);
                }
                Kind::Regulator { vout, iq, .. } => {
                    let iq = if *vout < 0.0 { -iq } else { *iq };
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
                Kind::OptoTriac { .. } => {
                    let (is, vt) = opto_led();
                    let f = junc(v(0) - v(1), is, vt, 1.0).0;
                    let it = if c.q { jn_i(x, c.nd[3], c.nd[2]) - jn_i(x, c.nd[2], c.nd[3]) } else { 1e-9 * (v(3) - v(2)) };
                    out.copy_from_slice(&[f, -f, -it, it]);
                }
                Kind::Bridge => {
                    let d = |a, k| jn_i(x, c.nd[a], c.nd[k]);
                    let (f1, f2, f3, f4) = (d(0, 2), d(1, 2), d(3, 0), d(3, 1));
                    out.copy_from_slice(&[f1 - f3, f2 - f4, -f1 - f2, f3 + f4]);
                }
                Kind::Thyristor { .. } | Kind::Triac { .. } => {
                    let tri = matches!(c.kind, Kind::Triac { .. });
                    let d = |a, k| jn_i(x, c.nd[a], c.nd[k]);
                    let (ig, on) = if tri { (d(2, 1) - d(1, 2), d(0, 1) - d(1, 0)) } else { (d(2, 1), d(0, 1)) };
                    let iak = if c.q { on } else { 1e-9 * (v(0) - v(1)) };
                    out.copy_from_slice(&[iak, -iak - ig, ig]);
                }
                Kind::Timer555 => {
                    let (vc, vg) = (v(4), v(0));
                    let (idiv_hi, idiv_lo) = ((v(7) - vc) / 5e3, (vc - vg) / 1e4);
                    let ir = (v(3) - v(7)) * 1e-5;
                    let io = if c.q { GOUT * (v(2) - v(7) + 1.5) } else { GOUT * (v(2) - vg - 0.1) };
                    let idis = if c.q { 0.0 } else { 0.1 * (v(6) - vg) };
                    out[0] = -idiv_lo - io * f64::from(!c.q) - idis;
                    out[2] = io;
                    out[3] = ir;
                    out[4] = idiv_lo - idiv_hi;
                    out[6] = idis;
                    out[7] = idiv_hi - ir - io * f64::from(c.q);
                }
                Kind::Comparator { .. } => out[2] = GOUT * (v(2) - c.out[0]),
                Kind::OpAmp5 { gain } => {
                    let (i, _) = op5([0, 1, 2, 3, 4].map(v), *gain);
                    out.copy_from_slice(&i);
                }
                Kind::Transformer { ratio, .. } => {
                    let j = br();
                    let i1 = c.i - ratio * j;
                    out.copy_from_slice(&[i1, -i1, j, -j]);
                }
                Kind::VoltageSource { .. } | Kind::Ammeter => (out[0], out[1]) = (br(), -br()),
                Kind::Rail { .. } => out[0] = br(),
                Kind::CurrentSource { amps } => (out[0], out[1]) = (-amps, *amps),
                Kind::Logic { .. } => {
                    let o = c.nd.len() - 1;
                    out[o] = GOUT * (v(o) - c.out[0]);
                }
                Kind::DFlipFlop { .. } => {
                    out[2] = GOUT * (v(2) - c.out[0]);
                    out[3] = GOUT * (v(3) - c.out[1]);
                }
                kind => {
                    let nodes = [c.nd[0], c.nd.get(1).copied().unwrap_or(0), c.nd.get(2).copied().unwrap_or(0)];
                    let vs = nodes.map(|k| volt(x, k));
                    if let Some(d) = nl3(kind, vs, &mut [0.0; 2], false, f64::INFINITY) {
                        for (o, i) in out.iter_mut().zip(d.i) {
                            *o = i;
                        }
                    }
                }
            }
        }
        if self.arcs {
            for (c, out) in self.comps.iter().zip(self.pin_i.iter_mut()) {
                for &(a, b) in contacts(&c.kind) {
                    let i = arc_i(x, c.nd[a], c.nd[b]);
                    out[a] += i;
                    out[b] -= i;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use circuit::{Component, Wire};

    fn dc(v: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: v, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
    }
    fn res(r: f64) -> Kind {
        Kind::Resistor { ohms: r }
    }

    /// Build a circuit from (kind, net names per pin). Pins go straight up (or down) to a
    /// per-net bus so unrelated pins never touch. Net "0" must be used with a Ground part.
    pub(super) fn ckt(parts: &[(Kind, &[&str])]) -> Circuit {
        let mut c = Circuit::default();
        let mut nets: Vec<&str> = vec![];
        let mut ups: Vec<Vec<i32>> = vec![]; // x of pins going up, per net
        let mut downs: Vec<Vec<i32>> = vec![];
        for (i, (k, names)) in parts.iter().enumerate() {
            let comp = Component { kind: k.clone(), pos: (200 * i as i32, 0), rot: 0, label: String::new(), part: None, rating: Default::default() };
            for (j, (p, name)) in comp.pins().into_iter().zip(names.iter()).enumerate() {
                let ni = nets.iter().position(|n| n == name).unwrap_or_else(|| {
                    nets.push(name);
                    ups.push(vec![]);
                    downs.push(vec![]);
                    nets.len() - 1
                });
                let (ybus, list) = if p.1 <= 0 { (-100 - 10 * ni as i32, &mut ups[ni]) } else { (100 + 10 * ni as i32, &mut downs[ni]) };
                // Stub sideways to a column of its own, then up/down to the bus.
                let xc = p.0 + (p.0 - comp.pos.0).signum() * (10 + 2 * j as i32);
                if xc != p.0 {
                    c.wires.push(Wire { a: p, b: (xc, p.1) });
                }
                c.wires.push(Wire { a: (xc, p.1), b: (xc, ybus) });
                list.push(xc);
            }
            c.components.push(comp);
        }
        for ni in 0..nets.len() {
            let xl = -5000 - 10 * ni as i32;
            let (yu, yd) = (-100 - 10 * ni as i32, 100 + 10 * ni as i32);
            c.wires.push(Wire { a: (xl, yu), b: (xl, yd) });
            for (list, y) in [(&ups[ni], yu), (&downs[ni], yd)] {
                if let Some(&mx) = list.iter().max() {
                    c.wires.push(Wire { a: (xl, y), b: (mx, y) });
                }
            }
        }
        c
    }

    fn run(s: &mut Simulator, dt: f64, n: usize) {
        for _ in 0..n {
            s.step(dt).unwrap();
        }
    }

    #[test]
    fn divider() {
        let c = ckt(&[(dc(10.0), &["a", "0"]), (res(1e3), &["a", "b"]), (res(3e3), &["b", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(2, 0) - 7.5).abs() < 1e-6);
        assert!((s.pin_voltage(1, 0) - 10.0).abs() < 1e-6);
    }

    #[test]
    fn rc_charge() {
        let c = ckt(&[(dc(1.0), &["a", "0"]), (res(1e3), &["a", "b"]), (Kind::Capacitor { farads: 1e-6 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 100);
        let want = 1.0 - (-1.0f64).exp();
        assert!((s.pin_voltage(2, 0) - want).abs() / want < 0.02, "{}", s.pin_voltage(2, 0));
    }

    #[test]
    fn rl_rise() {
        let c = ckt(&[(dc(1.0), &["a", "0"]), (res(100.0), &["a", "b"]), (Kind::Inductor { henries: 0.1 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 100); // t = tau = 1 ms
        let want = 0.01 * (1.0 - (-1.0f64).exp());
        assert!((s.pin_current(2, 0) - want).abs() / want < 0.02, "{}", s.pin_current(2, 0));
    }

    #[test]
    fn lc_frequency() {
        let c = ckt(&[(dc(1.0), &["a", "0"]), (Kind::Inductor { henries: 1e-3 }, &["a", "b"]), (Kind::Capacitor { farads: 1e-6 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        let t_ideal = std::f64::consts::TAU * (1e-3f64 * 1e-6).sqrt();
        let (mut best, mut tbest) = (0.0, 0.0);
        while s.time() < t_ideal {
            s.step(2e-7).unwrap();
            if s.pin_voltage(2, 0) > best {
                (best, tbest) = (s.pin_voltage(2, 0), s.time());
            }
        }
        assert!((2.0 * tbest - t_ideal).abs() / t_ideal < 0.02, "period {}", 2.0 * tbest);
        assert!((best - 2.0).abs() < 0.05, "peak {best}");
    }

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
    fn nand_truth_table() {
        let nand = Kind::Logic { gate: Gate::Nand, vhigh: 5.0 };
        let c = ckt(&[(dc(0.0), &["a", "0"]), (dc(0.0), &["b", "0"]), (nand, &["a", "b", "y"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        for (a, b, y) in [(0.0, 0.0, 5.0), (0.0, 5.0, 5.0), (5.0, 0.0, 5.0), (5.0, 5.0, 0.0)] {
            let mut c2 = c.clone();
            c2.components[0].kind = dc(a);
            c2.components[1].kind = dc(b);
            s.update_params(&c2);
            run(&mut s, 1e-6, 3);
            assert!((s.pin_voltage(2, 2) - y).abs() < 0.01, "{a} {b} -> {}", s.pin_voltage(2, 2));
        }
    }

    #[test]
    fn dff_latches_on_rising_edge() {
        let clk = Kind::VoltageSource { wave: Waveform::Square, vpp: 5.0, offset: 2.5, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        let c = ckt(&[(dc(5.0), &["d", "0"]), (clk, &["clk", "0"]), (Kind::DFlipFlop { vhigh: 5.0 }, &["d", "clk", "q", "nq"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 90); // 0.9 ms, before first rising edge
        assert!(s.pin_voltage(2, 2) < 0.1);
        run(&mut s, 1e-5, 15); // 1.05 ms
        assert!((s.pin_voltage(2, 2) - 5.0).abs() < 0.1);
        assert!(s.pin_voltage(2, 3) < 0.1);
        let mut c2 = c.clone();
        c2.components[0].kind = dc(0.0);
        s.update_params(&c2);
        run(&mut s, 1e-5, 75); // 1.8 ms: clock low, no edge yet
        assert!((s.pin_voltage(2, 2) - 5.0).abs() < 0.1);
        run(&mut s, 1e-5, 25); // 2.05 ms: new edge latches D = 0
        assert!(s.pin_voltage(2, 2) < 0.1);
    }

    #[test]
    fn square_duty_average() {
        let sq = Kind::VoltageSource { wave: Waveform::Square, vpp: 4.0, offset: 2.0, freq: 1000.0, duty: 0.25, phase_deg: 0.0 };
        let c = ckt(&[(sq, &["a", "0"]), (res(1e3), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        let mut sum = 0.0;
        for _ in 0..10_000 {
            s.step(1e-6).unwrap();
            sum += s.pin_voltage(1, 0);
        }
        assert!((sum / 10_000.0 - 1.0).abs() < 0.02, "{}", sum / 10_000.0);
    }

    #[test]
    fn switch_keeps_capacitor_voltage() {
        let sw = |closed| Kind::Switch { closed };
        let c = ckt(&[(dc(5.0), &["a", "0"]), (sw(true), &["a", "b"]), (res(1e3), &["b", "c"]), (Kind::Capacitor { farads: 1e-6 }, &["c", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 100);
        let v = s.pin_voltage(3, 0);
        assert!(v > 4.9);
        let mut c2 = c.clone();
        c2.components[1].kind = sw(false);
        s.update_params(&c2);
        run(&mut s, 1e-4, 100);
        assert!((s.pin_voltage(3, 0) - v).abs() < 0.05, "{}", s.pin_voltage(3, 0));
    }

    fn mixed() -> Circuit {
        let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        ckt(&[
            (sine, &["vs", "0"]),
            (dc(10.0), &["vcc", "0"]),
            (res(1e3), &["vs", "a"]),
            (Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, &["a", "b"]),
            (Kind::Capacitor { farads: 1e-7 }, &["b", "0"]),
            (res(1e4), &["b", "0"]),
            (Kind::Inductor { henries: 1e-2 }, &["a", "l"]),
            (res(500.0), &["l", "0"]),
            (res(1e5), &["a", "base"]),
            (res(1e3), &["vcc", "col"]),
            (Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, &["col", "base", "0"]),
            (res(1e5), &["vcc", "gate"]),
            (res(1e5), &["gate", "0"]),
            (res(1e3), &["vcc", "dr"]),
            (Kind::NMos { vth: 2.0, k: 0.02, lambda: 0.0 }, &["dr", "gate", "0"]),
            (Kind::Transformer { lp: 0.1, ratio: 0.5 }, &["vs", "0", "s", "0"]),
            (res(200.0), &["s", "0"]),
            (Kind::Potentiometer { ohms: 1e4, pos: 0.3 }, &["vcc", "0", "w"]),
            (res(1e3), &["w", "0"]),
            (Kind::Ground, &["0"]),
        ])
    }

    #[test]
    fn pin_currents_sum_to_zero() {
        let c = mixed();
        let mut s = Simulator::new(&c).unwrap();
        for _ in 0..300 {
            s.step(5e-6).unwrap();
            for (i, comp) in c.components.iter().enumerate() {
                let sum: f64 = (0..comp.kind.pin_offsets().len()).map(|p| s.pin_current(i, p)).sum();
                assert!(sum.abs() < 1e-9, "comp {i} {:?} sum {sum}", comp.kind);
            }
        }
    }

    #[test]
    fn floating_loop_without_ground_simulates() {
        // V1 − is the implicit reference: 5 V across 1 kΩ gives 5 mA.
        let c = ckt(&[(dc(5.0), &["a", "b"]), (res(1e3), &["a", "b"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 0) - 5.0).abs() < 1e-6);
        assert!((s.pin_current(1, 0) - 5e-3).abs() < 1e-8);
    }

    #[test]
    fn speed_1000_steps() {
        let c = mixed();
        assert!(c.components.len() >= 20);
        let mut s = Simulator::new(&c).unwrap();
        let t = std::time::Instant::now();
        for _ in 0..1000 {
            s.step(5e-6).unwrap();
        }
        let ms = t.elapsed().as_millis();
        let limit = if cfg!(debug_assertions) { 2000 } else { 100 };
        assert!(ms < limit, "{ms} ms");
    }

    // ---- new components ----

    fn with_kind(c: &Circuit, i: usize, k: Kind) -> Circuit {
        let mut c2 = c.clone();
        c2.components[i].kind = k;
        c2
    }

    #[test]
    fn battery_under_load() {
        let c = ckt(&[(Kind::Battery { volts: 9.0, r_int: 0.5 }, &["a", "0"]), (res(1.0), &["a", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 0) - 9.0 / 1.5).abs() < 1e-6, "{}", s.pin_voltage(1, 0));
        assert!((s.pin_current(0, 0) + 6.0).abs() < 1e-6);
    }

    #[test]
    fn sym_supply_rails() {
        let c = ckt(&[(Kind::SymSupply { volts: 15.0 }, &["p", "0", "n"]), (res(1e3), &["p", "0"]), (res(1e3), &["n", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(0, 0) - 15.0).abs() < 1e-6);
        assert!((s.pin_voltage(0, 2) + 15.0).abs() < 1e-6);
        let sum: f64 = (0..3).map(|p| s.pin_current(0, p)).sum();
        assert!(sum.abs() < 1e-9);
    }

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

    fn bridge_rc() -> Circuit {
        let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        ckt(&[(sine, &["a", "b"]), (Kind::Bridge, &["a", "b", "p", "0"]), (Kind::Capacitor { farads: 1e-6 }, &["p", "0"]), (res(1e4), &["p", "0"]), (Kind::Ground, &["0"])])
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
    fn fuse_blows_and_latches() {
        let fuse = Kind::Fuse { amps: 1.0, slow: false };
        let c = ckt(&[(dc(10.0), &["a", "0"]), (fuse.clone(), &["a", "b"]), (res(100.0), &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 50);
        assert_eq!(s.state(1), 0.0, "0.1 A is fine");
        assert!(s.pin_voltage(2, 0) > 9.9);
        // 10 A: a fast fuse melts in ~10 ms.
        let c2 = with_kind(&c, 2, res(1.0));
        s.update_params(&c2);
        run(&mut s, 1e-4, 50);
        assert_eq!(s.state(1), 0.0, "5 ms is not enough");
        run(&mut s, 1e-4, 100);
        assert_eq!(s.state(1), 1.0);
        assert!(s.pin_voltage(2, 0) < 1e-3, "{}", s.pin_voltage(2, 0));
        s.update_params(&with_kind(&c, 2, res(100.0)));
        run(&mut s, 1e-4, 10);
        assert_eq!(s.state(1), 1.0, "latched");
        assert_eq!(Simulator::new(&c).unwrap().state(1), 0.0, "new simulator = new fuse");
    }

    #[test]
    fn fuse_current_matches_its_circuit_on_the_step_it_blows() {
        // Series loop source -> fuse -> 1 Ω: the fuse reports the current the step was solved with.
        let c = ckt(&[(dc(10.0), &["a", "0"]), (Kind::Fuse { amps: 1.0, slow: false }, &["a", "b"]), (res(1.0), &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        for _ in 0..300 {
            s.step(1e-4).unwrap();
            let (fuse, load) = (s.pin_current(1, 0), s.pin_current(2, 0));
            assert!((fuse - load).abs() <= 1e-6 * load.abs().max(1e-6), "fuse {fuse} vs load {load} (blown: {})", s.state(1));
        }
        assert_eq!(s.state(1), 1.0);
    }

    #[test]
    fn relay_pull_in_and_hysteresis() {
        let relay = Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 };
        let c = ckt(&[
            (dc(5.0), &["c", "0"]),
            (dc(12.0), &["s", "0"]),
            (relay, &["c", "0", "s", "l"]),
            (res(1e3), &["l", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 20);
        assert_eq!(s.state(2), 1.0);
        assert!((s.pin_voltage(3, 0) - 12.0).abs() < 0.05, "{}", s.pin_voltage(3, 0));
        s.update_params(&with_kind(&c, 0, dc(2.5))); // below pull-in, above release
        run(&mut s, 1e-4, 20);
        assert_eq!(s.state(2), 1.0, "hysteresis");
        s.update_params(&with_kind(&c, 0, dc(1.0)));
        run(&mut s, 1e-4, 20);
        assert_eq!(s.state(2), 0.0);
        assert!(s.pin_voltage(3, 0).abs() < 0.01);
        let sum: f64 = (0..4).map(|p| s.pin_current(2, p)).sum();
        assert!(sum.abs() < 1e-9);
    }

    #[test]
    fn motor_reaches_back_emf_speed() {
        let m = Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 };
        let c = ckt(&[(dc(12.0), &["a", "0"]), (m, &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 3000); // 0.3 s, 15 electromechanical time constants
        let w = s.state(1);
        assert!((w - 1200.0).abs() / 1200.0 < 0.01, "speed {w}");
        // No-load current is the friction torque over k: 1e-8 * 1200 / 0.01 = 1.2 mA.
        assert!((s.pin_current(1, 0) - 1.2e-3).abs() < 2e-4, "{}", s.pin_current(1, 0));
    }

    #[test]
    fn thyristor_latches_and_releases() {
        let scr = Kind::Thyristor { igt: 1e-3, ih: 5e-3 };
        let c = ckt(&[
            (dc(10.0), &["v", "0"]),
            (dc(0.0), &["gs", "0"]),
            (res(100.0), &["v", "a"]),
            (res(1e3), &["gs", "g"]),
            (scr, &["a", "0", "g"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 20);
        assert_eq!(s.state(4), 0.0);
        assert!(s.pin_voltage(4, 0) > 9.9, "blocking");
        s.update_params(&with_kind(&c, 1, dc(5.0))); // gate pulse: ~4 mA
        run(&mut s, 1e-5, 5);
        s.update_params(&c); // pulse removed
        run(&mut s, 1e-5, 20);
        assert_eq!(s.state(4), 1.0, "latched");
        assert!(s.pin_voltage(4, 0) < 1.2, "{}", s.pin_voltage(4, 0));
        assert!(s.pin_current(4, 0) > 0.08);
        s.update_params(&with_kind(&c, 0, dc(0.0))); // current removed
        run(&mut s, 1e-5, 20);
        assert_eq!(s.state(4), 0.0);
        s.update_params(&c);
        run(&mut s, 1e-5, 20);
        assert_eq!(s.state(4), 0.0, "stays off without a gate pulse");
        assert!(s.pin_voltage(4, 0) > 9.9);
    }

    #[test]
    fn triac_conducts_both_ways() {
        let tri = Kind::Triac { igt: 5e-3, ih: 10e-3 };
        let c = ckt(&[
            (dc(10.0), &["v", "0"]),
            (dc(0.0), &["gs", "0"]),
            (res(100.0), &["v", "a"]),
            (res(500.0), &["gs", "g"]),
            (tri, &["a", "0", "g"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        for (vs, vg) in [(10.0, 5.0), (-10.0, -5.0)] {
            s.update_params(&with_kind(&with_kind(&c, 0, dc(vs)), 1, dc(vg)));
            run(&mut s, 1e-5, 5);
            s.update_params(&with_kind(&c, 0, dc(vs)));
            run(&mut s, 1e-5, 20);
            assert_eq!(s.state(4), 1.0, "latched at {vs}");
            assert!((s.pin_current(4, 0) - vs.signum() * 0.092).abs() < 0.01, "{}", s.pin_current(4, 0));
            s.update_params(&with_kind(&c, 0, dc(0.0)));
            run(&mut s, 1e-5, 20);
            assert_eq!(s.state(4), 0.0);
        }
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

    fn astable() -> Circuit {
        ckt(&[
            (dc(5.0), &["vcc", "0"]),
            (res(1e3), &["vcc", "dis"]),
            (res(1e4), &["dis", "thr"]),
            (Kind::Capacitor { farads: 1e-8 }, &["thr", "0"]),
            (Kind::Timer555, &["0", "thr", "out", "vcc", "ctl", "thr", "dis", "vcc"]),
            (Kind::Ground, &["0"]),
        ])
    }

    #[test]
    fn timer555_astable_frequency() {
        let mut s = Simulator::new(&astable()).unwrap();
        let (mut edges, mut prev, mut first, mut last) = (0, false, 0.0, 0.0);
        for _ in 0..6000 {
            s.step(1e-6).unwrap();
            let hi = s.pin_voltage(4, 2) > 2.5;
            if hi && !prev && s.time() > 1e-3 {
                if edges == 0 {
                    first = s.time();
                }
                last = s.time();
                edges += 1;
            }
            prev = hi;
        }
        assert!(edges > 20, "{edges}");
        let f = (edges - 1) as f64 / (last - first);
        let want = 1.44 / (21e3 * 1e-8);
        assert!((f - want).abs() / want < 0.05, "{f} vs {want}");
    }

    #[test]
    fn timer555_reset_and_levels() {
        let mut c = astable();
        c.components[4].kind = Kind::Timer555;
        let mut s = Simulator::new(&c).unwrap();
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for _ in 0..2000 {
            s.step(1e-6).unwrap();
            let v = s.pin_voltage(4, 2);
            (lo, hi) = (lo.min(v), hi.max(v));
        }
        assert!((hi - 3.5).abs() < 0.1 && (0.05..0.2).contains(&lo), "{lo} {hi}");
        // RESET tied to ground: output stays low.
        let c = ckt(&[
            (dc(5.0), &["vcc", "0"]),
            (res(1e3), &["vcc", "dis"]),
            (res(1e4), &["dis", "thr"]),
            (Kind::Capacitor { farads: 1e-8 }, &["thr", "0"]),
            (Kind::Timer555, &["0", "thr", "out", "0", "ctl", "thr", "dis", "vcc"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        for _ in 0..1000 {
            s.step(1e-6).unwrap();
            assert!(s.pin_voltage(4, 2) < 0.2);
        }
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

    #[test]
    fn crystal_series_resonance() {
        let (f0, q) = (1e6, 200.0);
        let sweep = |fr: f64| {
            let src = Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0, offset: 0.0, freq: fr, duty: 0.5, phase_deg: 0.0 };
            let c = ckt(&[(src, &["a", "0"]), (res(10.0), &["a", "b"]), (Kind::Crystal { freq: f0, q }, &["b", "0"]), (Kind::Ground, &["0"])]);
            let mut s = Simulator::new(&c).unwrap();
            let dt = 1.0 / (fr * 20.0);
            // In-phase conductance <v·i>/<v²> over whole periods: the shunt capacitance drops out.
            let (mut vi, mut vv) = (0.0, 0.0);
            for k in 0..600 * 20 {
                s.step(dt).unwrap();
                if k >= 400 * 20 {
                    let v = s.pin_voltage(2, 0);
                    vi += v * s.pin_current(2, 0);
                    vv += v * v;
                }
            }
            vi / vv
        };
        let (mut best, mut bf) = (0.0, 0.0);
        for k in -10..=10 {
            let fr = f0 * (1.0 + k as f64 * 0.002);
            let a = sweep(fr);
            if a > best {
                (best, bf) = (a, fr);
            }
        }
        assert!((bf - f0).abs() / f0 < 0.01, "peak at {bf}");
        assert!(best > 20.0 * sweep(f0 * 1.05), "resonance is sharp: {best}");
        assert!((best - 1.0 / (1.0 / (std::f64::consts::TAU * f0 * CRY_C1 * q) + 10.0)).abs() < 0.2 * best, "peak conductance {best}");
    }

    #[test]
    fn ldr_thermistor_buzzer_speaker_values() {
        let ohms = |k: Kind| {
            let c = ckt(&[(dc(1.0), &["a", "0"]), (k, &["a", "0"]), (Kind::Ground, &["0"])]);
            1.0 / Simulator::new(&c).unwrap().pin_current(1, 0)
        };
        let ldr = |light| Kind::Ldr { r_dark: 1e6, r_light: 100.0, light };
        assert!((ohms(ldr(0.0)) - 1e6).abs() < 1.0);
        assert!((ohms(ldr(1.0)) - 100.0).abs() < 1e-3);
        assert!((ohms(ldr(0.5)) - 1e4).abs() < 1.0);
        let ntc = |temp_c| Kind::Thermistor { r25: 1e4, beta: 3950.0, temp_c };
        assert!((ohms(ntc(25.0)) - 1e4).abs() < 1e-3);
        assert!(ohms(ntc(50.0)) < 4.2e3 && ohms(ntc(0.0)) > 3e4);
        assert!((ohms(Kind::Buzzer { ohms: 100.0 }) - 100.0).abs() < 1e-6);
        assert!((ohms(Kind::Speaker { ohms: 8.0 }) - 8.0).abs() < 1e-6);
        // Slider changes are picked up by update_params.
        let c = ckt(&[(dc(1.0), &["a", "0"]), (ldr(0.0), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        s.update_params(&with_kind(&c, 1, ldr(1.0)));
        s.step(1e-6).unwrap();
        assert!((s.pin_current(1, 0) - 0.01).abs() < 1e-6);
    }

    #[test]
    fn state_is_zero_for_plain_parts() {
        let s = Simulator::new(&mixed()).unwrap();
        assert!((0..20).all(|i| s.state(i) == 0.0));
        assert_eq!(s.state(999), 0.0);
    }

    /// The new parts share one circuit by stacking independent sub-circuits far apart.
    fn stacked(parts: &[Circuit]) -> Circuit {
        let mut all = Circuit::default();
        for (n, c) in parts.iter().enumerate() {
            let dy = 4000 * n as i32;
            for k in &c.components {
                let mut k = k.clone();
                k.pos.1 += dy;
                all.components.push(k);
            }
            for w in &c.wires {
                all.wires.push(Wire { a: (w.a.0, w.a.1 + dy), b: (w.b.0, w.b.1 + dy) });
            }
        }
        all
    }

    fn motor(load: f64) -> Kind {
        Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load }
    }
    fn motor_speed(v: f64, load: f64) -> f64 {
        let c = ckt(&[(dc(v), &["a", "0"]), (motor(load), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-3, 500);
        s.state(1)
    }

    #[test]
    fn motor_load_lowers_speed_and_never_reverses() {
        let (v, r, k) = (12.0, 2.0, 0.01);
        let stall = k * v / r;
        let free = motor_speed(v, 0.0);
        let loaded = motor_speed(v, 0.5 * stall);
        let want = (v - r * 0.5 * stall / k) / k;
        assert!(loaded < free && (loaded - want).abs() < 0.05 * want, "free {free} loaded {loaded} want {want}");
        assert_eq!(motor_speed(v, 1.5 * stall), 0.0);
        assert_eq!(motor_speed(-v, 1.5 * stall), 0.0);
    }

    fn noise(offset: f64, vpp: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Noise, vpp, offset, freq: 1000.0, duty: 0.5, phase_deg: 0.0 }
    }

    #[test]
    fn noise_is_bounded_centered_and_reproducible() {
        let c = ckt(&[(noise(2.0, 4.0), &["a", "0"]), (res(1e3), &["a", "0"]), (Kind::Ground, &["0"])]);
        let sample = || {
            let mut s = Simulator::new(&c).unwrap();
            (0..4000).map(|_| { s.step(1e-3).unwrap(); s.pin_voltage(0, 0) }).collect::<Vec<_>>()
        };
        let (a, b) = (sample(), sample());
        assert_eq!(a, b);
        let mean = a.iter().sum::<f64>() / a.len() as f64;
        let (lo, hi) = a.iter().fold((f64::MAX, f64::MIN), |(l, h), &v| (l.min(v), h.max(v)));
        assert!((mean - 2.0).abs() < 0.1, "mean {mean}");
        assert!(lo >= 0.0 && hi <= 4.0 && lo < 0.2 && hi > 3.8, "{lo}..{hi}");
    }

    #[test]
    fn spdt_relay_and_switch_route() {
        let rly = |v| ckt(&[(dc(v), &["c", "0"]), (dc(10.0), &["s", "0"]), (Kind::RelaySpdt { coil_ohms: 400.0, pull_in: 3.5 }, &["c", "0", "s", "no", "nc"]), (res(1e3), &["no", "0"]), (res(1e3), &["nc", "0"]), (Kind::Ground, &["0"])]);
        let (off, on) = (Simulator::new(&rly(0.0)).unwrap(), Simulator::new(&rly(5.0)).unwrap());
        assert!(off.pin_voltage(3, 0) < 0.01 && (off.pin_voltage(4, 0) - 10.0).abs() < 0.01 && off.state(2) == 0.0);
        assert!(on.pin_voltage(3, 0) > 9.99 && on.pin_voltage(4, 0) < 0.01 && on.state(2) == 1.0);
        let sw = |to_b| ckt(&[(dc(10.0), &["s", "0"]), (Kind::SwitchSpdt { to_b }, &["s", "a", "b"]), (res(1e3), &["a", "0"]), (res(1e3), &["b", "0"]), (Kind::Ground, &["0"])]);
        let (a, b) = (Simulator::new(&sw(false)).unwrap(), Simulator::new(&sw(true)).unwrap());
        assert!(a.pin_voltage(2, 0) > 9.99 && a.pin_voltage(3, 0) < 0.01);
        assert!(b.pin_voltage(3, 0) > 9.99 && b.pin_voltage(2, 0) < 0.01);
    }

    #[test]
    fn optocoupler_transfers_current_with_ctr() {
        let c = ckt(&[(dc(5.0), &["a", "0"]), (res(380.0), &["a", "an"]), (dc(10.0), &["vc", "0"]), (res(1e3), &["vc", "c"]), (Kind::Optocoupler { ctr: 0.5 }, &["an", "0", "c", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        let (il, ic) = (s.pin_current(4, 0), s.pin_current(4, 2));
        assert!(il > 5e-3 && (ic / il - 0.5).abs() < 0.02, "led {il} collector {ic}");
        assert!((s.pin_voltage(4, 0) - 1.2).abs() < 0.15, "vf {}", s.pin_voltage(4, 0));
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

    #[test]
    fn logic_input_and_clock_drive_pin() {
        let c = ckt(&[(Kind::LogicInput { high: true, vhigh: 5.0 }, &["a"]), (Kind::LogicInput { high: false, vhigh: 5.0 }, &["b"]), (Kind::Clock { freq: 1000.0, vhigh: 3.3 }, &["c"]), (Kind::LogicProbe, &["c"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        s.step(2.5e-4).unwrap(); // first half period: high
        assert!((s.pin_voltage(0, 0) - 5.0).abs() < 1e-3 && s.pin_voltage(1, 0).abs() < 1e-3);
        assert!((s.pin_voltage(2, 0) - 3.3).abs() < 1e-3 && (s.pin_voltage(3, 0) - 3.3).abs() < 1e-3);
        s.step(5e-4).unwrap();
        assert!(s.pin_voltage(2, 0).abs() < 1e-3, "{}", s.pin_voltage(2, 0));
    }

    #[test]
    fn net_labels_join_nets_and_electrolytic_charges() {
        let lbl = |n: &str| Kind::NetLabel { name: n.into(), dir: Default::default() };
        let c = ckt(&[(dc(10.0), &["a", "0"]), (res(1e3), &["a", "b1"]), (lbl("X"), &["b1"]), (lbl("X"), &["b2"]), (res(1e3), &["b2", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 1) - 5.0).abs() < 1e-3 && (s.pin_voltage(4, 0) - 5.0).abs() < 1e-3);
        let c = ckt(&[(dc(1.0), &["a", "0"]), (res(1e3), &["a", "b"]), (Kind::Electrolytic { farads: 1e-6, esr: 0.0 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 100);
        assert!((s.pin_voltage(2, 0) - 0.632).abs() < 0.02);
    }

    #[test]
    fn speed_1000_steps_new_parts() {
        let regc = ckt(&[(dc(12.0), &["i", "0"]), (Kind::Regulator { vout: 5.0, dropout: 2.0, iq: 1e-3 }, &["i", "0", "o"]), (res(100.0), &["o", "0"]), (Kind::Ground, &["0"])]);
        let motor = ckt(&[(dc(12.0), &["a", "0"]), (Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 }, &["a", "0"]), (Kind::Ground, &["0"])]);
        let rly = ckt(&[(dc(5.0), &["c", "0"]), (dc(12.0), &["s", "0"]), (Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, &["c", "0", "s", "l"]), (res(1e3), &["l", "0"]), (Kind::Ground, &["0"])]);
        let c = stacked(&[bridge_rc(), astable(), regc, motor, rly]);
        assert!(c.components.len() >= 20, "{}", c.components.len());
        let mut s = Simulator::new(&c).unwrap();
        let t = std::time::Instant::now();
        for _ in 0..1000 {
            s.step(1e-6).unwrap();
        }
        let ms = t.elapsed().as_millis();
        let limit = if cfg!(debug_assertions) { 2000 } else { 100 };
        assert!(ms < limit, "{ms} ms");
    }

    fn rail(wave: Waveform, vpp: f64, offset: f64, freq: f64) -> Kind {
        Kind::Rail { wave, vpp, offset, freq, duty: 0.5, phase_deg: 0.0 }
    }

    #[test]
    fn dc_rail_powers_led_and_resistor() {
        // +5 V rail -> 330 Ω -> red LED -> ground: ~ (5 - 2) / 330 ≈ 9 mA, out of the rail pin.
        let c = ckt(&[(rail(Waveform::Dc, 0.0, 5.0, 0.0), &["vcc"]), (res(330.0), &["vcc", "a"]), (Kind::Led { vf: 2.0, color: 0xff0000 }, &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 10);
        assert!((s.pin_voltage(0, 0) - 5.0).abs() < 1e-9);
        let i = s.pin_current(1, 0);
        assert!(i > 5e-3 && i < 12e-3, "{i}");
        assert!((s.pin_current(0, 0) + i).abs() < 1e-9, "rail delivers the load current: {}", s.pin_current(0, 0));
        assert!((s.pin_current(2, 0) - i).abs() < 1e-6 * i);
        assert!(implicit_ground(&c.components[0].kind));
    }

    #[test]
    fn sine_rail_into_rc() {
        // 1 kHz, 10 Vpp sine rail into an RC low-pass at fc = 1 kHz: output amplitude 5/√2.
        let c = ckt(&[(rail(Waveform::Sine, 10.0, 0.0, 1000.0), &["in"]), (res(1e3), &["in", "out"]), (Kind::Capacitor { farads: 1.0 / (std::f64::consts::TAU * 1e6) }, &["out", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 500); // 5 periods to settle
        let (mut vin, mut vout) = (0.0f64, 0.0f64);
        for _ in 0..200 {
            s.step(1e-5).unwrap();
            vin = vin.max(s.pin_voltage(0, 0).abs());
            vout = vout.max(s.pin_voltage(2, 0).abs());
            assert!((s.pin_current(0, 0) + s.pin_current(1, 0)).abs() < 1e-9, "rail current = resistor current");
        }
        assert!((vin - 5.0).abs() < 0.01, "{vin}");
        assert!((vout - 5.0 / 2f64.sqrt()).abs() < 0.05, "{vout}");
    }

    /// 200 components: sine source, 66 stages of series R and shunt C (+ shunt diode when `diodes`), ground.
    fn ladder(diodes: bool) -> Circuit {
        let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        let names: Vec<String> = (0..=66).map(|i| format!("n{i}")).collect();
        let mut parts: Vec<(Kind, Vec<&str>)> = vec![(sine, vec!["n0", "0"]), (Kind::Ground, vec!["0"])];
        for i in 0..66 {
            parts.push((res(100.0), vec![&names[i], &names[i + 1]]));
            parts.push((Kind::Capacitor { farads: 1e-7 }, vec![&names[i + 1], "0"]));
            parts.push(if diodes { (Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, vec![&names[i + 1], "0"]) } else { (res(1e4), vec![&names[i + 1], "0"]) });
        }
        let parts: Vec<(Kind, &[&str])> = parts.iter().map(|(k, n)| (k.clone(), n.as_slice())).collect();
        ckt(&parts)
    }

    /// Sim throughput: `cargo test --release -p stormsheet-sim bench -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn bench_steps_per_second() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");
        let mut cases: Vec<(String, Circuit)> = std::fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().path())
            .filter(|p| p.extension().is_some_and(|x| x == "json"))
            .map(|p| (p.file_stem().unwrap().to_string_lossy().into_owned(), serde_json::from_str(&std::fs::read_to_string(&p).unwrap()).unwrap()))
            .collect();
        cases.sort_by(|a, b| a.0.cmp(&b.0));
        cases.push(("synthetic_200_linear".into(), ladder(false)));
        cases.push(("synthetic_200_diodes".into(), ladder(true)));
        for (name, c) in &cases {
            let mut s = Simulator::new(c).unwrap();
            let t0 = std::time::Instant::now();
            let mut n = 0;
            while t0.elapsed().as_secs_f64() < 0.5 {
                s.step(1e-5).unwrap();
                n += 1;
            }
            let rate = n as f64 / t0.elapsed().as_secs_f64();
            let per = s.stats.map(|k| k as f64 / n as f64);
            println!("bench {name:<24} {:>4} comps  {rate:>10.0} steps/s (dt 10 µs)  per call: {:.2} steps {:.2} rejected {:.2} LU", c.components.len(), per[0], per[1], per[2]);
        }
    }

    #[test]
    fn opening_a_contact_on_a_coil_arcs() {
        // 12 V → contact → 20 Ω → 0.1 H, no flyback diode. Opening the contact at 0.6 A would give
        // L·i/h = 6 kV for one step: the contact arcs at ~600 V instead, the 18 mJ burn off in ~0.1 ms,
        // then everything is quiet (no trapezoidal ringing left on the open coil).
        for relay in [false, true] {
            let c = |on: bool| {
                let contact = if relay { (Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, &["c", "0", "a", "m"][..]) } else { (Kind::Switch { closed: on }, &["a", "m"][..]) };
                ckt(&[(dc(12.0), &["a", "0"]), contact, (res(20.0), &["m", "l"]), (Kind::Inductor { henries: 0.1 }, &["l", "0"]), (dc(if on { 5.0 } else { 0.0 }), &["c", "0"]), (Kind::Ground, &["0"])])
            };
            let mut s = Simulator::new(&c(true)).unwrap();
            run(&mut s, 1e-5, 3000); // 6 L/R
            assert!((s.pin_current(3, 0) - 0.6).abs() < 0.01, "relay {relay}: {}", s.pin_current(3, 0));
            s.update_params(&c(false));
            let mut vmin = 0.0f64;
            for k in 0..300 {
                s.step(1e-5).unwrap();
                let v = s.pin_voltage(2, 0);
                vmin = vmin.min(v);
                assert!(k < 100 || v.abs() < 0.1, "relay {relay}: {v} V at step {k}");
            }
            assert!((-800.0..-400.0).contains(&vmin), "relay {relay}: arc at {vmin} V");
            assert!(s.pin_current(3, 0).abs() < 1e-6, "relay {relay}: {}", s.pin_current(3, 0));
        }
    }

    /// Random mixes of the examples with an isolated transformer secondary (bridge, diode or none;
    /// relay or switch; motor, coil or resistor; with or without flyback diode, smoothing capacitor,
    /// ground), contacts toggling: 0.2 s each without a solver error. A failure names its case.
    #[test]
    fn fuzz_isolated_secondaries_with_contacts() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");
        let mut paths: Vec<_> = std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().path()).filter(|p| p.extension().is_some_and(|x| x == "json")).collect();
        paths.sort();
        let examples: Vec<Circuit> = paths.iter().map(|p| serde_json::from_str(&std::fs::read_to_string(p).unwrap()).unwrap()).collect();
        let mut seed = 0x2545_F491_4F6C_DD1Du64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        for case in 0..12 {
            let mut pick = |n: usize| (rnd() * n as f64) as usize;
            let (rect, relay, fly, gnd, cap, coil_diode, prim_gnd) = ([0, 0, 1, 2][pick(4)], pick(2) == 0, pick(2) == 0, pick(4) == 0, pick(3) == 0, pick(4) != 0, pick(3) == 0);
            let load = [motor(0.0), Kind::Inductor { henries: [1e-3, 0.1, 1.0][pick(3)] }, res(10.0)][pick(3)].clone();
            let (vpp, ratio, fsq, every) = ([5.0, 12.0, 30.0][pick(3)], [0.1, 0.5, 2.0][pick(3)], [10.0, 100.0, 1000.0][pick(3)], [500, 1700, 5000][pick(3)]);
            let (pos, neg) = if rect == 2 { ("s1", "s2") } else { ("pos", if rect == 0 { "neg" } else { "s2" }) };
            let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
            let mut parts: Vec<(Kind, Vec<&str>)> = vec![
                (sine, vec!["p1", if prim_gnd { "0" } else { "p2" }]),
                (Kind::Transformer { lp: 0.1, ratio }, vec!["p1", if prim_gnd { "0" } else { "p2" }, "s1", "s2"]),
                (load.clone(), vec!["mp", neg]),
                (Kind::Ground, vec!["0"]),
            ];
            match rect {
                0 => parts.push((Kind::Bridge, vec!["s2", "s1", "pos", "neg"])),
                1 => parts.push((Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, vec!["s1", "pos"])),
                _ => {}
            }
            if relay {
                parts.push((Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, vec!["v5", "col", pos, "mp"]));
                parts.push((rail(Waveform::Square, 10.0, 0.0, fsq), vec!["sq"]));
                parts.push((rail(Waveform::Dc, 0.0, 5.0, 0.0), vec!["v5"]));
                parts.push((res(1e3), vec!["sq", "b"]));
                parts.push((Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, vec!["col", "b", "0"]));
                if coil_diode {
                    parts.push((Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, vec!["col", "v5"]));
                }
            } else {
                parts.push((Kind::Switch { closed: true }, vec![pos, "mp"]));
            }
            if fly {
                parts.push((Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, vec![neg, "mp"]));
            }
            if cap {
                parts.push((Kind::Electrolytic { farads: 1e-4, esr: 0.0 }, vec![pos, neg]));
            }
            if gnd {
                parts.push((Kind::Ground, vec![neg]));
            }
            let parts: Vec<(Kind, &[&str])> = parts.iter().map(|(k, n)| (k.clone(), n.as_slice())).collect();
            let (e1, e2) = (pick(examples.len()), pick(examples.len()));
            let tag = format!("case {case}: examples {:?}+{:?}, rect {rect} relay {relay} fly {fly} gnd {gnd} cap {cap} coil diode {coil_diode} primary grounded {prim_gnd}, {load:?}, {vpp} Vpp ×{ratio}, square {fsq} Hz, toggles every {every}", paths[e1].file_stem().unwrap(), paths[e2].file_stem().unwrap());
            let mut c = stacked(&[examples[e1].clone(), examples[e2].clone(), ckt(&parts)]);
            let mut s = Simulator::new(&c).unwrap_or_else(|e| panic!("{tag}: {e:?}"));
            for k in 1..=20_000 {
                if k % every == 0 {
                    for comp in &mut c.components {
                        match &mut comp.kind {
                            Kind::Switch { closed: b } | Kind::PushButton { pressed: b } | Kind::SwitchSpdt { to_b: b } => *b = !*b,
                            _ => {}
                        }
                    }
                    s.update_params(&c);
                }
                s.step(1e-5).unwrap_or_else(|e| panic!("{tag}: {e:?} at {} s", s.time()));
            }
            for (ci, k) in c.components.iter().enumerate() {
                for pi in 0..k.pins().len() {
                    assert!(s.pin_voltage(ci, pi).is_finite() && s.pin_current(ci, pi).is_finite(), "{tag}: non-finite at {ci}.{pi}");
                }
            }
        }
    }

    #[test]
    fn rail_without_ground_does_not_diverge() {
        // No ground: the rail pin is the implicit reference; it must stay finite, not blow up.
        let c = ckt(&[(rail(Waveform::Dc, 0.0, 5.0, 0.0), &["a"]), (res(1e3), &["a", "b"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 3);
        assert!(s.pin_current(0, 0).abs() < 1e-6, "{}", s.pin_current(0, 0));
    }
}

/// The user's circuit: sine → transformer → bridge → relay contact → motor, its secondary isolated
/// (no ground) unless `gnd`; the relay coil switched by an NPN from a ±5 V square at `fsq`.
#[cfg(test)]
mod user_repro {
    use super::*;
    use circuit::Circuit;

    fn build(fly: bool, gnd: bool, fsq: f64) -> Circuit {
        let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        let sq = Kind::Rail { wave: Waveform::Square, vpp: 10.0, offset: 0.0, freq: fsq, duty: 0.5, phase_deg: 0.0 };
        let v5 = Kind::Rail { wave: Waveform::Dc, vpp: 0.0, offset: 5.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 };
        tests::ckt(&[
            (sine, &["p1", "p2"]),
            (Kind::Transformer { lp: 0.1, ratio: 0.5 }, &["p1", "p2", "s1", "s2"]),
            (Kind::Bridge, &["s2", "s1", "pos", "neg"]),
            (Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, &["v5", "col", "pos", "mp"]),
            (Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, &["col", "v5"]),
            (Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 }, &["mp", "neg"]),
            (Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, &["neg", if fly { "mp" } else { "nc" }]),
            (sq, &["sq"]),
            (v5, &["v5"]),
            (Kind::Resistor { ohms: 1e3 }, &["sq", "b"]),
            (Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, &["col", "b", "0"]),
            (Kind::Ground, &["0"]),
            (Kind::Ground, &[if gnd { "neg" } else { "0" }]),
        ])
    }

    #[test]
    fn user_relay_bridge_motor() {
        for fsq in [1000.0, 10.0] {
            for (fly, gnd) in [(false, false), (true, false), (false, true), (true, true)] {
                let c = build(fly, gnd, fsq);
                let mut s = Simulator::new(&c).unwrap();
                let (mut toggles, mut gain_on, mut gain_off) = (0, 0.0, 0.0);
                for _ in 0..50_000 {
                    let (q, w) = (s.state(3), s.state(5));
                    s.step(1e-5).unwrap_or_else(|e| panic!("fsq {fsq} fly {fly} gnd {gnd}: {e:?} at {} s", s.time()));
                    *(if q == 1.0 { &mut gain_on } else { &mut gain_off }) += s.state(5) - w;
                    toggles += usize::from(s.state(3) != q);
                    for (ci, k) in c.components.iter().enumerate() {
                        for pi in 0..k.pins().len() {
                            let v = s.pin_voltage(ci, pi);
                            assert!(v.abs() < 20.0, "fsq {fsq} fly {fly} gnd {gnd}: {v} V at {ci}.{pi}, {} s", s.time());
                        }
                    }
                }
                let tag = format!("fsq {fsq} fly {fly} gnd {gnd}");
                assert!((s.time() - 0.5).abs() < 1e-9, "{tag}");
                assert!((toggles as f64 - fsq).abs() <= 2.0, "{tag}: the relay follows the square ({toggles} toggles in 0.5 s)");
                assert!(gain_on > 30.0 && gain_off.abs() < 0.01 * gain_on, "{tag}: the motor speeds up only while the relay is on ({gain_on} vs {gain_off} rad/s)");
            }
        }
    }

    #[test]
    #[ignore]
    fn dbg_urbm() {
        let c = build(false, false, 1000.0);
        let mut s = Simulator::new(&c).unwrap();
        while s.time() < 1.52e-3 {
            s.step(1e-5).unwrap();
            if s.time() > 1.47e-3 {
                println!("t {:.9e} q {} i_motor {:.6} v_mp {:.4} v_pos {:.4} v_neg {:.4} v_col {:.4} stats {:?}", s.time(), s.state(3), s.pin_current(5, 0), s.pin_voltage(3, 3), s.pin_voltage(2, 2), s.pin_voltage(2, 3), s.pin_voltage(3, 1), s.stats);
            }
        }
    }

    /// The same chain with no ground at all and a plain load.
    #[test]
    fn transformer_bridge_load_without_ground() {
        let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        for l in [Kind::Resistor { ohms: 2.0 }, Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 }, Kind::Inductor { henries: 1e-3 }] {
            let c = tests::ckt(&[(sine.clone(), &["p1", "p2"]), (Kind::Transformer { lp: 0.1, ratio: 0.5 }, &["p1", "p2", "s1", "s2"]), (Kind::Bridge, &["s2", "s1", "pos", "neg"]), (l.clone(), &["pos", "neg"])]);
            let mut s = Simulator::new(&c).unwrap();
            for _ in 0..20_000 {
                s.step(1e-5).unwrap_or_else(|e| panic!("{l:?}: {e:?} at {} s", s.time()));
            }
            let vout = s.pin_voltage(3, 0) - s.pin_voltage(3, 1);
            assert!(vout > -2.0 && vout < 2.5, "{l:?}: output {vout}");
        }
    }
}

/// Round 7: SPICE-parameter models against analytic results, and the new single-phase parts.
#[cfg(test)]
mod round7 {
    use super::*;
    use circuit::ConnStyle;
    use library::{parse_spice_models, parts};
    use tests::ckt;

    fn dc(v: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: v, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
    }
    fn sine(rms: f64, freq: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0 * rms * std::f64::consts::SQRT_2, offset: 0.0, freq, duty: 0.5, phase_deg: 0.0 }
    }
    fn res(r: f64) -> Kind {
        Kind::Resistor { ohms: r }
    }
    fn part(name: &str) -> Kind {
        parts().iter().find(|p| p.name == name).unwrap_or_else(|| panic!("{name}")).kind.clone()
    }
    fn run(s: &mut Simulator, dt: f64, n: usize) {
        for _ in 0..n {
            s.step(dt).unwrap();
        }
    }
    fn sums_to_zero(s: &Simulator, c: &Circuit) {
        for (i, comp) in c.components.iter().enumerate() {
            let sum: f64 = (0..comp.kind.pin_offsets().len()).map(|p| s.pin_current(i, p)).sum();
            let big = (0..comp.kind.pin_offsets().len()).map(|p| s.pin_current(i, p).abs()).fold(1e-3, f64::max);
            assert!(sum.abs() < 1e-9 * big, "{:?}: pin currents sum to {sum}", comp.kind);
        }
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

    #[test]
    fn bridge_ripple_matches_i_over_2fc() {
        // 12 V~ 50 Hz → bridge → 2200 µF ‖ 100 Ω: ripple ΔV ≈ I/(2fC), a little less because the
        // capacitor recharges for part of each half period (conduction angle ~0.3 rad here, ~10 %).
        let (f, cap, r) = (50.0, 2200e-6, 100.0);
        let c = ckt(&[(sine(12.0, f), &["a", "b"]), (Kind::Bridge, &["a", "b", "p", "0"]), (Kind::Electrolytic { farads: cap, esr: 0.0 }, &["p", "0"]), (res(r), &["p", "0"]), (Kind::Ground, &["0"])]);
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
    fn mains_preset_into_100w_lamp() {
        let mains = Kind::catalog().into_iter().find(|k| k.name() == "AC Mains").unwrap();
        let c = ckt(&[(mains, &["l", "0"]), (Kind::Lamp { ohms: 529.0, watts: 100.0 }, &["l", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        let mut e = 0.0;
        for _ in 0..1000 {
            s.step(2e-5).unwrap();
            e += s.pin_voltage(1, 0) * s.pin_current(1, 0) * 2e-5;
        }
        assert!((e / 0.02 - 100.0).abs() < 0.5, "{} W", e / 0.02);
    }

    #[test]
    fn dpdt_relay_switches_both_sets_and_latches() {
        let rly = |latching| Kind::RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching };
        let build = |k: Kind, vcoil: f64| {
            let mut parts: Vec<(Kind, &[&str])> = vec![(dc(vcoil), &["c", "0"]), (dc(10.0), &["s1", "0"]), (dc(5.0), &["s2", "0"]), (k, &["c", "0", "s1", "no1", "nc1", "s2", "no2", "nc2"])];
            for n in [&["no1", "0"], &["nc1", "0"], &["no2", "0"], &["nc2", "0"]] {
                parts.push((res(1e3), n));
            }
            parts.push((Kind::Ground, &["0"]));
            ckt(&parts)
        };
        let v = |s: &Simulator| [4, 5, 6, 7].map(|i| (s.pin_voltage(i, 0) * 100.0).round() / 100.0);
        let s = Simulator::new(&build(rly(false), 0.0)).unwrap();
        assert_eq!((v(&s), s.state(3)), ([0.0, 10.0, 0.0, 5.0], 0.0));
        let c = build(rly(false), 5.0);
        let s = Simulator::new(&c).unwrap();
        assert_eq!((v(&s), s.state(3)), ([10.0, 0.0, 5.0, 0.0], 1.0));
        sums_to_zero(&s, &c);
        // Latching: +5 V sets, 0 V holds, −5 V resets, 0 V holds.
        let c = build(rly(true), 5.0);
        let mut s = Simulator::new(&c).unwrap();
        for (vc, want) in [(5.0, 1.0), (0.0, 1.0), (-5.0, 0.0), (0.0, 0.0), (5.0, 1.0)] {
            let mut c2 = c.clone();
            c2.components[0].kind = dc(vc);
            s.update_params(&c2);
            run(&mut s, 1e-4, 5);
            assert_eq!(s.state(3), want, "coil {vc} V");
            assert_eq!(v(&s)[0], if want == 1.0 { 10.0 } else { 0.0 });
        }
    }

    #[test]
    fn center_tap_full_wave_rectifier() {
        // 230 V~ → 2 × 11.5 V, CT grounded, two diodes: full-wave output, halves in phase.
        let ct = Kind::CenterTapTransformer { lp: 10.0, ratio: 0.05 };
        let d = || part("1N4007");
        let c = ckt(&[(sine(230.0, 50.0), &["l", "n"]), (ct, &["l", "n", "s1", "0", "s2"]), (d(), &["s1", "p"]), (d(), &["s2", "p"]), (res(100.0), &["p", "0"]), (Kind::Ground, &["0"])]);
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
    fn varistor_iv_curve() {
        let v_at = |amps: f64| {
            let c = ckt(&[(Kind::CurrentSource { amps }, &["a", "0"]), (part("S14K275"), &["a", "0"]), (Kind::Ground, &["0"])]);
            Simulator::new(&c).unwrap().pin_voltage(1, 0)
        };
        // Within Newton's reltol (1e-4 of the node voltage).
        let close = |v: f64, want: f64| (v - want).abs() < 1e-4 * want.abs();
        assert!(close(v_at(1e-3), 430.0), "{}", v_at(1e-3));
        assert!(close(v_at(-1e-3), -430.0), "symmetric");
        // 10 A: α = 30 ⇒ V = 430·(1 + ln(1e4)/30).
        assert!(close(v_at(10.0), 430.0 * (1.0 + 1e4f64.ln() / 30.0)), "{}", v_at(10.0));
        // At mains peak (325 V) it leaks only microamps.
        let c = ckt(&[(dc(325.0), &["a", "0"]), (part("S14K275"), &["a", "0"]), (Kind::Ground, &["0"])]);
        assert!(Simulator::new(&c).unwrap().pin_current(1, 0) < 1e-5);
    }

    /// Classic lamp dimmer on 230 V~: lamp → triac BT136, R to the 100 nF timing capacitor, DB3 diac
    /// into the gate. Stepped like the app (400 µs at 50 Hz).
    fn dimmer(r: f64) -> (usize, usize, f64, f64, f64) {
        let c = ckt(&[
            (sine(230.0, 50.0), &["l", "0"]),
            (Kind::Lamp { ohms: 529.0, watts: 100.0 }, &["l", "mt2"]),
            (part("BT136"), &["mt2", "0", "g"]),
            (res(r), &["mt2", "c"]),
            (Kind::Capacitor { farads: 100e-9 }, &["c", "0"]),
            (part("DB3"), &["c", "g"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 4e-4, 250); // 0.1 s
        let (mut fires, mut diac, mut e, mut imin, mut imax) = (0, 0, 0.0, 0.0f64, 0.0f64);
        let (mut q, mut qd) = (s.state(2), s.state(5));
        for _ in 0..500 {
            s.step(4e-4).unwrap(); // 0.2 s = 10 periods
            let i = s.pin_current(1, 0);
            (e, imin, imax) = (e + i * i * 529.0 * 4e-4, imin.min(i), imax.max(i));
            fires += usize::from(s.state(2) == 1.0 && q == 0.0);
            diac += usize::from(s.state(5) == 1.0 && qd == 0.0);
            (q, qd) = (s.state(2), s.state(5));
            sums_to_zero(&s, &c);
        }
        (fires, diac, e / 0.2, imin, imax)
    }

    #[test]
    fn triac_diac_dimmer() {
        let (fires, _, p_mid, imin, imax) = dimmer(100e3);
        assert!((19..=21).contains(&fires), "triac fires once per half period: {fires}");
        assert!(imin < -0.2 && imax > 0.2, "both half-waves: {imin}..{imax}");
        let (p_bright, p_dim) = (dimmer(47e3).2, dimmer(220e3).2);
        println!("dimmer lamp power: 47k {p_bright:.1} W, 100k {p_mid:.1} W, 220k {p_dim:.1} W; {fires} firings in 10 periods");
        assert!(p_bright > p_mid && p_mid > p_dim && p_dim > 1.0 && p_bright < 100.0, "{p_bright} > {p_mid} > {p_dim} W");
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

    fn univ() -> Kind {
        Kind::UniversalMotor { ohms: 8.0, henries: 0.05, k: 0.02, inertia: 1e-4, load: 0.2 }
    }

    #[test]
    fn universal_motor_on_dc_and_ac() {
        // DC steady state: k·i² = load + B·ω and V = (R + k·ω)·i.
        let c = ckt(&[(dc(230.0), &["a", "0"]), (univ(), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 2e-3, 5000); // 10 s, mechanical time constant ~1 s
        let (mut i, mut w) = (3.0, 3000.0);
        for _ in 0..100 {
            i = ((0.2 + MOTOR_B * w) / 0.02f64).sqrt();
            w = (230.0 / i - 8.0) / 0.02;
        }
        assert!((s.state(1) - w).abs() < 1e-3 * w && (s.pin_current(1, 0) - i).abs() < 1e-3 * i, "{} rad/s {} A, want {w} {i}", s.state(1), s.pin_current(1, 0));
        // On 230 V~ it turns the same way, slower (the winding's reactance), and never backwards.
        let c = ckt(&[(sine(230.0, 50.0), &["a", "0"]), (univ(), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        for _ in 0..25_000 {
            s.step(4e-4).unwrap();
            assert!(s.state(1) >= 0.0);
        }
        assert!(s.state(1) > 0.5 * w && s.state(1) < w, "{} vs DC {w}", s.state(1));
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
    fn connector_pins_stay_separate() {
        let conn = |pins| Kind::Connector { pins, style: ConnStyle::Sil };
        let c = ckt(&[(dc(10.0), &["a", "0"]), (conn(2), &["a", "b"]), (res(1e3), &["b", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 0) - 10.0).abs() < 1e-9 && s.pin_voltage(1, 1).abs() < 1e-9);
        assert!((0..2).all(|p| s.pin_current(1, p) == 0.0));
        // 12 ways, all floating: simulates.
        let names: Vec<String> = (0..12).map(|i| format!("n{i}")).collect();
        let names: Vec<&str> = names.iter().map(String::as_str).collect();
        let c = ckt(&[(conn(12), &names), (dc(5.0), &["n0", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(0, 0) - 5.0).abs() < 1e-9 && s.pin_voltage(0, 11).abs() < 1e-6);
    }

    #[test]
    fn every_part_simulates_in_a_test_jig() {
        // Each bank part across a 5 V source through 1 kΩ, its other pins grounded: no solver error.
        for p in parts() {
            let n = p.kind.pin_offsets().len();
            let mut nets: Vec<&str> = vec!["a"; 1];
            nets.extend(std::iter::repeat_n("0", n - 1));
            let c = ckt(&[(dc(5.0), &["v", "0"]), (res(1e3), &["v", "a"]), (p.kind.clone(), &nets), (Kind::Ground, &["0"])]);
            let mut s = Simulator::new(&c).unwrap_or_else(|e| panic!("{}: {e:?}", p.name));
            s.step(1e-4).unwrap_or_else(|e| panic!("{}: {e:?}", p.name));
            assert!(s.pin_voltage(2, 0).is_finite(), "{}", p.name);
        }
    }
}

/// Accuracy against closed-form results ("des mesures et des simulations justes"). Each test states
/// its tolerance, and most run at several caller step sizes `dt` like the UI speeds do: the
/// internal step control must make the result independent of them.
#[cfg(test)]
mod accuracy {
    use super::*;
    use library::parts;
    use std::f64::consts::{LN_2, PI, TAU};
    use tests::ckt;

    fn dc(v: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: v, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
    }
    fn sine(vpk: f64, freq: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0 * vpk, offset: 0.0, freq, duty: 0.5, phase_deg: 0.0 }
    }
    fn res(r: f64) -> Kind {
        Kind::Resistor { ohms: r }
    }
    fn cap(f: f64) -> Kind {
        Kind::Capacitor { farads: f }
    }
    fn part(name: &str) -> Kind {
        parts().iter().find(|p| p.name == name).unwrap_or_else(|| panic!("{name}")).kind.clone()
    }
    /// Calls of `dt` up to time `t`, the last one shortened to land on it.
    fn run_to(s: &mut Simulator, t: f64, dt: f64) {
        while s.time() < t * (1.0 - 1e-12) {
            s.step(dt.min(t - s.time())).unwrap();
        }
    }
    fn close(x: f64, want: f64, tol: f64) -> bool {
        (x - want).abs() <= tol * want.abs()
    }
    /// Samples (time, value) every `dt` over `n` calls.
    fn sample(s: &mut Simulator, dt: f64, n: usize, f: impl Fn(&Simulator) -> f64) -> Vec<(f64, f64)> {
        (0..n).map(|_| { s.step(dt).unwrap(); (s.time(), f(s)) }).collect()
    }
    /// Amplitude of the `freq` component of uniform samples covering whole periods.
    fn amplitude(v: &[(f64, f64)], freq: f64) -> f64 {
        let (a, b) = v.iter().fold((0.0, 0.0), |(a, b), &(t, x)| (a + x * (TAU * freq * t).sin(), b + x * (TAU * freq * t).cos()));
        2.0 * a.hypot(b) / v.len() as f64
    }
    /// x(t) of x' = A·x + b from x0, for a 2×2 A with real distinct eigenvalues (Sylvester's formula:
    /// e^(At) and A⁻¹(e^(At) − I) are both c0·I + c1·A).
    fn lin2(a: [[f64; 2]; 2], b: [f64; 2], x0: [f64; 2], t: f64) -> [f64; 2] {
        let (tr, det) = (a[0][0] + a[1][1], a[0][0] * a[1][1] - a[0][1] * a[1][0]);
        let disc = (tr * tr / 4.0 - det).sqrt();
        let (l1, l2) = (tr / 2.0 + disc, tr / 2.0 - disc);
        let coef = |f: &dyn Fn(f64) -> f64| ((l1 * f(l2) - l2 * f(l1)) / (l1 - l2), (f(l1) - f(l2)) / (l1 - l2));
        let (e0, e1) = coef(&|l| (l * t).exp());
        let (g0, g1) = coef(&|l| ((l * t).exp() - 1.0) / l);
        let mul = |c0: f64, c1: f64, x: [f64; 2]| [c0 * x[0] + c1 * (a[0][0] * x[0] + a[0][1] * x[1]), c0 * x[1] + c1 * (a[1][0] * x[0] + a[1][1] * x[1])];
        let (p, q) = (mul(e0, e1, x0), mul(g0, g1, b));
        [p[0] + q[0], p[1] + q[1]]
    }
    /// Root of `f` in [lo, hi] (f changes sign there).
    fn bisect(mut lo: f64, mut hi: f64, f: impl Fn(f64) -> f64) -> f64 {
        let up = f(hi) > f(lo);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if (f(mid) > 0.0) == up { hi = mid } else { lo = mid }
        }
        0.5 * (lo + hi)
    }

    #[test]
    fn rc_charge_does_not_depend_on_the_step() {
        // 1 V → 1 kΩ → 1 µF, τ = 1 ms: v(τ) = 1 − 1/e within 0.5 %, at τ/2, τ/10 and τ/100 per call,
        // and the three within 1 % of each other.
        let c = ckt(&[(dc(1.0), &["a", "0"]), (res(1e3), &["a", "b"]), (cap(1e-6), &["b", "0"]), (Kind::Ground, &["0"])]);
        let (tau, want) = (1e-3, 1.0 - (-1.0f64).exp());
        let mut got = vec![];
        for div in [2.0, 10.0, 100.0] {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, tau, tau / div);
            got.push(s.pin_voltage(2, 0));
        }
        println!("RC v(τ) at τ/2, τ/10, τ/100: {got:?}, exact {want}");
        assert!(got.iter().all(|&v| close(v, want, 0.005)), "{got:?} vs {want}");
        let (lo, hi) = got.iter().fold((f64::MAX, f64::MIN), |(l, h), &v| (l.min(v), h.max(v)));
        assert!(hi - lo < 0.01 * want, "{got:?}");
        // A single call of 5τ (far beyond the time constant) still lands on 1 − e⁻⁵.
        let mut s = Simulator::new(&c).unwrap();
        s.step(5.0 * tau).unwrap();
        assert!(close(s.pin_voltage(2, 0), 1.0 - (-5.0f64).exp(), 0.005), "{}", s.pin_voltage(2, 0));
    }

    #[test]
    fn rl_rise_does_not_depend_on_the_step() {
        // 1 V → 100 Ω → 0.1 H, τ = 1 ms: i(τ) = 10 mA·(1 − 1/e) within 0.5 %.
        let c = ckt(&[(dc(1.0), &["a", "0"]), (res(100.0), &["a", "b"]), (Kind::Inductor { henries: 0.1 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let (tau, want) = (1e-3, 0.01 * (1.0 - (-1.0f64).exp()));
        for div in [2.0, 10.0, 100.0] {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, tau, tau / div);
            let i = s.pin_current(2, 0);
            assert!(close(i, want, 0.005), "τ/{div}: i(τ) = {i}, want {want}");
        }
    }

    #[test]
    fn rlc_step_response_overshoot_and_damped_frequency() {
        // 1 V step into 20 Ω + 10 mH + 1 µF: ω0 = 10⁴ rad/s, α = R/2L = 1000 /s (ζ = 0.1).
        let (r, l, cf): (f64, f64, f64) = (20.0, 1e-2, 1e-6);
        let (a, w0) = (r / (2.0 * l), 1.0 / (l * cf).sqrt());
        let wd = (w0 * w0 - a * a).sqrt();
        let exact = |t: f64| 1.0 - (-a * t).exp() * ((wd * t).cos() + a / wd * (wd * t).sin());
        let c = ckt(&[(dc(1.0), &["a", "0"]), (res(r), &["a", "b"]), (Kind::Inductor { henries: l }, &["b", "m"]), (cap(cf), &["m", "0"]), (Kind::Ground, &["0"])]);
        let period = TAU / wd;
        // At every call, even 4 per period, the capacitor voltage is within 0.5 % of the step.
        for div in [4.0, 20.0, 200.0] {
            let mut s = Simulator::new(&c).unwrap();
            let worst = sample(&mut s, period / div, 5 * div as usize, |s| s.pin_voltage(3, 0)).iter().map(|&(t, v)| (v - exact(t)).abs()).fold(0.0, f64::max);
            assert!(worst < 0.005, "T/{div}: worst deviation {worst} V");
        }
        // Overshoot e^(−απ/ωd) at t = π/ωd, damped frequency from the crossings of 1 V: within 0.5 %.
        let mut s = Simulator::new(&c).unwrap();
        let v = sample(&mut s, period / 1000.0, 10_000, |s| s.pin_voltage(3, 0) - 1.0);
        let &(tp, peak) = v.iter().take(1000).max_by(|x, y| x.1.total_cmp(&y.1)).unwrap();
        let cross: Vec<f64> = v.windows(2).filter(|w| w[0].1 * w[1].1 < 0.0).map(|w| w[0].0 - w[0].1 * (w[1].0 - w[0].0) / (w[1].1 - w[0].1)).collect();
        let fd = (cross.len() - 1) as f64 / (2.0 * (cross[cross.len() - 1] - cross[0]));
        let os = (-a * PI / wd).exp();
        println!("RLC overshoot {peak} vs {os}, peak at {tp} vs {}, fd {fd} vs {}", PI / wd, wd / TAU);
        assert!(close(peak, os, 0.005) && close(tp, PI / wd, 0.005) && close(fd, wd / TAU, 0.005));
    }

    #[test]
    fn lc_resonance_and_energy_over_1000_periods() {
        // 1 V step into 1 mH + 1 µF: v = 1 − cos ω0t, f0 = 5.03 kHz within 0.5 %. Lossless: the energy
        // ½C(v − 1)² + ½Li² = ½C must neither grow (trapezoidal pumping) nor decay over 1000 periods.
        let (l, cf): (f64, f64) = (1e-3, 1e-6);
        let f0 = 1.0 / (TAU * (l * cf).sqrt());
        let c = ckt(&[(dc(1.0), &["a", "0"]), (Kind::Inductor { henries: l }, &["a", "b"]), (cap(cf), &["b", "0"]), (Kind::Ground, &["0"])]);
        let e0 = 0.5 * cf;
        for div in [10.0, 50.0] {
            let mut s = Simulator::new(&c).unwrap();
            let (mut prev, mut up, mut emin, mut emax) = (-1.0, vec![], f64::MAX, 0.0f64);
            for _ in 0..1000 * div as usize {
                s.step(1.0 / (div * f0)).unwrap();
                let x = s.pin_voltage(2, 0) - 1.0;
                if prev < 0.0 && x >= 0.0 {
                    up.push(s.time() - x / (x - prev) / (div * f0));
                }
                prev = x;
                let e = 0.5 * cf * x * x + 0.5 * l * s.pin_current(1, 0).powi(2);
                (emin, emax) = (emin.min(e), emax.max(e));
            }
            let f = (up.len() - 1) as f64 / (up[up.len() - 1] - up[0]);
            println!("LC T/{div}: f {f} vs {f0}, energy {:.6}..{:.6} of ½C", emin / e0, emax / e0);
            assert!(close(f, f0, 0.005), "T/{div}: f {f} vs {f0}");
            assert!(emax < 1.001 * e0 && emin > 0.99 * e0, "T/{div}: energy {emin}..{emax}, want {e0}");
        }
    }

    /// Steady capacitor-input rectifier over one period: output peak and ripple (V), and the
    /// conduction angle per pulse (degrees of the mains cycle while the rectifier current exceeds
    /// the load's, i.e. while C charges), from (t, v_out, i_rectifier) samples.
    fn rect_measure(v: &[(f64, f64, f64)], r: f64, period: f64, pulses: f64) -> [f64; 3] {
        let (lo, hi) = v.iter().fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x.1), h.max(x.1)));
        let on: f64 = v.windows(2).map(|w| {
            let (a, b, dt) = (w[0].2 - w[0].1 / r, w[1].2 - w[1].1 / r, w[1].0 - w[0].0);
            match (a > 0.0, b > 0.0) {
                (true, true) => dt,
                (true, false) => dt * a / (a - b),
                (false, true) => dt * b / (b - a),
                _ => 0.0,
            }
        }).sum();
        [hi, hi - lo, 360.0 * on / (period * pulses)]
    }
    /// SPICE diode current (is, n·VT, rs) at terminal voltage u: w + rs·I(w) = u.
    fn diode_i(u: f64, is: f64, nvt: f64, rs: f64) -> f64 {
        let i = |w: f64| is * ((w / nvt).exp() - 1.0);
        if rs == 0.0 { i(u) } else { i(bisect(u.min(0.0), u.max(0.0), |w| w + rs * i(w) - u)) }
    }
    /// The same rectifier integrated independently of the simulator: RK4 at T/10000 of
    /// C·v' = i(t, v) − v/R from v = 0, measured over period number `periods`.
    fn rect_ref(f: f64, c: f64, r: f64, periods: usize, pulses: f64, i: impl Fn(f64, f64) -> f64) -> [f64; 3] {
        let (n, mut v) = (10_000, 0.0);
        let h = 1.0 / (f * n as f64);
        let dv = |t: f64, v: f64| (i(t, v) - v / r) / c;
        let mut out = vec![];
        for k in 0..periods * n {
            let t = k as f64 * h;
            let k1 = dv(t, v);
            let k2 = dv(t + h / 2.0, v + h / 2.0 * k1);
            let k3 = dv(t + h / 2.0, v + h / 2.0 * k2);
            let k4 = dv(t + h, v + h * k3);
            v += h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            if k + 1 >= (periods - 1) * n {
                out.push((t + h, v, i(t + h, v)));
            }
        }
        rect_measure(&out, r, 1.0 / f, pulses)
    }
    /// The simulator on the same rectifier: UI-like calls of T/50 up to the last period, sampled at T/4000.
    fn rect_sim(c: &Circuit, f: f64, r: f64, periods: usize, pulses: f64, probe: impl Fn(&Simulator) -> (f64, f64)) -> [f64; 3] {
        let mut s = Simulator::new(c).unwrap();
        run_to(&mut s, (periods - 1) as f64 / f, 1.0 / (50.0 * f));
        let mut v = vec![];
        for _ in 0..=4000 {
            let (vo, io) = probe(&s);
            v.push((s.time(), vo, io));
            s.step(1.0 / (4000.0 * f)).unwrap();
        }
        rect_measure(&v, r, 1.0 / f, pulses)
    }
    /// Simulator vs reference: peak within 0.1 %, ripple and conduction angle within 1 %. And the
    /// ripple in closed form, C discharging into R from the peak for the rest of the pulse period:
    /// Vpeak·(1 − e^(−(T/p − t_conduction)/RC)), within 2 % (the textbook Vpeak/(p·f·R·C) is its
    /// first-order expansion over the whole period, 10 % high here).
    fn rect_check(name: &str, sim: [f64; 3], reference: [f64; 3], f: f64, r: f64, c: f64, pulses: f64) {
        let [peak, ripple, angle] = sim;
        let off = 1.0 / (pulses * f) - angle / (360.0 * f);
        let closed = peak * (1.0 - (-off / (r * c)).exp());
        println!("{name}: sim peak {peak:.4} V ripple {ripple:.4} V angle {angle:.2}°, reference {reference:.4?}, closed-form ripple {closed:.4}, textbook {:.4}", peak / (pulses * f * r * c));
        assert!(close(peak, reference[0], 0.001) && close(ripple, reference[1], 0.01) && close(angle, reference[2], 0.01), "{name}: {sim:?} vs {reference:?}");
        assert!(close(ripple, closed, 0.02), "{name}: ripple {ripple} vs {closed}");
    }

    #[test]
    fn diode_drop_of_the_1n4007_model() {
        // 1 A forward: n·VT·ln(1 + 1/IS) + RS·1 A = 0.911 V (part notes: VF 0.91 V at 1 A).
        let Kind::Diode { is, n, rs, .. } = part("1N4007") else { panic!() };
        let c = ckt(&[(Kind::CurrentSource { amps: 1.0 }, &["a", "0"]), (part("1N4007"), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        s.step(1e-3).unwrap();
        let (v, want) = (s.pin_voltage(1, 0), n * VT * (1.0 / is).ln_1p() + rs);
        assert!(close(v, want, 1e-4) && close(v, 0.91, 0.01), "{v} vs {want}");
    }

    #[test]
    fn half_wave_rectifier_with_1n4007() {
        // 12 V peak 50 Hz → 1N4007 → 1000 µF ∥ 470 Ω, period 12.
        let Kind::Diode { is, n, rs, .. } = part("1N4007") else { panic!() };
        let (vpk, f, cf, r) = (12.0, 50.0, 1e-3, 470.0);
        let c = ckt(&[(sine(vpk, f), &["a", "0"]), (part("1N4007"), &["a", "o"]), (cap(cf), &["o", "0"]), (res(r), &["o", "0"]), (Kind::Ground, &["0"])]);
        let sim = rect_sim(&c, f, r, 12, 1.0, |s| (s.pin_voltage(2, 0), s.pin_current(1, 0)));
        let reference = rect_ref(f, cf, r, 12, 1.0, |t, v| diode_i(vpk * (TAU * f * t).sin() - v, is, n * VT, rs));
        rect_check("half wave", sim, reference, f, r, cf, 1.0);
    }

    #[test]
    fn bridge_rectifier() {
        // The bridge part (four silicon junctions IS = 1e-14, n = 1): two conduct in series.
        let (vpk, f, cf, r) = (12.0, 50.0, 1e-3, 470.0);
        let c = ckt(&[(sine(vpk, f), &["a", "b"]), (Kind::Bridge, &["a", "b", "o", "0"]), (cap(cf), &["o", "0"]), (res(r), &["o", "0"]), (Kind::Ground, &["0"])]);
        let sim = rect_sim(&c, f, r, 12, 2.0, |s| (s.pin_voltage(2, 0), -s.pin_current(1, 2)));
        let two = |u: f64| diode_i(u, BJT_IS, 2.0 * VT, 0.0);
        let reference = rect_ref(f, cf, r, 12, 2.0, |t, v| two(vpk * (TAU * f * t).sin() - v) + two(-vpk * (TAU * f * t).sin() - v));
        rect_check("bridge", sim, reference, f, r, cf, 2.0);
    }

    #[test]
    fn center_tap_rectifier_with_1n4007() {
        // 24 V peak primary, 2 × 12 V peak secondary halves, one 1N4007 per half.
        let Kind::Diode { is, n, rs, .. } = part("1N4007") else { panic!() };
        let (vpk, f, cf, r) = (12.0, 50.0, 1e-3, 470.0);
        let c = ckt(&[
            (sine(2.0 * vpk, f), &["p", "0"]),
            (Kind::CenterTapTransformer { lp: 1.0, ratio: 0.5 }, &["p", "0", "s1", "0", "s2"]),
            (part("1N4007"), &["s1", "o"]),
            (part("1N4007"), &["s2", "o"]),
            (cap(cf), &["o", "0"]),
            (res(r), &["o", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        let sim = rect_sim(&c, f, r, 12, 2.0, |s| (s.pin_voltage(4, 0), s.pin_current(2, 0) + s.pin_current(3, 0)));
        let d = |u: f64| diode_i(u, is, n * VT, rs);
        let reference = rect_ref(f, cf, r, 12, 2.0, |t, v| d(vpk * (TAU * f * t).sin() - v) + d(-vpk * (TAU * f * t).sin() - v));
        rect_check("centre tap", sim, reference, f, r, cf, 2.0);
    }

    #[test]
    fn bjt_common_emitter_bias_and_gain() {
        // BC547B (SPICE parameters) biased from a 2.1 V / 8.2 kΩ Thévenin source carrying 5 mV peak at
        // 1 kHz, Rc 4.7 kΩ to 12 V, Re 1 kΩ unbypassed.
        let Kind::Npn { beta, is, vaf, .. } = part("BC547") else { panic!() };
        let (vcc, vth, rth, rc, re, vin) = (12.0, 2.1, 8.2e3, 4.7e3, 1e3, 5e-3);
        let c = ckt(&[
            (dc(vcc), &["vcc", "0"]),
            (Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0 * vin, offset: vth, freq: 1e3, duty: 0.5, phase_deg: 0.0 }, &["in", "0"]),
            (res(rth), &["in", "b"]),
            (res(rc), &["vcc", "c"]),
            (part("BC547"), &["c", "b", "e"]),
            (res(re), &["e", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        // Hand calc, textbook: VBE = 0.65 V, IC = β·(Vth − VBE)/(Rth + (β+1)·Re).
        let ic_book = beta * (vth - 0.65) / (rth + (beta + 1.0) * re);
        // Hand calc with the part's own IS and Early voltage: IC = IS·e^(VBE/VT)·(1 + VCB/VAF), IB = IC/(β·(1 + VCB/VAF)).
        let (mut ic, mut vc, mut vb) = (1e-3, vcc, vth);
        for _ in 0..50 {
            let e = 1.0 + (vc - vb) / vaf;
            let ib = ic / (beta * e);
            vb = vth - rth * ib;
            ic = (vb - VT * (ic / (e * is)).ln()) / re * beta * e / (beta * e + 1.0);
            vc = vcc - rc * ic;
        }
        // Small-signal gain: −β·Rc/(Rth + rπ + (β+1)·Re), rπ = β·VT/IC.
        let gain = -beta * rc / (rth + beta * VT / ic + (beta + 1.0) * re);
        for div in [10.0, 100.0] {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 2e-3, 1e-3 / div);
            let (ics, vcs) = ((vcc - s.pin_voltage(3, 1)) / rc, s.pin_voltage(4, 0));
            let v = sample(&mut s, 1e-3 / div, 10 * div as usize, |s| s.pin_voltage(4, 0));
            let av = -amplitude(&v, 1e3) / vin;
            println!("CE T/{div}: IC {ics:.4e} (book {ic_book:.4e}, model {ic:.4e}), VC {vcs:.4} (model {vc:.4}), gain {av:.4} (hand {gain:.4})");
            assert!(close(ics, ic_book, 0.05) && close(ics, ic, 0.005) && close(vcs, vc, 0.005), "bias {ics} {vcs}");
            assert!(close(av, gain, 0.05), "gain {av} vs {gain}");
        }
    }

    #[test]
    fn opamp_inverting_noninverting_and_integrator() {
        // TL072 (open-loop gain A = 2·10⁵) on ±12 V. Closed-loop gains −Rf/Ri and 1 + Rf/Rg, each
        // divided by 1 + (1 + Rf/Ri)/A, within 0.5 %.
        let Kind::OpAmp5 { gain: a } = part("TL072") else { panic!() };
        let amp = |input: Kind, plus: &'static str, minus_to: &'static str, fb: Kind| {
            ckt(&[
                (dc(12.0), &["vp", "0"]),
                (dc(-12.0), &["vn", "0"]),
                (input, &["in", "0"]),
                (res(1e3), &[minus_to, "m"]),
                (fb, &["m", "out"]),
                (part("TL072"), &[plus, "m", "out", "vp", "vn"]),
                (Kind::Ground, &["0"]),
            ])
        };
        let loop_err = 1.0 + 11.0 / a;
        for (name, c, want) in [("inverting", amp(sine(0.5, 1e3), "0", "in", res(1e4)), 10.0 / loop_err), ("non-inverting", amp(sine(0.5, 1e3), "in", "0", res(1e4)), 11.0 / loop_err)] {
            let mut s = Simulator::new(&c).unwrap();
            let v = sample(&mut s, 1e-5, 1000, |s| s.pin_voltage(5, 2));
            let g = amplitude(&v, 1e3) / 0.5;
            assert!(close(g, want, 0.005), "{name}: {g} vs {want}");
        }
        // Integrator: 0.1 V into 1 kΩ, 1 µF feedback: vout = −0.1·t/RC = −100 V/s·t, ramp checked to
        // 50 ms at calls of 1 ms and 10 ms.
        let c = amp(dc(0.1), "0", "in", cap(1e-6));
        for dt in [1e-3, 1e-2] {
            let mut s = Simulator::new(&c).unwrap();
            for t in [0.01, 0.03, 0.05] {
                run_to(&mut s, t, dt);
                assert!(close(s.pin_voltage(5, 2), -100.0 * t, 0.005), "dt {dt}: v({t}) = {}", s.pin_voltage(5, 2));
            }
        }
    }

    #[test]
    fn timer555_astable_frequency() {
        // Ra 1 kΩ, Rb 10 kΩ, C 10 nF at 5 V: f = 1/(ln 2·(Ra + 2Rb)·C) = 6.87 kHz within 3 %, measured
        // over 200 periods at calls of T/3, T/20 and T/200. Exactly, the model's 10 Ω discharge switch
        // also takes Ra's current: C discharges through Rb + Ra∥10 Ω towards Vd = 5 V·10/(Ra + 10),
        // t_low = (Rb + Ra∥10)·C·ln((2/3·5 − Vd)/(1/3·5 − Vd)) (+0.8 % here, as a real 555's
        // saturated discharge transistor does): within 0.5 %.
        let (ra, rb, cf, rd, vcc) = (1e3, 1e4, 1e-8, 10.0, 5.0);
        let want = 1.0 / (LN_2 * (ra + 2.0 * rb) * cf);
        let vd = vcc * rd / (ra + rd);
        let exact = 1.0 / (LN_2 * (ra + rb) * cf + (rb + ra * rd / (ra + rd)) * cf * ((2.0 * vcc / 3.0 - vd) / (vcc / 3.0 - vd)).ln());
        let c = ckt(&[
            (dc(vcc), &["vcc", "0"]),
            (res(ra), &["vcc", "dis"]),
            (res(rb), &["dis", "thr"]),
            (cap(cf), &["thr", "0"]),
            (Kind::Timer555, &["0", "thr", "out", "vcc", "ctl", "thr", "dis", "vcc"]),
            (Kind::Ground, &["0"]),
        ]);
        for div in [3.0, 20.0, 200.0] {
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 2.0 / want, 1.0 / (div * want));
            let v = sample(&mut s, 1.0 / (div * want), (200.0 * div) as usize, |s| s.pin_voltage(4, 2) - 2.0);
            let up: Vec<f64> = v.windows(2).filter(|w| w[0].1 < 0.0 && w[1].1 >= 0.0).map(|w| w[0].0 - w[0].1 * (w[1].0 - w[0].0) / (w[1].1 - w[0].1)).collect();
            let f = (up.len() - 1) as f64 / (up[up.len() - 1] - up[0]);
            println!("555 T/{div}: {f:.1} Hz vs {want:.1} Hz (model-exact {exact:.1} Hz)");
            assert!(close(f, want, 0.03) && close(f, exact, 0.005), "T/{div}: {f} vs {want}, {exact}");
        }
    }

    #[test]
    fn dc_motor_speed_current_and_time_constant() {
        // 6 V into R 2 Ω, L 1 mH, k 0.01 V·s/rad, J 1e-5 kg·m² (τm = J·R/k² = 0.2 s), viscous B = MOTOR_B.
        let (r, l, k, j, v, b): (f64, f64, f64, f64, f64, f64) = (2.0, 1e-3, 0.01, 1e-5, 6.0, MOTOR_B);
        let c = |load: f64| ckt(&[(dc(v), &["a", "0"]), (Kind::DcMotor { ohms: r, henries: l, k, inertia: j, load }, &["a", "0"]), (Kind::Ground, &["0"])]);
        let tau = j * r / (k * k);
        // Exact start-up, [i, ω]' = A·[i, ω] + [V/L, 0], within 0.5 % at calls of τm/2, τm/20, τm/200.
        let a = [[-r / l, -k / l], [k / j, -b / j]];
        for div in [2.0, 20.0, 200.0] {
            let mut s = Simulator::new(&c(0.0)).unwrap();
            for t in [0.5 * tau, tau, 3.0 * tau] {
                run_to(&mut s, t, tau / div);
                let [i, w] = lin2(a, [v / l, 0.0], [0.0, 0.0], t);
                assert!(close(s.state(1), w, 0.005) && close(s.pin_current(1, 0), i, 0.005), "τ/{div} t {t}: ω {} i {} vs {w} {i}", s.state(1), s.pin_current(1, 0));
            }
        }
        // 63.2 % of the final speed at J·R/k² (+ L/R and the friction: 0.3 % here), within 1 %.
        let mut s = Simulator::new(&c(0.0)).unwrap();
        let w_end = k * v / (k * k + r * b);
        let wv = sample(&mut s, tau / 200.0, 400, |s| s.state(1) - (1.0 - (-1.0f64).exp()) * w_end);
        let t63 = wv.windows(2).find(|w| w[0].1 < 0.0 && w[1].1 >= 0.0).map(|w| w[0].0 - w[0].1 * (w[1].0 - w[0].0) / (w[1].1 - w[0].1)).unwrap();
        assert!(close(t63, tau, 0.01), "t63 {t63} vs {tau}");
        // No load, settled: ω = (V − R·I0)/k with the no-load current I0 it draws, = kV/(k² + R·B).
        run_to(&mut s, 3.0, 0.01);
        let (w, i0) = (s.state(1), s.pin_current(1, 0));
        println!("motor: ω0 {w} rad/s, I0 {i0} A, t63 {t63} s");
        assert!(close(w, (v - r * i0) / k, 0.001) && close(w, w_end, 0.001), "ω {w} I0 {i0}");
        // Stalled (load torque 0.05 N·m above the starting torque kV/R = 0.03): the shaft stays put, I = V/R.
        let mut s = Simulator::new(&c(0.05)).unwrap();
        run_to(&mut s, 0.05, 0.01);
        assert!(s.state(1) == 0.0 && close(s.pin_current(1, 0), v / r, 0.001), "stall ω {} I {}", s.state(1), s.pin_current(1, 0));
        // Load torque 0.01 N·m: ω = (kV − R·TL)/(k² + R·B), I = (TL + B·ω)/k.
        let tl = 0.01;
        let mut s = Simulator::new(&c(tl)).unwrap();
        run_to(&mut s, 3.0, 0.01);
        let w = (k * v - r * tl) / (k * k + r * b);
        assert!(close(s.state(1), w, 0.001) && close(s.pin_current(1, 0), (tl + b * w) / k, 0.001), "loaded ω {} I {}", s.state(1), s.pin_current(1, 0));
    }

    #[test]
    fn transformer_ratio_magnetizing_current_and_power() {
        // 100 V peak 50 Hz primary, Lp 10 H, ratio 0.1 into 10 Ω: secondary 10 V peak; primary current
        // |0.1·Is + Vp/(jωLp)|; power in = power out (the magnetizing current carries none). Within 0.5 %
        // over 10 periods sampled at T/20 and T/200.
        let (vpk, f, lp, n, rl) = (100.0, 50.0, 10.0, 0.1, 10.0);
        let im = vpk / (TAU * f * lp);
        for (load, div) in [(rl, 20.0), (rl, 200.0), (1e9, 20.0)] {
            let c = ckt(&[(sine(vpk, f), &["p", "0"]), (Kind::Transformer { lp, ratio: n }, &["p", "0", "s", "0"]), (res(load), &["s", "0"]), (Kind::Ground, &["0"])]);
            let mut s = Simulator::new(&c).unwrap();
            run_to(&mut s, 1.0 / f, 1.0 / (div * f));
            let probe = |s: &Simulator| [s.pin_voltage(1, 0), s.pin_current(1, 0), s.pin_voltage(2, 0), s.pin_current(2, 0)];
            let x: Vec<(f64, [f64; 4])> = (0..10 * div as usize).map(|_| { s.step(1.0 / (div * f)).unwrap(); (s.time(), probe(&s)) }).collect();
            let col = |k: usize| x.iter().map(|&(t, p)| (t, p[k])).collect::<Vec<_>>();
            let (vs, ip) = (amplitude(&col(2), f), amplitude(&col(1), f));
            let mean = |a: usize, b: usize| x.iter().map(|(_, p)| p[a] * p[b]).sum::<f64>() / x.len() as f64;
            let (pin, pout) = (mean(0, 1), mean(2, 3));
            let ip_want = (n * n * vpk / load).hypot(im);
            println!("transformer R {load} T/{div}: Vs {vs:.4} Ip {ip:.5} (want {ip_want:.5}) Pin {pin:.4} Pout {pout:.4}");
            assert!(close(vs, n * vpk, 0.005) && close(ip, ip_want, 0.005), "Vs {vs} Ip {ip} vs {ip_want}");
            if load == rl {
                let p = (n * vpk).powi(2) / (2.0 * rl);
                assert!(close(pin, p, 0.005) && close(pout, p, 0.005), "Pin {pin} Pout {pout} vs {p}");
            }
        }
    }

    #[test]
    fn relay_dpdt_pull_in_and_release_times() {
        // G5V-2 12 V coil (288 Ω, 28.8 mH, pull-in 9 V, release at 4.5 V) across 100 µF, fed through
        // 50 Ω from a 0/12 V square at 10 Hz. Exact coil voltage: [v, iL]' with C·v' = (Vs − v)/Rs − iL,
        // L·iL' = v − Rc·iL. The contacts are read through 1 kΩ + 1 µF ∥ 1 kΩ on NO1 (τ = 0.5 ms), which
        // dates the switching between calls: closed, f = 2.5·(1 − e^(−(t − t_on)/τ)); open again,
        // f = 2.5·e^(−(t − t_off)/1 ms). Pull-in and release times within 1 %, at calls of 10 µs, 1 ms, 2.5 ms.
        let part = part("G5V-2 12V");
        let Kind::RelayDpdt { coil_ohms: rc, pull_in, .. } = part else { panic!() };
        let (rs, cf, l) = (50.0, 1e-4, rc * 1e-4);
        let a = [[-1.0 / (rs * cf), -1.0 / cf], [1.0 / l, -rc / l]];
        let t_on = bisect(0.0, 0.05, |t| lin2(a, [12.0 / (rs * cf), 0.0], [0.0, 0.0], t)[0] - pull_in);
        let x50 = lin2(a, [12.0 / (rs * cf), 0.0], [0.0, 0.0], 0.05);
        let t_off = 0.05 + bisect(0.0, 0.05, |t| lin2(a, [0.0, 0.0], x50, t)[0] - 0.5 * pull_in);
        let c = ckt(&[
            (Kind::VoltageSource { wave: Waveform::Square, vpp: 12.0, offset: 6.0, freq: 10.0, duty: 0.5, phase_deg: 0.0 }, &["src", "0"]),
            (res(rs), &["src", "k"]),
            (cap(cf), &["k", "0"]),
            (part, &["k", "0", "v5", "no1", "nc1", "v5", "no2", "nc2"]),
            (dc(5.0), &["v5", "0"]),
            (res(1e3), &["no1", "f"]),
            (res(1e3), &["f", "0"]),
            (cap(1e-6), &["f", "0"]),
            (res(1e3), &["nc1", "0"]),
            (res(1e3), &["no2", "0"]),
            (Kind::Ground, &["0"]),
        ]);
        let tc = 1e3 * 1e3 / 2e3 * 1e-6;
        for dt in [1e-5, 1e-3, 2.5e-3] {
            let mut s = Simulator::new(&c).unwrap();
            let (mut on, mut off) = (None, None);
            while s.time() < 0.09 {
                s.step(dt).unwrap();
                let f = s.pin_voltage(7, 0);
                // Both changeover sets switch together.
                let q = s.state(3) == 1.0;
                assert!(q == (s.pin_voltage(9, 0) > 2.5) && q == (s.pin_voltage(8, 0) < 2.5), "dt {dt}: contact sets disagree at {}", s.time());
                if on.is_none() && f > 0.25 {
                    on = Some(s.time() + tc * (1.0 - f / 2.5).ln());
                } else if on.is_some() && off.is_none() && s.time() > 0.05 && !q {
                    off = Some(s.time() - 1e-3 * (2.5 / f).ln());
                }
            }
            let (on, off) = (on.unwrap(), off.unwrap());
            println!("relay dt {dt}: pull-in {on:.6} s (exact {t_on:.6}), release {off:.6} s (exact {t_off:.6})");
            assert!(close(on, t_on, 0.01) && close(off - 0.05, t_off - 0.05, 0.01), "dt {dt}: on {on} vs {t_on}, off {off} vs {t_off}");
        }
    }
}

/// Round 8 parts: ESR, negative / LDO / adjustable regulators, TL431, buck, fuse curves, LM35, MOC3021.
#[cfg(test)]
mod round8 {
    use super::*;
    use library::parts;
    use tests::ckt;

    fn dc(v: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: v, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
    }
    fn res(r: f64) -> Kind {
        Kind::Resistor { ohms: r }
    }
    fn with_kind(c: &Circuit, i: usize, k: Kind) -> Circuit {
        let mut c2 = c.clone();
        c2.components[i].kind = k;
        c2
    }
    fn sums_to_zero(s: &Simulator, c: &Circuit) {
        for (i, comp) in c.components.iter().enumerate() {
            let n = comp.kind.pin_offsets().len();
            let sum: f64 = (0..n).map(|p| s.pin_current(i, p)).sum();
            let big = (0..n).map(|p| s.pin_current(i, p).abs()).fold(1e-3, f64::max);
            assert!(sum.abs() < 1e-9 * big, "{:?}: pin currents sum to {sum}", comp.kind);
        }
    }

    #[test]
    fn electrolytic_esr_is_in_series() {
        // 10 V through 9 Ω into 1 mF with 1 Ω ESR: at t = 0+ the ESR takes 1 V; then it charges (τ = 10 ms).
        let c = ckt(&[(dc(10.0), &["a", "0"]), (res(9.0), &["a", "b"]), (Kind::Electrolytic { farads: 1e-3, esr: 1.0 }, &["b", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(2, 0) - 1.0).abs() < 0.01, "ESR step {}", s.pin_voltage(2, 0));
        assert!((s.pin_current(2, 0) - 1.0).abs() < 0.01, "{}", s.pin_current(2, 0));
        for _ in 0..100 {
            s.step(1e-4).unwrap(); // 10 ms = τ
        }
        // Capacitor at 10·(1 − 1/e), plus the ESR drop of the remaining current.
        let vc = 10.0 * (1.0 - (-1.0f64).exp());
        let want = vc + (10.0 - vc) / 10.0;
        assert!((s.pin_voltage(2, 0) - want).abs() < 0.02, "{} vs {want}", s.pin_voltage(2, 0));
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

    /// Time a fuse rated 1 A takes to blow at `amps` (None: not within `tmax`).
    fn blow_time(slow: bool, amps: f64, dt: f64, tmax: f64) -> Option<f64> {
        let c = ckt(&[(Kind::CurrentSource { amps }, &["0", "a"]), (Kind::Fuse { amps: 1.0, slow }, &["a", "0"]), (res(1e3), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        while s.time() < tmax {
            s.step(dt).unwrap();
            if s.state(1) == 1.0 {
                return Some(s.time());
            }
        }
        None
    }

    #[test]
    fn fuse_fast_and_slow_curves() {
        // Neither blows at 1×In, even after 20 s.
        assert_eq!(blow_time(false, 1.0, 1e-2, 20.0), None);
        assert_eq!(blow_time(true, 1.0, 1e-2, 20.0), None);
        // 10×In: F ~10 ms, T ~100 ms.
        let f = blow_time(false, 10.0, 1e-4, 1.0).unwrap();
        let t = blow_time(true, 10.0, 1e-4, 1.0).unwrap();
        assert!((0.007..0.014).contains(&f) && (0.07..0.14).contains(&t), "F {f} s, T {t} s");
        // 2×In: F within a second, T within ten.
        let f2 = blow_time(false, 2.0, 1e-3, 5.0).unwrap();
        let t2 = blow_time(true, 2.0, 1e-3, 20.0).unwrap();
        assert!((0.2..1.0).contains(&f2) && (2.0..10.0).contains(&t2), "F {f2} s, T {t2} s");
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

    #[test]
    fn moc3021_switches_a_230v_lamp() {
        // MOC3021 fires a BT136 through 330 Ω; its LED is driven from 5 V through 220 Ω (17 mA).
        let bt136 = parts().iter().find(|p| p.name == "BT136").unwrap().kind.clone();
        let mains = Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0 * 230.0 * std::f64::consts::SQRT_2, offset: 0.0, freq: 50.0, duty: 0.5, phase_deg: 0.0 };
        let c = ckt(&[
            (mains, &["l", "0"]),
            (Kind::Lamp { ohms: 529.0, watts: 100.0 }, &["l", "a"]),
            (bt136, &["a", "0", "g"]),
            (res(330.0), &["a", "r"]),
            (Kind::OptoTriac { ift: 10e-3 }, &["led", "0", "g", "r"]),
            (dc(0.0), &["v", "0"]),
            (res(220.0), &["v", "led"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        // Lamp rms current and peak |power triac current| over `n` steps of 400 µs (the app's step at 50 Hz).
        let measure = |s: &mut Simulator, n: usize| {
            let (mut sq, mut triac) = (0.0, 0.0f64);
            for _ in 0..n {
                s.step(4e-4).unwrap();
                sq += s.pin_current(1, 0).powi(2);
                triac = triac.max(s.pin_current(2, 0).abs());
                sums_to_zero(s, &c);
            }
            ((sq / n as f64).sqrt(), triac)
        };
        let (off, _) = measure(&mut s, 250);
        assert!(off < 1e-4, "LED dark: lamp off, {off} A");
        s.update_params(&with_kind(&c, 5, dc(5.0)));
        measure(&mut s, 50);
        let (on, triac) = measure(&mut s, 250); // 5 periods
        assert!((0.38..0.44).contains(&on), "LED lit: lamp on, {on} A rms (230 V / 529 Ω = 0.435 A)");
        assert!(triac > 0.55, "the BT136 carries the lamp current (0.61 A peak), the opto only its gate pulses: {triac} A");
        s.update_params(&c);
        measure(&mut s, 50); // the triac drops out at the next zero crossing
        let (after, _) = measure(&mut s, 250);
        assert!(after < 1e-4, "LED dark again: lamp off, {after} A");
        assert_eq!(s.state(4), 0.0);
    }
}

#[cfg(test)]
mod circuits_power;
