//! Time stepping: `step(dt)` picks the internal steps (truncation error control, source edges as
//! breakpoints, events located inside the step, backward-Euler micro-steps after a discrete change).

use super::Simulator;
use crate::SimError;
use crate::devices::{self, Comp, MOTOR_B, sgn};
use circuit::{Kind, Waveform};

/// Step that resolves a diac's pulse (see `attempt`).
const REFINE_H: f64 = 1e-5;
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

impl Simulator {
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
    pub(super) fn discontinuity(&mut self) {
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
    pub(super) fn index(&mut self) {
        let (mut d, mut e, mut s) = (vec![], vec![], vec![]);
        for (i, c) in self.comps.iter().enumerate() {
            match c.kind {
                Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Inductor { .. } | Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } | Kind::DcMotor { .. } | Kind::UniversalMotor { .. } | Kind::Crystal { .. } | Kind::Fuse { .. } | Kind::Npn { .. } | Kind::Pnp { .. } => d.push(i),
                Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } => {
                    d.push(i);
                    e.push(i);
                }
                Kind::VoltageSource { wave, .. } | Kind::Rail { wave, .. } if wave != Waveform::Dc => s.push(i),
                Kind::Clock { .. } => s.push(i),
                _ if devices::discrete(c, &self.x, false).is_some() => e.push(i),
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
            devices::discrete(c, x, false).is_some_and(|(q, _, out, _)| q != c.q || out != c.out)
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
    pub(super) fn accept_history(&mut self, h: f64, restart: bool) {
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

    /// Per-step setup: gate outputs, flip-flop latching, relay/thyristor states (from the last
    /// solution), then companion models. A discrete change makes this step backward Euler.
    pub(super) fn prepare(&mut self, h: f64, init: bool) {
        // Events once per accepted solution: a rejected step tried again must not re-run them
        // (a thyristor that just fired would read the off-state current and drop out).
        if init || std::mem::take(&mut self.fresh) {
            let mut event = false;
            for &i in &self.ev_idx {
                let c = &mut self.comps[i];
                if let Some((q, clk, out, fired)) = devices::discrete(c, &self.x, init) {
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
            devices::companion(c, h, be, init);
        }
    }

    /// Store reactive state after a solved step.
    /// `be`: the step was backward Euler.
    pub(super) fn commit(&mut self, h: f64, be: bool) {
        for c in self.comps.iter_mut() {
            if devices::commit(c, &self.x, h, be) {
                self.blown = true;
            }
        }
    }
}
