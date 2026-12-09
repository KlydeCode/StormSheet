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
//!
//! Layout: `engine` (the `Simulator`, MNA matrix and LU, Newton and its limiting helpers, time
//! stepping) and `devices` (one file per part family: stamp, pin currents and that family's
//! tests). Whole-circuit tests are in `circuits`, shared test helpers in `testutil`.

mod devices;
mod engine;
pub mod stress;

#[cfg(test)]
mod circuits;
#[cfg(test)]
mod testutil;

pub use devices::implicit_ground;
pub use engine::Simulator;

#[derive(Debug, Clone, PartialEq)]
pub enum SimError {
    /// Message in French, shown to the user (e.g. "Pas de masse dans le circuit").
    Invalid(String),
    /// The solver failed (singular matrix, no convergence).
    Diverged(String),
}
