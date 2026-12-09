//! Newton-Raphson: the iteration, its restart with op-amp gain continuation, and the SPICE
//! limiting helpers the device models use (junctions, FET gate and drain voltages).

use super::Simulator;
use super::mna::{GMIN, build, lu_factor, lu_solve};
use crate::SimError;
use circuit::Kind;

/// SPICE3 `DEVfetlim`: limits a Newton step of a FET's gate voltage `vnew` (from `vold`, threshold
/// `vto`), so an iterate cannot jump from "off" to "far on" and back: a square law evaluated there
/// (k·Vov², hundreds of amperes for a power MOSFET) sends the next iterate further still.
pub(crate) fn fetlim(vnew: f64, vold: f64, vto: f64) -> f64 {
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
pub(crate) fn limvds(vnew: f64, vold: f64) -> f64 {
    if vold >= 3.5 {
        if vnew > vold { vnew.min(3.0 * vold + 2.0) } else if vnew < 3.5 { vnew.max(2.0) } else { vnew }
    } else if vnew > vold {
        vnew.min(4.0)
    } else {
        vnew.max(-0.5)
    }
}

pub(crate) fn pnjlim(vnew: f64, vold: f64, vt: f64, vcrit: f64) -> f64 {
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
pub(crate) fn junc(w: f64, is: f64, vt: f64, e0: f64) -> (f64, f64) {
    junc_x(w, is, vt, e0, 40.0)
}

/// `junc`, continued linearly past x = w/vt = `xmax` (SPICE-style), so current and slope stay
/// consistent and a source shorted through diodes gives a huge but finite current.
pub(crate) fn junc_x(w: f64, is: f64, vt: f64, e0: f64, xmax: f64) -> (f64, f64) {
    let x = w / vt;
    let (e, de) = if x > xmax { let em = xmax.exp(); (em * (1.0 + x - xmax), em) } else { (x.exp(), x.exp()) };
    (is * (e - e0), is * de / vt)
}

/// Where a SPICE junction of saturation current `is` goes linear: x = 40 for the default 1e-14 A
/// (2.4 kA), later for smaller `is` so a tiny-IS model (Darlington, power part) keeps its exponential.
pub(crate) fn xmax(is: f64) -> f64 {
    40f64.max((1e-14 * 40f64.exp() / is).ln())
}

/// `pnjlim` of junction voltage `w` against the last limited value `old` (updated), if `limit`.
pub(crate) fn lim(w: f64, old: &mut f64, vt: f64, is: f64, limit: bool) -> (f64, bool) {
    if !limit {
        return (w, false);
    }
    let vcrit = vt * (vt / (std::f64::consts::SQRT_2 * is)).ln();
    let l = pnjlim(w, *old, vt, vcrit);
    *old = l;
    (l, (l - w).abs() > 1e-12)
}

impl Simulator {
    pub(super) fn newton(&mut self, t: f64) -> Result<(), SimError> {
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
    pub(super) fn solve_robust(&mut self, t: f64, force_restart: bool) -> Result<(), SimError> {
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
}
