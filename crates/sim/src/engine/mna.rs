//! The MNA system: matrix and right-hand side, stamping helpers, the whole-circuit stamp, and the
//! LU factorization (reused as is by linear circuits).

use crate::devices::{self, Comp, MAX_PINS};

pub(crate) const GMIN: f64 = 1e-12;

pub(crate) struct Mna {
    pub(crate) n: usize,
    pub(crate) a: Vec<f64>,
    pub(crate) b: Vec<f64>,
    /// Linear circuits: the last factored matrix (before factoring), its LU factors and pivots.
    /// When the new matrix equals `key`, the factors are reused: one O(n²) solve instead of O(n³).
    pub(crate) key: Vec<f64>,
    pub(crate) lu: Vec<f64>,
    pub(crate) piv: Vec<usize>,
    /// Scratch: column indices of the pivot row's nonzeros.
    pub(crate) nz: Vec<usize>,
}

impl Mna {
    pub(crate) fn add(&mut self, r: Option<usize>, c: Option<usize>, v: f64) {
        if let (Some(r), Some(c)) = (r, c) {
            self.a[r * self.n + c] += v;
        }
    }
    pub(crate) fn rhs(&mut self, r: Option<usize>, v: f64) {
        if let Some(r) = r {
            self.b[r] += v;
        }
    }
    pub(crate) fn g(&mut self, p: Option<usize>, q: Option<usize>, g: f64) {
        self.add(p, p, g);
        self.add(q, q, g);
        self.add(p, q, -g);
        self.add(q, p, -g);
    }
    /// Constant current `i` leaving node p through the element into node q.
    pub(crate) fn src(&mut self, p: Option<usize>, q: Option<usize>, i: f64) {
        self.rhs(p, -i);
        self.rhs(q, i);
    }
}

/// Matrix row of a node (ground, node 0, has none).
pub(crate) fn ix(node: usize) -> Option<usize> {
    node.checked_sub(1)
}

pub(crate) fn volt(x: &[f64], n: usize) -> f64 {
    if n == 0 { 0.0 } else { x[n - 1] }
}

/// Branch-current column and row of an ideal voltage constraint v(p) - v(q) = rhs.
pub(crate) fn vsrc(m: &mut Mna, p: Option<usize>, q: Option<usize>, br: usize) {
    let k = Some(br);
    m.add(p, k, 1.0);
    m.add(q, k, -1.0);
    m.add(k, p, 1.0);
    m.add(k, q, -1.0);
}

/// Stamp the whole circuit at iterate `x`, with contact arcs if `arcs`. Returns true if a junction
/// voltage was limited.
pub(crate) fn build(m: &mut Mna, comps: &mut [Comp], x: &[f64], t: f64, gcap: f64, arcs: bool) -> bool {
    m.a.fill(0.0);
    m.b.fill(0.0);
    let mut limited = false;
    for (idx, c) in comps.iter_mut().enumerate() {
        let mut n = [None; MAX_PINS];
        for (o, &k) in n.iter_mut().zip(&c.nd) {
            *o = ix(k);
        }
        if arcs {
            for (j, &(a, b)) in devices::contacts(&c.kind).iter().enumerate() {
                limited |= devices::arc(m, c.nd[a], c.nd[b], x, &mut c.vl[2 * j..]);
            }
        }
        limited |= devices::stamp(m, c, &n, x, t, idx, gcap);
    }
    limited
}

/// In-place LU with partial pivoting: U on and above the diagonal, the multipliers below it (at the
/// position their row had at that step), row swaps in `piv`. Only the nonzeros of the pivot row are
/// eliminated: MNA matrices are sparse, so this is far below n³ for big circuits.
pub(crate) fn lu_factor(a: &mut [f64], piv: &mut [usize], nz: &mut Vec<usize>, n: usize) -> bool {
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
pub(crate) fn lu_solve(a: &[f64], piv: &[usize], b: &mut [f64], n: usize) {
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
