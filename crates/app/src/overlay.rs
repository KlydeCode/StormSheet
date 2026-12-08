//! Live overlay painted over the editor canvas: wire colors by voltage, animated current dots,
//! LED/lamp glow, meter readings, logic levels and a hover probe.
//!
//! Wire currents: wires are split at every pin / endpoint lying on them, giving a graph per net.
//! Pin currents are injected at their vertices and spread over the wire graph by solving a resistive
//! network (conductance 1/length per piece), so loops of wire share the current and KCL holds at every
//! vertex. A net spread over several wire islands is joined where it really is: every net label and
//! ground pin links to a hidden hub vertex per net (an island with neither links its first vertex).
//! Parts with an implicit supply (op-amps, gates, rails: `sim::implicit_ground`) draw or return
//! current through ground, so their imbalance is injected at the ground hub and flows to the ground
//! symbols. The Laplacian inverse is computed once per topology; each frame is a matrix-vector product.
//! Components: dots also flow through the body, along the paths each symbol draws (`paths`): the
//! two conducting diodes of a bridge, a relay's coil and its closed contact, each transformer winding,
//! a transistor's leads to its base / channel bar, an IC's pins to its body.
use crate::editor::{CanvasView, bbox, format_si, pin_names};
use crate::icons::ph;
use crate::theme::{Palette, palette};
use crate::scope::fmt_si;
use circuit::{Circuit, Kind, Pos, on_segment, uf_find};
use egui::{Align2, Color32, FontId, Painter, Pos2, Stroke, Ui};
use sim::Simulator;
use std::collections::HashMap;

const SPACING: f32 = 0.6; // grid units between dots
const MAX_SPEED: f32 = 3.8; // grid units/s: at 60 fps a dot moves < 0.07 unit/frame, below SPACING so no strobing

fn dot_color(light: bool) -> Color32 {
    if light { Color32::from_rgb(190, 90, 0) } else { Color32::from_rgb(255, 220, 40) }
}

struct Edge {
    a: usize,
    b: usize,
    node: usize,
    /// Unconnected crossings lying inside this piece (hop positions).
    hops: Vec<Pos>,
}

/// Wire graph of a circuit: vertices (pins and wire ends), drawn edges and hidden same-net links.
struct Graph {
    verts: Vec<Pos>,
    edges: Vec<Edge>,
    pins: Vec<(usize, usize, usize)>, // (vertex, component, pin)
    /// Per pin: its net, and whether its part has an implicit supply (`sim::implicit_ground`).
    pin_net: Vec<(usize, bool)>,
    /// Solver vertices: `verts`, then one hub per net (hub of net n = verts.len() + n).
    /// Solver edges: the drawn ones first, then hidden links.
    solver: Solver,
}

/// Resistive-network current distribution over a fixed graph (see module doc).
struct Solver {
    nv: usize,
    edges: Vec<(usize, usize, f64)>,
    members: Vec<Vec<usize>>, // vertices per connected group; the first is the reference
    inv: Vec<Vec<f64>>,       // inverse of the reduced Laplacian per group, row-major (m-1)^2
}

/// Gauss-Jordan inverse with partial pivoting; singular input cannot happen for a connected Laplacian
/// with one vertex removed, but a zero pivot just leaves zeros rather than panicking.
fn invert(mut a: Vec<f64>, n: usize) -> Vec<f64> {
    let mut inv = vec![0.0; n * n];
    for i in 0..n {
        inv[i * n + i] = 1.0;
    }
    for c in 0..n {
        let piv = (c..n).max_by(|&x, &y| a[x * n + c].abs().total_cmp(&a[y * n + c].abs())).unwrap();
        if a[piv * n + c].abs() < 1e-12 {
            continue;
        }
        for k in 0..n {
            a.swap(c * n + k, piv * n + k);
            inv.swap(c * n + k, piv * n + k);
        }
        let d = a[c * n + c];
        for k in 0..n {
            a[c * n + k] /= d;
            inv[c * n + k] /= d;
        }
        for r in (0..n).filter(|&r| r != c) {
            let f = a[r * n + c];
            if f != 0.0 {
                for k in 0..n {
                    a[r * n + k] -= f * a[c * n + k];
                    inv[r * n + k] -= f * inv[c * n + k];
                }
            }
        }
    }
    inv
}

impl Solver {
    fn new(nv: usize, edges: Vec<(usize, usize, f64)>) -> Self {
        let mut uf: Vec<usize> = (0..nv).collect();
        for &(a, b, _) in &edges {
            let (ra, rb) = (uf_find(&mut uf, a), uf_find(&mut uf, b));
            uf[ra] = rb;
        }
        let mut gid: HashMap<usize, usize> = HashMap::new();
        let mut members: Vec<Vec<usize>> = vec![];
        let mut loc = vec![0; nv];
        for v in 0..nv {
            let g = *gid.entry(uf_find(&mut uf, v)).or_insert_with(|| {
                members.push(vec![]);
                members.len() - 1
            });
            loc[v] = members[g].len();
            members[g].push(v);
        }
        let mut lap: Vec<Vec<f64>> = members.iter().map(|m| vec![0.0; (m.len() - 1) * (m.len() - 1)]).collect();
        for &(a, b, g) in &edges {
            let gi = gid[&uf_find(&mut uf, a)];
            let n = members[gi].len() - 1;
            for (x, y, s) in [(a, a, 1.0), (b, b, 1.0), (a, b, -1.0), (b, a, -1.0)] {
                if loc[x] > 0 && loc[y] > 0 {
                    lap[gi][(loc[x] - 1) * n + loc[y] - 1] += s * g;
                }
            }
        }
        let inv = lap.into_iter().zip(&members).map(|(l, m)| invert(l, m.len() - 1)).collect();
        Self { nv, edges, members, inv }
    }

    /// Current along each edge from its `a` to its `b` when `inj[v]` enters the network at `v`.
    /// Each group's reference vertex absorbs any imbalance (none when the injections sum to 0).
    fn flows(&self, inj: &[f64]) -> Vec<f64> {
        let mut phi = vec![0.0; inj.len()];
        for (m, inv) in self.members.iter().zip(&self.inv) {
            let n = m.len() - 1;
            for r in 0..n {
                phi[m[r + 1]] = (0..n).map(|c| inv[r * n + c] * inj[m[c + 1]]).sum();
            }
        }
        self.edges.iter().map(|&(a, b, g)| g * (phi[a] - phi[b])).collect()
    }
}

/// Where two wires cross without connecting: (upper = later-drawn wire index, point). Crossings
/// strictly inside both segments only; a shared endpoint, a T-junction or a pin on the point connects.
pub fn crossings(c: &Circuit) -> Vec<(usize, Pos)> {
    let mut out = vec![];
    let inside = |a: i32, b: i32, x: i32| x > a.min(b) && x < a.max(b);
    for (j, wj) in c.wires.iter().enumerate() {
        for wi in &c.wires[..j] {
            let h_v = |h: &circuit::Wire, v: &circuit::Wire| (h.a.1 == h.b.1 && v.a.0 == v.b.0).then_some((v.a.0, h.a.1)).filter(|&(x, y)| inside(h.a.0, h.b.0, x) && inside(v.a.1, v.b.1, y));
            let Some(p) = h_v(wi, wj).or_else(|| h_v(wj, wi)) else { continue };
            let joined = c.components.iter().any(|k| k.pins().contains(&p)) || c.wires.iter().any(|w| w.a == p || w.b == p);
            if !joined {
                out.push((j, p));
            }
        }
    }
    out
}

/// Polyline for a wire piece `a`->`b` (screen px) with a semicircular hop of radius `r` at each of `hops`.
/// The bump goes up for horizontal runs and right for vertical ones.
pub fn hop_path(a: Pos2, b: Pos2, hops: &[Pos2], r: f32) -> Vec<Pos2> {
    let mut hs: Vec<Pos2> = hops.to_vec();
    hs.sort_by(|x, y| a.distance(*x).total_cmp(&a.distance(*y)));
    let mut pts = vec![a];
    let len = a.distance(b);
    if len == 0.0 {
        return vec![a, b];
    }
    let dir = (b - a) / len;
    let mut n = egui::vec2(dir.y, -dir.x);
    if n.y > 1e-3 || (n.y.abs() <= 1e-3 && n.x < 0.0) {
        n = -n;
    }
    for h in hs {
        for k in 0..=8 {
            let t = std::f32::consts::PI * k as f32 / 8.0;
            pts.push(h - dir * (r * t.cos()) + n * (r * t.sin()));
        }
    }
    pts.push(b);
    pts
}

impl Graph {
    fn build(c: &Circuit) -> Self {
        let net = c.netlist();
        let mut idx: HashMap<Pos, usize> = HashMap::new();
        let mut verts: Vec<Pos> = vec![];
        let mut vert = |p: Pos, verts: &mut Vec<Pos>| {
            *idx.entry(p).or_insert_with(|| {
                verts.push(p);
                verts.len() - 1
            })
        };
        let mut pins = vec![];
        for (ci, k) in c.components.iter().enumerate() {
            for (pi, p) in k.pins().into_iter().enumerate() {
                pins.push((vert(p, &mut verts), ci, pi));
            }
        }
        for w in &c.wires {
            vert(w.a, &mut verts);
            vert(w.b, &mut verts);
        }
        let cross = crossings(c);
        let mut edges: Vec<Edge> = vec![];
        for (wi, w) in c.wires.iter().enumerate() {
            // Diagonal wires have no interior points in the netlist: just their two ends.
            let mut on: Vec<usize> = (0..verts.len()).filter(|&v| verts[v] == w.a || verts[v] == w.b || on_segment(w.a, w.b, verts[v])).collect();
            on.sort_by_key(|&v| (verts[v].0 - w.a.0).abs() + (verts[v].1 - w.a.1).abs());
            for pair in on.windows(2) {
                let (pa, pb) = (verts[pair[0]], verts[pair[1]]);
                let hops = cross.iter().filter(|&&(j, p)| j == wi && on_segment(pa, pb, p)).map(|x| x.1).collect();
                edges.push(Edge { a: pair[0], b: pair[1], node: net.wire_nodes[wi], hops });
            }
        }
        // Solver edges: conductance 1/length; hidden links join pieces of one net that no wire connects.
        let mut sedges: Vec<(usize, usize, f64)> = edges.iter().map(|e| (e.a, e.b, 1.0 / (glen(verts[e.a], verts[e.b]).max(1.0) as f64))).collect();
        let mut uf: Vec<usize> = (0..verts.len()).collect();
        for e in &edges {
            let (ra, rb) = (uf_find(&mut uf, e.a), uf_find(&mut uf, e.b));
            uf[ra] = rb;
        }
        let mut vnode: Vec<Option<usize>> = vec![None; verts.len()];
        for e in &edges {
            vnode[e.a] = Some(e.node);
            vnode[e.b] = Some(e.node);
        }
        for &(v, ci, pi) in &pins {
            vnode[v] = Some(net.pin_nodes[ci][pi]);
        }
        // Hubs: each wire island links to its net's hub once, at a label or ground pin if it has one
        // (that is where the net leaves its wires), else at its first vertex (a net drawn in one piece).
        // shortcut: with no ground symbol at all, implicit-supply returns enter the ground net at its first
        // vertex (the sim's reference is implicit too); upgrade if circuits without ground get such parts.
        let hub = verts.len();
        uf.extend(hub..hub + net.node_count);
        let junctions = pins.iter().filter(|p| matches!(c.components[p.1].kind, Kind::NetLabel { .. } | Kind::Ground)).map(|p| p.0);
        for v in junctions.chain(0..verts.len()) {
            if let Some(n) = vnode[v].filter(|&n| uf_find(&mut uf, v) != uf_find(&mut uf, hub + n)) {
                sedges.push((v, hub + n, 1.0));
                let (ra, rb) = (uf_find(&mut uf, v), uf_find(&mut uf, hub + n));
                uf[ra] = rb;
            }
        }
        let solver = Solver::new(hub + net.node_count, sedges);
        let pin_net = pins.iter().map(|&(_, ci, pi)| (net.pin_nodes[ci][pi], sim::implicit_ground(&c.components[ci].kind))).collect();
        Graph { verts, edges, pins, pin_net, solver }
    }

    /// Current along each drawn edge (a -> b) given the current entering each pin.
    fn flows(&self, pin_i: impl Fn(usize, usize) -> f64) -> Vec<f64> {
        let hub0 = self.verts.len(); // ground hub
        let cur: Vec<f64> = self.pins.iter().map(|&(_, ci, pi)| pin_i(ci, pi)).collect();
        let mut inj = vec![0.0; self.solver.nv];
        // Per net: what enters the wires (minus what leaves) must be 0. Implicit-supply parts return
        // through ground; any rest is the simulator's round-off (Newton tolerance), shared over the net's
        // pins in proportion to their current, so it never lights up a wire the physics says is idle.
        let nets = self.solver.nv - hub0;
        let (mut excess, mut weight) = (vec![0.0; nets], vec![0.0; nets]);
        for (&(net, implicit), &i) in self.pin_net.iter().zip(&cur) {
            excess[net] -= i; // a current entering the component leaves the wires
            weight[net] += i.abs();
            if implicit {
                inj[hub0] += i;
                excess[0] += i;
            }
        }
        for ((&(v, _, _), &(net, _)), &i) in self.pins.iter().zip(&self.pin_net).zip(&cur) {
            inj[v] -= i;
            if weight[net] > 0.0 {
                inj[v] -= excess[net] * i.abs() / weight[net];
            }
        }
        let mut f = self.solver.flows(&inj);
        f.truncate(self.edges.len());
        f
    }
}

fn glen(a: Pos, b: Pos) -> f32 {
    ((a.0 - b.0).abs() + (a.1 - b.1).abs()) as f32
}

/// Display options toggled from the "Simulation" tab.
pub struct Opts {
    pub dots: bool,
    pub colors: bool,
    /// Hovered component: current arrow + value.
    pub arrows: bool,
    /// V and I written next to each pin of the selected component.
    pub pin_values: bool,
}

impl Default for Opts {
    fn default() -> Self {
        Self { dots: true, colors: true, arrows: true, pin_values: false }
    }
}

/// Isolated circuit a pin belongs to inside its part: currents balance within each group.
#[cfg(test)]
pub fn pin_group(k: &Kind, pin: usize) -> usize {
    match k {
        Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. } | Kind::Optocoupler { .. } | Kind::OptoTriac { .. } => (pin / 2).min(1),
        _ => 0,
    }
}

/// A point in symbol coordinates (grid units, rotation 0).
pub type Pt = (f32, f32);

/// `p` after `rot` quarter turns clockwise (same convention as `circuit::rotate`).
pub fn turn(p: Pt, rot: u8) -> Pt {
    match rot % 4 {
        0 => p,
        1 => (-p.1, p.0),
        2 => (-p.0, -p.1),
        _ => (p.1, -p.0),
    }
}

/// Winding drawn top to bottom from (x, y0): `n` half-circle bumps of radius `r` bulging to `side` (±1).
/// Shared by the transformer symbols and their current paths.
pub fn winding(x: f32, y0: f32, n: usize, r: f32, side: f32) -> Vec<Pt> {
    let mut v = vec![(x, y0)];
    for b in 0..n {
        let cy = y0 + r * (1 + 2 * b) as f32;
        v.extend((1..=8).map(|j| {
            let a = -std::f32::consts::FRAC_PI_2 + std::f32::consts::PI * j as f32 / 8.0;
            (x + side * r * a.cos(), cy + r * a.sin())
        }));
    }
    v
}

// Relay family (rotation 0). Coil between pins (-3,-2) and (-3,2); each contact set has COM at
// (3, dy+2), NO at (3, dy-2) and NC at (3, dy), its blade pivoting at PIVOT.
const COIL: [Pt; 2] = [(-2.2, -0.9), (-1.0, 0.9)];
const PIVOT: Pt = (1.5, 1.4);
const TIP_REST: Pt = (2.05, -0.8);
const TIP_ON: Pt = (0.95, -0.8);

fn sh(p: Pt, dy: f32) -> Pt {
    (p.0, p.1 + dy)
}

/// Contact sets of a relay-family part: (y shift, COM, NO, NC pin), NC = None for the SPST-NO relay.
fn contact_sets(k: &Kind) -> &'static [(f32, usize, usize, Option<usize>)] {
    match k {
        Kind::Relay { .. } => &[(0.0, 2, 3, None)],
        Kind::RelaySpdt { .. } => &[(0.0, 2, 3, Some(4))],
        Kind::RelayDpdt { .. } => &[(-3.0, 2, 3, Some(4)), (3.0, 5, 6, Some(7))],
        _ => &[],
    }
}

/// COM pin, through the blade, to the contact it touches (None: it touches nothing).
fn blade_path(dy: f32, on: bool, nc: bool) -> Option<Vec<Pt>> {
    let mut v = vec![(3.0, dy + 2.0), (PIVOT.0, dy + 2.0), sh(PIVOT, dy)];
    if on {
        v.extend([sh(TIP_ON, dy), (0.7, dy - 0.8), (0.7, dy - 2.0), (3.0, dy - 2.0)]);
    } else if nc {
        v.extend([sh(TIP_REST, dy), (2.3, dy - 0.8), (2.3, dy), (3.0, dy)]);
    } else {
        return None;
    }
    Some(v)
}

/// Relay-family symbol, IEC style: coil box with a diagonal, pivoting blade, NO/NC stops, dashed
/// mechanical link, small contact names. `on`: energized (blade on NO, coil filled).
/// Lives here, not in `editor::symbols` (which calls it), because the overlay redraws it live.
pub fn paint_relay(p: &Painter, k: &Kind, c: Pos2, rot: u8, s: f32, col: Color32, on: bool) {
    let st = Stroke::new((s * 0.07).clamp(1.0, 4.0), col);
    let pt = |q: Pt| {
        let (x, y) = turn(q, rot);
        c + egui::vec2(x, y) * s
    };
    let line = |q: &[Pt]| p.add(egui::Shape::line(q.iter().map(|&x| pt(x)).collect(), st));
    let [a, b] = COIL;
    let bx: Vec<Pos2> = [a, (b.0, a.1), b, (a.0, b.1)].into_iter().map(pt).collect();
    if on {
        p.add(egui::Shape::convex_polygon(bx.clone(), col.gamma_multiply(0.35), Stroke::NONE));
    }
    p.add(egui::Shape::closed_line(bx, st));
    line(&[(a.0, b.1), (b.0, a.1)]);
    let cx = (a.0 + b.0) / 2.0;
    line(&[(-3.0, -2.0), (cx, -2.0), (cx, a.1)]);
    line(&[(-3.0, 2.0), (cx, 2.0), (cx, b.1)]);
    let sets = contact_sets(k);
    let tip = if on { TIP_ON } else { TIP_REST };
    let font = FontId::proportional(s * 0.35);
    for &(dy, _, _, nc) in sets {
        line(&[(3.0, dy + 2.0), (PIVOT.0, dy + 2.0), sh(PIVOT, dy)]);
        line(&[(3.0, dy - 2.0), (0.7, dy - 2.0), (0.7, dy - 0.8), (1.1, dy - 0.8)]);
        if nc.is_some() {
            line(&[(3.0, dy), (2.3, dy), (2.3, dy - 0.8), (1.9, dy - 0.8)]);
        }
        line(&[sh(PIVOT, dy), sh(tip, dy)]);
        p.circle_filled(pt(sh(PIVOT, dy)), s * 0.12, col);
        if s >= 14.0 {
            let names = [((2.45, dy + 1.6), "COM"), ((2.5, dy - 1.6), "NO"), ((2.75, dy - 0.4), "NC")];
            for (q, t) in names.into_iter().take(if nc.is_some() { 3 } else { 2 }) {
                p.text(pt(q), Align2::CENTER_CENTER, t, font.clone(), col);
            }
        }
    }
    let mid = ((PIVOT.0 + tip.0) / 2.0, (PIVOT.1 + tip.1) / 2.0);
    let dashed = |q: &[Pt]| p.extend(egui::Shape::dashed_line(&q.iter().map(|&x| pt(x)).collect::<Vec<_>>(), Stroke::new(st.width * 0.8, col), s * 0.22, s * 0.16));
    match sets {
        [(dy, ..)] => dashed(&[(b.0, mid.1 + dy), sh(mid, *dy)]),
        [(d0, ..), (d1, ..)] => {
            dashed(&[(b.0, 0.0), (mid.0, 0.0)]);
            dashed(&[sh(mid, *d0), sh(mid, *d1)]);
        }
        _ => {}
    }
}

/// Where current flows inside a part, following its drawn symbol: polylines in symbol coordinates
/// (rotation 0) with the current from their first point to their last, given the current `i[q]`
/// entering each pin and whether the part is switched on (relay energized). Paths that meet share
/// their end points, so the current balances at every junction drawn inside the symbol.
pub fn paths(k: &Kind, i: &[f64], on: bool) -> Vec<(Vec<Pt>, f64)> {
    use Kind::*;
    let pin = |q: usize| {
        let p = k.pin_offsets()[q];
        (p.0 as f32, p.1 as f32)
    };
    // Pin q through `via` to an inner junction, carrying the current that enters at q.
    let into = |q: usize, via: &[Pt]| {
        let mut v = vec![pin(q)];
        v.extend_from_slice(via);
        (v, i[q])
    };
    let star = |hub: Pt, via: &[&[Pt]]| -> Vec<(Vec<Pt>, f64)> { (0..via.len()).map(|q| into(q, &[via[q], &[hub][..]].concat())).collect() };
    match k {
        Voltmeter | Connector { .. } => vec![],
        Bridge => {
            // Diamond: AC1 top, AC2 bottom, + right, − left; each diode conducts one way only.
            let (t, b, r, l) = ((0.0, -2.0), (0.0, 2.0), (2.0, 0.0), (-2.0, 0.0));
            let fwd = |x: f64| x.max(0.0);
            vec![into(0, &[t]), into(1, &[b]), into(2, &[r]), into(3, &[l]), (vec![t, r], fwd(i[0])), (vec![b, r], fwd(i[1])), (vec![l, t], fwd(-i[0])), (vec![l, b], fwd(-i[1]))]
        }
        Relay { .. } | RelaySpdt { .. } | RelayDpdt { .. } => {
            let cx = (COIL[0].0 + COIL[1].0) / 2.0;
            let mut v = vec![(vec![(-3.0, -2.0), (cx, -2.0), (cx, 2.0), (-3.0, 2.0)], i[0])];
            v.extend(contact_sets(k).iter().filter_map(|&(dy, com, _, nc)| blade_path(dy, on, nc.is_some()).map(|p| (p, i[com]))));
            v
        }
        Transformer { .. } | CenterTapTransformer { .. } => {
            let prim = [vec![(-2.0, -2.0), (-0.5, -2.0)], winding(-0.5, -1.2, 3, 0.4, -1.0), vec![(-0.5, 2.0), (-2.0, 2.0)]].concat();
            if let Transformer { .. } = k {
                let sec = [vec![(2.0, -2.0), (0.5, -2.0)], winding(0.5, -1.2, 3, 0.4, 1.0), vec![(0.5, 2.0), (2.0, 2.0)]].concat();
                return vec![(prim, i[0]), (sec, i[2])];
            }
            // Each half of the secondary, from its end pin to the tap, then the tap lead.
            let w = winding(0.5, -1.2, 4, 0.3, 1.0);
            let (top, bot) = w.split_at(w.len() / 2); // the tap is the first point of `bot`
            let top = [&[(2.0, -2.0), (0.5, -2.0)][..], top, &[(0.5, 0.0)]].concat();
            let bot = [&[(2.0, 2.0), (0.5, 2.0)][..], &bot[1..].iter().rev().copied().collect::<Vec<_>>(), &[(0.5, 0.0)]].concat();
            vec![(prim, i[0]), (top, i[2]), (bot, i[4]), into(3, &[(0.5, 0.0)])]
        }
        Optocoupler { .. } => vec![
            (vec![(-3.0, -1.0), (-1.2, -1.0), (-1.2, 1.0), (-3.0, 1.0)], i[0]),
            (vec![(3.0, -1.0), (1.5, -1.0), (1.5, -0.7), (1.0, -0.3), (1.0, 0.3), (1.5, 0.7), (1.5, 1.0), (3.0, 1.0)], i[2]),
        ],
        // LED, then the triac from MT2 (top) down to MT1.
        OptoTriac { .. } => vec![(vec![(-3.0, -1.0), (-1.2, -1.0), (-1.2, 1.0), (-3.0, 1.0)], i[0]), (vec![(3.0, -1.0), (1.2, -1.0), (1.2, 1.0), (3.0, 1.0)], i[3])],
        ShuntRef { .. } => star((0.0, 0.0), &[&[], &[], &[]]),
        SwitchSpdt { to_b } => {
            let y = if *to_b { 1.0 } else { -1.0 };
            vec![(vec![(-2.0, 0.0), (-1.0, 0.0), (1.0, y), (2.0, y)], i[0])]
        }
        Speaker { .. } => vec![(vec![(-2.0, 0.0), (-0.7, 0.0), (-0.7, 1.4), (1.6, 1.4), (1.6, 0.0), (2.0, 0.0)], i[0])],
        // C, B, E (D, G, S) to the point where the leads meet the base / channel bar.
        Npn { .. } | Pnp { .. } => star((-0.5, 0.0), &[&[(1.0, -1.2), (-0.5, -0.4)], &[], &[(1.0, 1.2), (-0.5, 0.4)]]),
        NMos { .. } | PMos { .. } => star((-0.5, 0.0), &[&[(1.0, -0.8), (-0.5, -0.8)], &[], &[(1.0, 0.8), (-0.5, 0.8)]]),
        NJfet { .. } | PJfet { .. } => star((-0.3, 0.0), &[&[(1.0, -1.0), (-0.3, -1.0)], &[], &[(1.0, 1.0), (-0.3, 1.0)]]),
        Igbt { .. } => star((-0.5, 0.0), &[&[(1.0, -1.2), (-0.5, -0.45)], &[], &[(1.0, 1.2), (-0.5, 0.45)]]),
        Thyristor { .. } | Triac { .. } => star((0.6, 0.0), &[&[], &[], &[(1.0, 1.0), (0.6, 0.7)]]),
        // Supplies and ICs: every pin through its lead to a point in the body (implicit-supply parts
        // have no supply pin: their output current appears there).
        OpAmp { .. } | Comparator { .. } | Logic { .. } => {
            let n = k.pin_offsets().len();
            (0..n).map(|q| into(q, &[(if q + 1 == n { 1.0 } else { -2.0 }, pin(q).1), (0.0, 0.0)])).collect()
        }
        DFlipFlop { .. } => (0..4).map(|q| into(q, &[(pin(q).0 * 2.0 / 3.0, pin(q).1), (0.0, 0.0)])).collect(),
        OpAmp5 { .. } => star((0.0, 0.0), &[&[(-2.0, -1.0)], &[(-2.0, 1.0)], &[], &[(0.0, -1.0)], &[(0.0, 1.0)]]),
        Timer555 => (0..8).map(|q| into(q, &[(pin(q).0 * 0.75, pin(q).1), (0.0, 1.2)])).collect(),
        Regulator { .. } | BuckRegulator { .. } | TempSensor { .. } => star((0.0, 0.0), &[&[], &[], &[]]),
        SymSupply { .. } | Potentiometer { .. } => star((0.0, 0.0), &[&[], &[], &[]]),
        Oscilloscope => star((-0.6, 0.0), &[&[(-1.5, -1.0)], &[(-1.5, 1.0)], &[(0.0, 1.5)]]),
        _ if k.pin_offsets().len() == 2 => vec![(vec![pin(0), pin(1)], i[0])],
        _ => vec![],
    }
}

/// "4.82 V · 12.3 mA ↓": voltage to ground and current INTO the part (↓ enters, ↑ leaves).
pub fn pin_reading(v: f64, i: f64) -> String {
    format!("{} · {}", fmt_si(v, "V"), amps_in(i))
}

/// "12.3 mA ↓": magnitude of the current into the part, ↓ when it enters, ↑ when it leaves.
pub fn amps_in(i: f64) -> String {
    let arrow = if i.abs() < 1e-12 { "" } else if i > 0.0 { ph::ARROW_DOWN } else { ph::ARROW_UP };
    format!("{} {arrow}", fmt_si(i.abs(), "A")).trim_end().to_string()
}

/// `Simulator::state` in words (French), for kinds that have a state.
pub fn state_text(k: &Kind, state: f64) -> Option<String> {
    Some(match k {
        Kind::Fuse { .. } => if state > 0.5 { "Fusible grillé" } else { "Fusible intact" }.into(),
        Kind::Relay { .. } | Kind::RelaySpdt { .. } => if state > 0.5 { "Relais collé" } else { "Relais au repos" }.into(),
        Kind::DcMotor { .. } => format!("Moteur {:.0} tr/min", state * 60.0 / std::f64::consts::TAU),
        Kind::Thyristor { .. } | Kind::Triac { .. } | Kind::OptoTriac { .. } => format!("{} {}", k.name(), if state > 0.5 { "passant" } else { "bloqué" }),
        _ => return None,
    })
}

#[derive(Default)]
pub struct Overlay {
    pub opts: Opts,
    rev: Option<u64>,
    graph: Option<Graph>,
    /// Low-passed currents (edges, pins in `Graph::pins` order) that drive the dot speed: no flicker when the sign flips.
    sm: Vec<f64>,
    sm_comp: Vec<f64>,
    fresh: bool,
    off: Vec<f32>,
    /// Dot offsets per component, per path of `paths`.
    comp_off: Vec<Vec<f32>>,
}

/// Dot speed in grid units per second: logarithmic in |I| from 1 nA to 1 A; sign gives direction.
fn speed(i: f64) -> f32 {
    let a = i.abs();
    if a < 1e-9 {
        return 0.0;
    }
    let f = ((a.log10() + 9.0) / 9.0).clamp(0.0, 1.0) as f32;
    (0.3 + (MAX_SPEED - 0.3) * f) * i.signum() as f32
}

fn volt_color(v: f64, vmax: f64, light: bool) -> Color32 {
    let t = (v / vmax).clamp(-1.0, 1.0) as f32;
    // Light theme: wires are green on paper, so positive goes blue and everything is darker.
    let (grey, pos, neg) = if light {
        ((110.0, 110.0, 110.0), (0.0, 90.0, 210.0), (205.0, 25.0, 25.0))
    } else {
        ((130.0, 130.0, 130.0), (50.0, 225.0, 90.0), (240.0, 60.0, 60.0))
    };
    let to = if t > 0.0 { pos } else { neg };
    let k = t.abs().sqrt();
    let m = |a: f32, b: f32| (a + (b - a) * k) as u8;
    Color32::from_rgb(m(grey.0, to.0), m(grey.1, to.1), m(grey.2, to.2))
}

fn label(p: &Painter, pal: &Palette, pos: Pos2, al: Align2, text: String, col: Color32) {
    label_sized(p, pal, pos, al, text, col, 12.0);
}

fn label_sized(p: &Painter, pal: &Palette, pos: Pos2, al: Align2, text: String, col: Color32, size: f32) {
    let g = p.layout_no_wrap(text, FontId::monospace(size), col);
    let r = al.anchor_size(pos, g.size());
    let bg = pal.canvas_bg;
    p.rect_filled(r.expand(2.0), 3.0, Color32::from_rgba_unmultiplied(bg.r(), bg.g(), bg.b(), 215));
    p.galley(r.min, g, col);
}

fn dots(p: &Painter, col: Color32, a: Pos2, b: Pos2, len: f32, off: &mut f32, i: f64, dt: f32, scale: f32) {
    let s = speed(i);
    if s == 0.0 {
        return;
    }
    *off = (*off + s * dt).rem_euclid(SPACING);
    let (dir, mut d) = ((b - a) / len, *off);
    while d <= len {
        p.circle_filled(a + dir * d, (scale * 0.1).clamp(1.5, 4.5), col);
        d += SPACING;
    }
}

/// Dots along a polyline in screen points `g`, moving from its first point to its last when i > 0.
fn dots_along(p: &Painter, col: Color32, g: &[Pos2], off: &mut f32, i: f64, dt: f32, scale: f32) {
    let sp = speed(i);
    if sp == 0.0 || g.len() < 2 {
        return;
    }
    *off = (*off + sp * dt).rem_euclid(SPACING);
    let mut d = *off * scale; // distance (px) of the next dot from the current segment's start
    for w in g.windows(2) {
        let len = w[0].distance(w[1]);
        while d < len {
            p.circle_filled(w[0] + (w[1] - w[0]) * (d / len), (scale * 0.1).clamp(1.5, 4.5), col);
            d += SPACING * scale;
        }
        d -= len;
    }
}

impl Overlay {
    /// `sel`: the selected component, whose pin values are written when `opts.pin_values` is on.
    #[allow(clippy::too_many_arguments)]
    pub fn paint(&mut self, ui: &Ui, view: &CanvasView, c: &Circuit, topology_rev: u64, sim: &Simulator, animate: bool, sel: Option<usize>) {
        if self.rev != Some(topology_rev) || self.graph.is_none() {
            let g = Graph::build(c);
            self.off = vec![0.0; g.edges.len()];
            self.comp_off = vec![];
            self.graph = Some(g);
            self.fresh = true;
            self.rev = Some(topology_rev);
        }
        let Some(gr) = &self.graph else { return };
        let p = ui.painter_at(view.rect);
        let pal = palette(ui.ctx());
        let light = ui.ctx().theme() != egui::Theme::Dark;
        let dotc = dot_color(light);
        let s = view.scale;
        let dt = if animate { ui.input(|i| i.stable_dt).min(0.05) } else { 0.0 };
        let flow = gr.flows(|ci, pi| sim.pin_current(ci, pi));
        // Low-pass for the dot speed (time constant 0.12 s); jump to the value after a rebuild.
        let k = if self.fresh { 1.0 } else { 1.0 - (-(dt as f64) / 0.12).exp() };
        self.sm.resize(flow.len(), 0.0);
        for (m, f) in self.sm.iter_mut().zip(&flow) {
            *m += (f - *m) * k;
        }
        self.sm_comp.resize(gr.pins.len(), 0.0);
        for (m, &(_, ci, pi)) in self.sm_comp.iter_mut().zip(&gr.pins) {
            *m += (sim.pin_current(ci, pi) - *m) * k;
        }
        self.fresh = false;
        let vmax = gr.edges.iter().map(|e| sim.node_voltage(e.node).abs()).fold(0.5, f64::max);
        let sp = |v: usize| view.to_screen(gr.verts[v]);

        for ed in &gr.edges {
            let v = if self.opts.colors { sim.node_voltage(ed.node) } else { 0.0 };
            let hops: Vec<Pos2> = ed.hops.iter().map(|&h| view.to_screen(h)).collect();
            let pts = hop_path(sp(ed.a), sp(ed.b), &hops, s * 0.3);
            p.add(egui::Shape::line(pts, Stroke::new((s * 0.12).clamp(2.0, 4.0), volt_color(v, vmax, light))));
        }
        for (e, ed) in gr.edges.iter().enumerate().filter(|_| self.opts.dots) {
            let len = glen(gr.verts[ed.a], gr.verts[ed.b]);
            if len > 0.0 {
                dots(&p, dotc, sp(ed.a), sp(ed.b), len, &mut self.off[e], self.sm[e], dt, s);
            }
        }

        // Energized relays: blade moved onto NO and coil filled (the editor draws them at rest).
        for (ci, k) in c.components.iter().enumerate().filter(|(ci, k)| matches!(k.kind, Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::RelayDpdt { .. }) && sim.state(*ci) > 0.5) {
            let at = view.to_screen(k.pos);
            let pt = |q: Pt| {
                let (x, y) = turn(q, k.rot);
                at + egui::vec2(x, y) * s
            };
            // Erase the resting blades and their link before drawing the energized ones.
            let erase = Stroke::new((s * 0.07).clamp(1.0, 4.0) * 3.0, pal.canvas_bg);
            let mid = ((PIVOT.0 + TIP_REST.0) / 2.0, (PIVOT.1 + TIP_REST.1) / 2.0);
            let sets = contact_sets(&k.kind);
            for &(dy, ..) in sets {
                p.line_segment([pt(sh(PIVOT, dy)), pt(sh(TIP_REST, dy))], erase);
            }
            match sets {
                [(dy, ..)] => _ = p.line_segment([pt((COIL[1].0 + 0.1, mid.1 + dy)), pt(sh(mid, *dy))], erase),
                [(d0, ..), (d1, ..)] => {
                    p.line_segment([pt((COIL[1].0 + 0.1, 0.0)), pt((mid.0, 0.0))], erase);
                    p.line_segment([pt(sh(mid, *d0)), pt(sh(mid, *d1))], erase);
                }
                _ => {}
            }
            let col = if sel == Some(ci) { pal.selection } else { pal.symbol };
            paint_relay(&p, &k.kind, at, k.rot, s, col, true);
        }

        // Dots through the parts, along the paths their symbols draw.
        if self.opts.dots {
            let mut cur: Vec<Vec<f64>> = c.components.iter().map(|k| vec![0.0; k.pins().len()]).collect();
            for (m, &(_, ci, pi)) in self.sm_comp.iter().zip(&gr.pins) {
                cur[ci][pi] = *m;
            }
            self.comp_off.resize(c.components.len(), vec![]);
            for (ci, k) in c.components.iter().enumerate() {
                let ps = paths(&k.kind, &cur[ci], sim.state(ci) > 0.5);
                let offs = &mut self.comp_off[ci];
                offs.resize(ps.len(), 0.0);
                for ((pts, i), off) in ps.iter().zip(offs.iter_mut()) {
                    let g: Vec<Pos2> = pts.iter().map(|&q| view.origin + egui::vec2(k.pos.0 as f32 + turn(q, k.rot).0, k.pos.1 as f32 + turn(q, k.rot).1) * s).collect();
                    dots_along(&p, dotc, &g, off, *i, dt, s);
                }
            }
        }

        for (ci, k) in c.components.iter().enumerate() {
            let pins = k.pins();
            let center = view.to_screen(k.pos);
            let i0 = sim.pin_current(ci, 0);
            let (lo, hi) = bbox(&k.kind, k.rot);
            let above = center + egui::vec2((lo.x + hi.x) * 0.5 * s, lo.y * s - 4.0); // just over the symbol box
            match &k.kind {
                Kind::Led { color, .. } if i0 > 1e-5 => {
                    let a = ((i0 / 0.01).min(1.0).sqrt() * 190.0) as u8;
                    let (r, g, b) = ((color >> 16) as u8, (color >> 8) as u8, *color as u8);
                    p.circle_filled(center, s * 1.3, Color32::from_rgba_unmultiplied(r, g, b, a));
                }
                Kind::Lamp { ohms, watts } => {
                    let a = ((i0 * i0 * ohms / watts).clamp(0.0, 1.0).sqrt() * 220.0) as u8;
                    p.circle_filled(center, s * 1.3, Color32::from_rgba_unmultiplied(255, 205, 90, a));
                }
                Kind::Fuse { .. } if sim.state(ci) > 0.5 => {
                    let r = s * 0.8;
                    let st = Stroke::new(3.0, pal.error);
                    p.line_segment([center + egui::vec2(-r, -r), center + egui::vec2(r, r)], st);
                    p.line_segment([center + egui::vec2(-r, r), center + egui::vec2(r, -r)], st);
                }
                Kind::DcMotor { .. } => {
                    let txt = state_text(&k.kind, sim.state(ci)).unwrap_or_default();
                    label(&p, &pal, above, Align2::CENTER_BOTTOM, txt, pal.text);
                }
                Kind::Thyristor { .. } | Kind::Triac { .. } | Kind::OptoTriac { .. } if sim.state(ci) > 0.5 => {
                    label(&p, &pal, above, Align2::CENTER_BOTTOM, "passant".into(), pal.ok);
                }
                Kind::Buzzer { .. } | Kind::Speaker { .. } if i0.abs() > 1e-3 => {
                    // Sound waves pulsing outwards; amplitude follows the current.
                    let ph = ui.input(|i| i.time) as f32 * 4.0;
                    let a = ((i0.abs() / 0.05).min(1.0).sqrt() * 200.0) as u8;
                    for n in 0..3 {
                        let r = s * (1.0 + 0.5 * n as f32 + 0.25 * ph.sin());
                        p.circle_stroke(center, r, Stroke::new(2.0, if light { Color32::from_rgba_unmultiplied(0, 90, 200, a / (n + 1)) } else { Color32::from_rgba_unmultiplied(120, 200, 255, a / (n + 1)) }));
                    }
                }
                Kind::NetLabel { name, .. } if !matches!(name.trim(), "GND" | "0") => {
                    label(&p, &pal, above, Align2::CENTER_BOTTOM, format_si(sim.pin_voltage(ci, 0), "V"), pal.value_text);
                }
                Kind::Voltmeter => {
                    let v = sim.pin_voltage(ci, 0) - sim.pin_voltage(ci, 1);
                    label(&p, &pal, above, Align2::CENTER_BOTTOM, format_si(v, "V"), pal.text);
                }
                Kind::Ammeter => label(&p, &pal, above, Align2::CENTER_BOTTOM, format_si(i0, "A"), pal.text),
                Kind::Logic { vhigh, .. } | Kind::DFlipFlop { vhigh } => {
                    let outs: &[usize] = if matches!(k.kind, Kind::DFlipFlop { .. }) { &[2, 3] } else { &[pins.len() - 1] };
                    for &o in outs {
                        let hi = sim.pin_voltage(ci, o) > vhigh / 2.0;
                        let col = if hi { pal.ok } else { pal.value_text };
                        label(&p, &pal, view.to_screen(pins[o]) + egui::vec2(0.5 * s, -0.4 * s), Align2::CENTER_BOTTOM, (hi as u8).to_string(), col);
                    }
                }
                _ => {}
            }
        }

        // "Valeurs sur les broches": V and I beside each pin of the selected part, pushed outwards.
        if let Some((ci, k)) = sel.filter(|_| self.opts.pin_values).and_then(|ci| c.components.get(ci).map(|k| (ci, k))) {
            for (pi, pp) in k.pins().into_iter().enumerate() {
                let d = egui::vec2((pp.0 - k.pos.0) as f32, (pp.1 - k.pos.1) as f32);
                let d = if d.length() > 0.0 { d.normalized() } else { egui::vec2(0.0, -1.0) };
                let side = |x: f32| if x > 0.3 { egui::Align::Min } else if x < -0.3 { egui::Align::Max } else { egui::Align::Center };
                let txt = format!("{}\n{}", fmt_si(sim.pin_voltage(ci, pi), "V"), amps_in(sim.pin_current(ci, pi)));
                label_sized(&p, &pal, view.to_screen(pp) + d * 0.35 * s, Align2([side(d.x), side(d.y)]), txt, pal.value_text, 10.5);
            }
        }

        // Legend.
        let lg = view.rect.left_bottom() + egui::vec2(10.0, -10.0);
        for (n, (t, v)) in [(format!("+{}", fmt_si(vmax, "V")), vmax), ("0 V".into(), 0.0), (format!("−{}", fmt_si(vmax, "V")), -vmax)].into_iter().enumerate().filter(|_| self.opts.colors) {
            let y = lg.y - 16.0 * (2 - n) as f32;
            p.rect_filled(egui::Rect::from_min_size(Pos2::new(lg.x, y - 10.0), egui::vec2(18.0, 4.0)), 1.0, volt_color(v, vmax, light));
            p.text(Pos2::new(lg.x + 24.0, y - 8.0), Align2::LEFT_CENTER, t, FontId::monospace(11.0), pal.text);
        }

        // Hover probe: nearest pin, else nearest wire piece.
        let hover = ui.input(|i| i.pointer.hover_pos()).filter(|m| view.rect.contains(*m) && ui.rect_contains_pointer(view.rect));
        // Hovered component: current arrow along the body + value, and power in the tooltip.
        let mut power = None;
        if let Some(m) = hover.filter(|_| self.opts.arrows) {
            let g = ((m - view.origin) / s).to_pos2();
            let hit = c.components.iter().enumerate().find(|(_, k)| {
                let (lo, hi) = bbox(&k.kind, k.rot);
                let (x, y) = (g.x - k.pos.0 as f32, g.y - k.pos.1 as f32);
                x >= lo.x && x <= hi.x && y >= lo.y && y <= hi.y
            });
            if let Some((ci, k)) = hit {
                let pw: f64 = (0..k.pins().len()).map(|pi| sim.pin_voltage(ci, pi) * sim.pin_current(ci, pi)).sum();
                power = Some((ci, pw));
                let pins = k.pins();
                let i0 = sim.pin_current(ci, 0);
                if pins.len() == 2 && i0.abs() > 1e-9 {
                    // pin_current is the current entering pin 0, i.e. flowing pin 0 -> pin 1.
                    let (a, b) = (view.to_screen(pins[0]), view.to_screen(pins[1]));
                    let (from, to) = if i0 > 0.0 { (a, b) } else { (b, a) };
                    let mid = from + (to - from) * 0.5;
                    let d = (to - from).normalized();
                    let st = Stroke::new(2.5, pal.accent);
                    p.arrow(mid - d * 0.5 * s, d * s, st);
                    label(&p, &pal, mid + egui::vec2(0.0, 0.6 * s), Align2::CENTER_TOP, fmt_si(i0.abs(), "A"), pal.accent);
                }
            }
        }
        let Some(m) = hover else { return };
        let g = ((m - view.origin) / s).to_pos2();
        let d = |q: Pos2| q.distance(g);
        let pin = gr.pins.iter().map(|&(v, ci, pi)| (d(Pos2::new(gr.verts[v].0 as f32, gr.verts[v].1 as f32)), ci, pi)).min_by(|a, b| a.0.total_cmp(&b.0)).filter(|x| x.0 < 0.4);
        let text = if let Some((_, ci, pi)) = pin {
            let k = &c.components[ci];
            let name = pin_names(&k.kind).swap_remove(pi);
            format!("{} · {name} : {}", if k.label.is_empty() { k.kind.name() } else { &k.label }, pin_reading(sim.pin_voltage(ci, pi), sim.pin_current(ci, pi)))
        } else {
            let seg = |q: Pos2, r: Pos2| {
                let (dx, dy) = (r.x - q.x, r.y - q.y);
                let l2 = dx * dx + dy * dy;
                let t = if l2 == 0.0 { 0.0 } else { (((g.x - q.x) * dx + (g.y - q.y) * dy) / l2).clamp(0.0, 1.0) };
                d(Pos2::new(q.x + t * dx, q.y + t * dy))
            };
            let g2 = |v: usize| Pos2::new(gr.verts[v].0 as f32, gr.verts[v].1 as f32);
            let Some((e, _)) = gr.edges.iter().enumerate().map(|(e, ed)| (e, seg(g2(ed.a), g2(ed.b)))).filter(|x| x.1 < 0.3).min_by(|a, b| a.1.total_cmp(&b.1)) else {
                // Not on a wire: component body tooltip (power).
                let Some((ci, pw)) = power else { return };
                let k = &c.components[ci];
                let text = format!("{} : P = {} ; I = {}", if k.label.is_empty() { k.kind.name() } else { &k.label }, fmt_si(pw, "W"), fmt_si(sim.pin_current(ci, 0), "A"));
                label(&p, &pal, m + egui::vec2(14.0, 22.0), Align2::LEFT_TOP, text, pal.text);
                return;
            };
            format!("Fil : {} ; {}", fmt_si(sim.node_voltage(gr.edges[e].node), "V"), fmt_si(flow[e].abs(), "A"))
        };
        label(&p, &pal, m + egui::vec2(14.0, 22.0), Align2::LEFT_TOP, text, pal.text);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use circuit::{Component, Wire};

    fn res(pos: Pos) -> Component {
        Component { kind: Kind::Resistor { ohms: 1.0 }, pos, rot: 0, label: String::new(), part: None, rating: Default::default(), heatsink: None }
    }
    fn w(a: Pos, b: Pos) -> Wire {
        Wire { a, b }
    }

    /// Flows for the given pin currents (entering the part), then asserts KCL at every vertex.
    fn flows_kcl(c: &Circuit, cur: &[(usize, usize, f64)]) -> (Graph, Vec<f64>) {
        let g = Graph::build(c);
        let f = g.flows(|ci, pi| cur.iter().find(|x| x.0 == ci && x.1 == pi).map_or(0.0, |x| x.2));
        let mut net = vec![0.0; g.verts.len()];
        for (e, ed) in g.edges.iter().enumerate() {
            net[ed.a] -= f[e];
            net[ed.b] += f[e];
        }
        for &(v, ci, pi) in &g.pins {
            net[v] -= cur.iter().find(|x| x.0 == ci && x.1 == pi).map_or(0.0, |x| x.2); // inflow minus outflow = current into the part
        }
        for (v, n) in net.iter().enumerate() {
            assert!(n.abs() < 1e-9, "KCL broken at vertex {v} {:?}: {n}", g.verts[v]);
        }
        (g, f)
    }

    #[test]
    fn tree_carries_full_current() {
        let c = Circuit { components: vec![res((0, 0)), res((8, 0))], wires: vec![w((2, 0), (6, 0))] };
        // 1 A flows out of R0 pin 1 into R1 pin 0.
        let (g, f) = flows_kcl(&c, &[(0, 1, -1.0), (1, 0, 1.0)]);
        assert_eq!(f.len(), g.edges.len());
        assert!((f[0].abs() - 1.0).abs() < 1e-9, "{f:?}");
    }

    #[test]
    fn loop_shares_current() {
        // Two parallel routes between (2,0) and (6,0): direct, and a detour via y=4.
        let c = Circuit {
            components: vec![res((0, 0)), res((8, 0))],
            wires: vec![w((2, 0), (6, 0)), w((2, 0), (2, 4)), w((2, 4), (6, 4)), w((6, 4), (6, 0))],
        };
        let (g, f) = flows_kcl(&c, &[(0, 1, -1.0), (1, 0, 1.0)]);
        // Direct (length 4) vs detour (length 12): 3/4 and 1/4 of the current.
        let direct = g.edges.iter().position(|e| g.verts[e.a].1 == 0 && g.verts[e.b].1 == 0 && g.verts[e.a].0 >= 2 && g.verts[e.b].0 <= 6).unwrap();
        assert!((f[direct].abs() - 0.75).abs() < 1e-9, "{f:?}");
        assert!(f.iter().filter(|x| x.abs() < 1e-9).count() == 0, "a loop edge shows no current: {f:?}");
    }

    #[test]
    fn t_junction_splits_and_balances() {
        // Trunk (0,4)-(8,4) fed by R0 at its left end; a branch wire from (4,4) up to R1 pin and one down.
        let c = Circuit {
            components: vec![res((-2, 4)), res((4, -2)), res((4, 10))], // pins (-4,4)(0,4) | (2,-2)(6,-2) | (2,10)(6,10)
            wires: vec![w((0, 4), (8, 4)), w((4, 4), (4, 0)), w((4, 0), (2, 0)), w((2, 0), (2, -2)), w((4, 4), (4, 8)), w((4, 8), (2, 8)), w((2, 8), (2, 10))],
        };
        // 1 A into the trunk from R0's pin 1; 0.4 A leaves into R1 pin 0 and 0.6 A into R2 pin 0.
        let (_g, _f) = flows_kcl(&c, &[(0, 1, -1.0), (1, 0, 0.4), (2, 0, 0.6)]);
    }

    #[test]
    fn crossing_wires_are_not_connected() {
        // Horizontal and vertical wires crossing at (4,4); each with its own source/sink.
        let c = Circuit {
            components: vec![res((-2, 4)), res((10, 4)), res((4, -2)), res((4, 10))],
            wires: vec![w((0, 4), (8, 4)), w((4, 0), (4, 8))],
        };
        let g = Graph::build(&c);
        let cur = [(0, 1, -1.0), (1, 0, 1.0)];
        let f = g.flows(|ci, pi| cur.iter().find(|x| x.0 == ci && x.1 == pi).map_or(0.0, |x| x.2));
        for (e, ed) in g.edges.iter().enumerate() {
            if g.verts[ed.a].0 == 4 && g.verts[ed.b].0 == 4 {
                assert!(f[e].abs() < 1e-12, "current leaked through a plain crossing");
            }
        }
        assert_eq!(crossings(&c), vec![(1, (4, 4))]);
    }

    #[test]
    fn labels_link_zones_without_wires() {
        // Two nets joined only by same-named labels: current still has a path, KCL holds.
        let lbl = |n: &str, pos| Component { kind: Kind::NetLabel { name: n.into(), dir: Default::default() }, pos, rot: 0, label: String::new(), part: None, rating: Default::default(), heatsink: None };
        let c = Circuit { components: vec![res((0, 0)), res((20, 0)), lbl("A", (2, 0)), lbl("A", (18, 0))], wires: vec![] };
        let g = Graph::build(&c);
        assert!(g.edges.is_empty());
        // Both labels link to the net's hub; those two hidden links carry the whole 1 A, the others nothing.
        let mut inj = vec![0.0; g.solver.nv];
        for &(v, ci, pi) in &g.pins {
            inj[v] -= match (ci, pi) {
                (0, 1) => -1.0,
                (1, 0) => 1.0,
                _ => 0.0,
            };
        }
        let f = g.solver.flows(&inj);
        assert_eq!(f.iter().filter(|f| (f.abs() - 1.0).abs() < 1e-9).count(), 2, "{f:?}");
        assert_eq!(f.iter().filter(|f| f.abs() < 1e-9).count(), f.len() - 2, "{f:?}");
    }

    #[test]
    fn crossing_detection() {
        let one = |ws: Vec<Wire>| crossings(&Circuit { components: vec![], wires: ws });
        // Plain crossing: the later wire gets the hop.
        assert_eq!(one(vec![w((0, 2), (4, 2)), w((2, 0), (2, 4))]), vec![(1, (2, 2))]);
        assert_eq!(one(vec![w((2, 0), (2, 4)), w((0, 2), (4, 2))]), vec![(1, (2, 2))]);
        // T-junction and shared endpoint do not hop.
        assert!(one(vec![w((0, 2), (4, 2)), w((2, 2), (2, 4))]).is_empty());
        assert!(one(vec![w((0, 2), (2, 2)), w((2, 2), (2, 4))]).is_empty());
        // Parallel wires and a pin at the crossing point do not hop.
        assert!(one(vec![w((0, 2), (4, 2)), w((0, 3), (4, 3))]).is_empty());
        let pin = Circuit { components: vec![res((0, 2))], wires: vec![w((-1, 2), (4, 2)), w((2, 0), (2, 4))] };
        assert!(crossings(&pin).is_empty());
    }

    #[test]
    fn hop_stays_on_its_wire() {
        let pts = hop_path(Pos2::new(0.0, 0.0), Pos2::new(40.0, 0.0), &[Pos2::new(20.0, 0.0)], 6.0);
        assert_eq!((pts[0], *pts.last().unwrap()), (Pos2::new(0.0, 0.0), Pos2::new(40.0, 0.0)));
        assert!(pts.iter().all(|p| p.x >= 0.0 && p.x <= 40.0 && p.y <= 1e-4 && p.y >= -6.01), "{pts:?}");
    }

    // ---- Physics invariants of the animated current, on real simulations ----

    fn part(kind: Kind, pos: Pos, rot: u8) -> Component {
        Component { kind, pos, rot, label: String::new(), part: None, rating: Default::default(), heatsink: None }
    }
    fn dc(v: f64) -> Kind {
        Kind::VoltageSource { wave: circuit::Waveform::Dc, vpp: 0.0, offset: v, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
    }
    fn rail(wave: circuit::Waveform, vpp: f64, offset: f64) -> Kind {
        Kind::Rail { wave, vpp, offset, freq: 1000.0, duty: 0.5, phase_deg: 0.0 }
    }
    fn label(name: &str, pos: Pos) -> Component {
        part(Kind::NetLabel { name: name.into(), dir: Default::default() }, pos, 0)
    }

    /// Circuit from (kind, net per pin): every pin goes by its own stub to a per-net bus (same layout
    /// as the simulator tests), so wires have T-junctions and plain crossings everywhere.
    fn ckt(parts: &[(Kind, &[&str])]) -> Circuit {
        let mut c = Circuit::default();
        let mut nets: Vec<&str> = vec![];
        let mut ups: Vec<Vec<i32>> = vec![];
        let mut downs: Vec<Vec<i32>> = vec![];
        for (i, (k, names)) in parts.iter().enumerate() {
            let comp = part(k.clone(), (40 * i as i32, 0), 0);
            for (j, (p, name)) in comp.pins().into_iter().zip(names.iter()).enumerate() {
                let ni = nets.iter().position(|n| n == name).unwrap_or_else(|| {
                    nets.push(name);
                    ups.push(vec![]);
                    downs.push(vec![]);
                    nets.len() - 1
                });
                let (ybus, list) = if p.1 <= 0 { (-20 - 2 * ni as i32, &mut ups[ni]) } else { (20 + 2 * ni as i32, &mut downs[ni]) };
                let xc = p.0 + (p.0 - comp.pos.0).signum() * (6 + j as i32);
                if xc != p.0 {
                    c.wires.push(w(p, (xc, p.1)));
                }
                c.wires.push(w((xc, p.1), (xc, ybus)));
                list.push(xc);
            }
            c.components.push(comp);
        }
        for ni in 0..nets.len() {
            let xl = -30 - 2 * ni as i32;
            let (yu, yd) = (-20 - 2 * ni as i32, 20 + 2 * ni as i32);
            c.wires.push(w((xl, yu), (xl, yd)));
            for (list, y) in [(&ups[ni], yu), (&downs[ni], yd)] {
                if let Some(&mx) = list.iter().max() {
                    c.wires.push(w((xl, y), (mx, y)));
                }
            }
        }
        c
    }

    /// Asserts, for one solved instant: pin currents of each part sum to 0 (except implicit-supply
    /// parts), passive two-pin parts conduct from + to −, and the drawn wire flows obey KCL at every
    /// vertex and carry exactly the current the pins impose on every wire that is a bridge.
    fn check_physics(name: &str, c: &Circuit, sim: &Simulator, g: &Graph) {
        let pin_i = |ci: usize, pi: usize| sim.pin_current(ci, pi);
        let imax = c.components.iter().enumerate().flat_map(|(ci, k)| (0..k.pins().len()).map(move |pi| (ci, pi))).map(|(ci, pi)| pin_i(ci, pi).abs()).fold(0.0, f64::max);
        // Newton stops at reltol 1e-4 on voltages: KCL in the solution holds to ~1e-4 of the largest
        // current (op-amp outputs amplify it most), and GMIN (1e-12 S from each node to ground) leaks a
        // bit. Allow 0.1 % (invisible: dot speed is logarithmic) plus the leak and 0.1 nA, 10x under the
        // 1 nA dot threshold.
        const REL: f64 = 1e-3;
        let leak = 1e-12 * (0..c.netlist().node_count).map(|n| sim.node_voltage(n).abs()).sum::<f64>() + 1e-10;
        let tol = REL * imax + leak;
        for (ci, k) in c.components.iter().enumerate() {
            let n = k.pins().len();
            // Per pin group, so the dots drawn through the part balance too (each winding, coil, contact).
            for grp in 0..2 {
                let sum: f64 = (0..n).filter(|&pi| pin_group(&k.kind, pi) == grp).map(|pi| pin_i(ci, pi)).sum();
                assert!(sim::implicit_ground(&k.kind) || sum.abs() <= tol, "{name}: {} #{ci} pin currents of group {grp} sum to {sum:e}", k.kind.name());
            }
            // The dots drawn through the part balance too: what enters at each pin goes into its paths,
            // and every junction inside the symbol passes on what it receives.
            if !sim::implicit_ground(&k.kind) {
                let cur: Vec<f64> = (0..n).map(|pi| pin_i(ci, pi)).collect();
                let key = |q: Pt| ((q.0 * 1e3).round() as i32, (q.1 * 1e3).round() as i32);
                let mut bal: HashMap<(i32, i32), f64> = HashMap::new();
                for (pts, i) in paths(&k.kind, &cur, sim.state(ci) > 0.5) {
                    *bal.entry(key(pts[0])).or_default() += i;
                    *bal.entry(key(*pts.last().unwrap())).or_default() -= i;
                }
                for (pi, &o) in k.kind.pin_offsets().iter().enumerate() {
                    *bal.entry(key((o.0 as f32, o.1 as f32))).or_default() -= cur[pi];
                }
                for (q, b) in bal {
                    assert!(b.abs() <= tol, "{name}: {} #{ci} paths unbalanced by {b:e} A at {q:?} (t {})", k.kind.name(), sim.time());
                }
            }
            let passive = matches!(
                k.kind,
                Kind::Resistor { .. } | Kind::Lamp { .. } | Kind::Buzzer { .. } | Kind::Speaker { .. } | Kind::Fuse { .. } | Kind::Ldr { .. } | Kind::Thermistor { .. }
                    | Kind::Switch { .. } | Kind::PushButton { .. } | Kind::Diode { .. } | Kind::Led { .. } | Kind::Zener { .. } | Kind::Schottky { .. }
            );
            if passive {
                let p = pin_i(ci, 0) * (sim.pin_voltage(ci, 0) - sim.pin_voltage(ci, 1));
                assert!(p >= -1e-15, "{name}: {} #{ci} conducts against its voltage drop ({p:e} W)", k.kind.name());
            }
        }
        let f = g.flows(pin_i);
        let nv = g.verts.len();
        // Current leaving the drawn wires at each vertex: into parts through pins.
        let mut out = vec![0.0; nv];
        for &(v, ci, pi) in &g.pins {
            out[v] += pin_i(ci, pi);
        }
        // Junctions: where a net may leave its drawn wires for another island (labels, grounds).
        let mut junction = vec![false; nv];
        for &(v, ci, _) in &g.pins {
            junction[v] |= matches!(c.components[ci].kind, Kind::NetLabel { .. } | Kind::Ground);
        }
        let mut uf: Vec<usize> = (0..nv).collect();
        for e in &g.edges {
            let (ra, rb) = (uf_find(&mut uf, e.a), uf_find(&mut uf, e.b));
            uf[ra] = rb;
        }
        let mut island: HashMap<usize, Vec<usize>> = HashMap::new();
        for v in 0..nv {
            island.entry(uf_find(&mut uf, v)).or_default().push(v);
        }
        for vs in island.values() {
            // Whatever the island's pins do not balance goes through its junctions.
            let js: Vec<usize> = vs.iter().copied().filter(|&v| junction[v]).collect();
            let excess: f64 = vs.iter().map(|&v| out[v]).sum();
            if js.is_empty() {
                assert!(excess.abs() <= tol, "{name}: island at {:?} has no junction yet {excess:e} A is unbalanced (imax {imax:e}, leak {leak:e}, t {})", g.verts[vs[0]], sim.time());
            }
            let mut absorb = vec![0.0; nv]; // current leaving the island at v besides the pins
            let mut slack = vec![0.0; nv]; // the overlay spreads round-off over the island's pins, not the junction
            if js.len() == 1 {
                absorb[js[0]] = -excess;
                slack[js[0]] = vs.iter().map(|&v| out[v].abs()).sum::<f64>();
            }
            // KCL at every non-junction vertex (and at the junction of a one-junction island).
            for &v in vs.iter().filter(|&&v| !junction[v] || js.len() == 1) {
                let flow_in: f64 = g.edges.iter().zip(&f).map(|(e, &x)| if e.b == v { x } else if e.a == v { -x } else { 0.0 }).sum();
                assert!((flow_in - out[v] - absorb[v]).abs() <= tol, "{name}: KCL broken at {:?}: in {flow_in:e}, into parts {:e}, out by junction {:e}", g.verts[v], out[v], absorb[v]);
            }
            if js.len() > 1 {
                continue; // several junctions: how the current splits between them is not fixed by the pins
            }
            // Bridges: the current is fixed by what the pins on the far side draw.
            for (e, ed) in g.edges.iter().enumerate().filter(|(_, ed)| vs.contains(&ed.a)) {
                let mut seen = vec![false; nv];
                let mut stack = vec![ed.a];
                seen[ed.a] = true;
                while let Some(v) = stack.pop() {
                    for (k, x) in g.edges.iter().enumerate().filter(|&(k, _)| k != e) {
                        for (p, q) in [(x.a, x.b), (x.b, x.a)] {
                            if p == v && !seen[q] {
                                seen[q] = true;
                                stack.push(q);
                            }
                        }
                        let _ = k;
                    }
                }
                if seen[ed.b] {
                    continue; // on a wire loop
                }
                let want: f64 = -(0..nv).filter(|&v| seen[v]).map(|v| out[v] + absorb[v]).sum::<f64>();
                // Round-off is only spread over pins that carry current, so a wire to idle pins stays at the
                // GMIN leak level, far below the 1 nA dot threshold.
                let side: f64 = g.pins.iter().filter(|p| seen[p.0]).map(|p| pin_i(p.1, p.2).abs()).sum::<f64>() + (0..nv).filter(|&v| seen[v]).map(|v| slack[v]).sum::<f64>();
                assert!((f[e] - want).abs() <= REL * side + leak, "{name}: wire {:?}->{:?} carries {:e} A, the pins say {want:e} A", g.verts[ed.a], g.verts[ed.b], f[e]);
            }
        }
    }

    /// Simulates `c` for a while and checks the invariants at several instants.
    fn check_run(name: &str, c: &Circuit, dt: f64) {
        let mut sim = Simulator::new(c).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        let g = Graph::build(c);
        check_physics(name, c, &sim, &g);
        for _ in 0..400 {
            sim.step(dt).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            check_physics(name, c, &sim, &g);
        }
    }

    #[test]
    fn idle_wire_stays_dark_while_the_opamp_switches() {
        // Non-inverting amp: the generator feeds only the op-amp input, so its return wire carries
        // nothing; the op-amp's large output current must not leak its round-off onto that wire.
        let c: Circuit = serde_json::from_str(crate::app::EXAMPLES[3].1).unwrap();
        let mut sim = Simulator::new(&c).unwrap();
        let g = Graph::build(&c);
        let e = g.edges.iter().position(|ed| g.verts[ed.a] == (0, 2) && g.verts[ed.b] == (0, 9)).expect("V1 − to ground wire");
        for _ in 0..3000 {
            sim.step(1e-6).unwrap();
            let f = g.flows(|ci, pi| sim.pin_current(ci, pi));
            assert!(speed(f[e]) == 0.0, "dots on the idle generator wire: {:e} A at t = {}", f[e], sim.time());
        }
    }

    #[test]
    fn current_follows_physics_in_every_example() {
        for (name, json) in crate::app::EXAMPLES {
            let c: Circuit = serde_json::from_str(json).unwrap();
            check_run(name, &c, 2.5e-5);
        }
    }

    /// Series loop: source + R + lamp, wires on every side, ground on a corner.
    fn series_loop() -> Circuit {
        Circuit {
            components: vec![
                part(dc(9.0), (0, 0), 1), // + (0,-2), − (0,2)
                part(Kind::Resistor { ohms: 100.0 }, (4, -4), 0),
                part(Kind::Lamp { ohms: 50.0, watts: 1.0 }, (8, 0), 1),
                part(Kind::Ground, (4, 4), 0),
            ],
            wires: vec![w((0, -2), (0, -4)), w((0, -4), (2, -4)), w((6, -4), (8, -4)), w((8, -4), (8, -2)), w((8, 2), (8, 4)), w((8, 4), (0, 4)), w((0, 4), (0, 2))],
        }
    }

    #[test]
    fn series_loop_same_current_everywhere() {
        let c = series_loop();
        check_run("series loop", &c, 1e-4);
        let sim = Simulator::new(&c).unwrap();
        let g = Graph::build(&c);
        let f = g.flows(|ci, pi| sim.pin_current(ci, pi));
        let i = 9.0 / 150.0;
        for (e, ed) in g.edges.iter().enumerate() {
            assert!((f[e].abs() - i).abs() < 1e-9, "wire {:?}->{:?}: {} A", g.verts[ed.a], g.verts[ed.b], f[e]);
        }
        // Conventional direction: out of the + terminal, up the left side then right along the top.
        let top = g.edges.iter().position(|e| g.verts[e.a] == (0, -2) || g.verts[e.b] == (0, -2)).unwrap();
        let up = if g.verts[g.edges[top].a] == (0, -2) { f[top] } else { -f[top] };
        assert!(up > 0.0, "current enters the + terminal: {up}");
        assert!(sim.pin_current(0, 0) < 0.0 && sim.pin_current(1, 0) > 0.0 && sim.pin_current(2, 0) > 0.0);
    }

    #[test]
    fn parallel_branches_t_junctions_and_wire_loops() {
        // Source feeding two resistors in parallel; R3's pin sits in the middle of the top wire;
        // R1 and R2 share a pin with no wire; a redundant wire loop on the return path.
        let c = Circuit {
            components: vec![
                part(dc(5.0), (0, 0), 1),                              // (0,-2) (0,2)
                part(Kind::Resistor { ohms: 1e3 }, (10, -6), 1),       // (10,-8) (10,-4)
                part(Kind::Resistor { ohms: 2e3 }, (10, -2), 1),       // (10,-4) (10,0): shares (10,-4) with R1
                part(Kind::Resistor { ohms: 470.0 }, (6, -6), 1),      // (6,-8) on the top wire, (6,-4)
                part(Kind::Ground, (0, 6), 0),
                part(Kind::Led { vf: 2.0, color: 0xff0000 }, (8, 2), 0), // (6,2) (10,2)
            ],
            wires: vec![
                w((0, -2), (0, -8)),
                w((0, -8), (10, -8)),
                w((6, -4), (6, 2)),
                w((10, 0), (10, 2)),
                w((10, 2), (10, 6)),
                w((10, 6), (0, 6)),
                w((0, 6), (0, 2)),
                w((10, 6), (10, 8)), // wire loop around the ground corner
                w((10, 8), (0, 8)),
                w((0, 8), (0, 6)),
            ],
        };
        check_run("parallel", &c, 1e-4);
    }

    #[test]
    fn label_joined_islands_carry_the_current_to_the_labels() {
        // Island 1: source + R1 to label "A" (and a GND label). Island 2: label "A" -> R2 -> ground symbol.
        let c = Circuit {
            components: vec![
                part(dc(10.0), (0, 0), 1), // (0,-2) (0,2)
                part(Kind::Resistor { ohms: 1e3 }, (4, -4), 0), // (2,-4) (6,-4)
                label("A", (10, -4)),
                label("GND", (4, 4)),
                label("A", (30, -4)),
                part(Kind::Resistor { ohms: 1e3 }, (34, 0), 1), // (34,-2) (34,2)
                part(Kind::Ground, (34, 6), 0),
            ],
            wires: vec![w((0, -2), (0, -4)), w((0, -4), (2, -4)), w((6, -4), (10, -4)), w((0, 2), (0, 4)), w((0, 4), (4, 4)), w((30, -4), (34, -4)), w((34, -4), (34, -2)), w((34, 2), (34, 6))],
        };
        check_run("labels", &c, 1e-4);
        let sim = Simulator::new(&c).unwrap();
        let g = Graph::build(&c);
        let f = g.flows(|ci, pi| sim.pin_current(ci, pi));
        assert!(f.iter().all(|x| (x.abs() - 5e-3).abs() < 1e-9), "every wire carries the 5 mA: {f:?}");
    }

    #[test]
    fn multi_pin_parts_and_rails() {
        use circuit::Waveform::*;
        let cases: Vec<(&str, Circuit)> = vec![
            ("npn", ckt(&[(dc(10.0), &["vcc", "0"]), (Kind::Resistor { ohms: 1e3 }, &["vcc", "c"]), (Kind::Resistor { ohms: 1e5 }, &["vcc", "b"]), (Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, &["c", "b", "0"]), (Kind::Ground, &["0"])])),
            ("opamp", ckt(&[(Kind::VoltageSource { wave: Sine, vpp: 2.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 }, &["in", "0"]), (Kind::OpAmp { gain: 1e5, vpos: 15.0, vneg: -15.0 }, &["in", "fb", "out"]), (Kind::Resistor { ohms: 1e3 }, &["out", "fb"]), (Kind::Resistor { ohms: 1e3 }, &["fb", "0"]), (Kind::Resistor { ohms: 1e3 }, &["out", "0"]), (Kind::Ground, &["0"])])),
            ("555", ckt(&[(dc(9.0), &["vcc", "0"]), (Kind::Timer555, &["0", "th", "out", "vcc", "ctl", "th", "dis", "vcc"]), (Kind::Resistor { ohms: 1e3 }, &["vcc", "dis"]), (Kind::Resistor { ohms: 1e4 }, &["dis", "th"]), (Kind::Capacitor { farads: 1e-7 }, &["th", "0"]), (Kind::Resistor { ohms: 470.0 }, &["out", "0"]), (Kind::Ground, &["0"])])),
            ("bridge", ckt(&[(Kind::VoltageSource { wave: Sine, vpp: 20.0, offset: 0.0, freq: 100.0, duty: 0.5, phase_deg: 0.0 }, &["ac1", "ac2"]), (Kind::Bridge, &["ac1", "ac2", "p", "0"]), (Kind::Resistor { ohms: 1e3 }, &["p", "0"]), (Kind::Ground, &["0"])])),
            ("relay", ckt(&[(dc(12.0), &["v", "0"]), (Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, &["v", "0", "v", "l"]), (Kind::Lamp { ohms: 100.0, watts: 2.0 }, &["l", "0"]), (Kind::Ground, &["0"])])),
            ("transformer", ckt(&[(Kind::VoltageSource { wave: Sine, vpp: 20.0, offset: 0.0, freq: 100.0, duty: 0.5, phase_deg: 0.0 }, &["p", "0"]), (Kind::Transformer { lp: 0.1, ratio: 0.5 }, &["p", "0", "s", "0"]), (Kind::Resistor { ohms: 100.0 }, &["s", "0"]), (Kind::Ground, &["0"])])),
            ("dc rail + led", ckt(&[(rail(Dc, 0.0, 5.0), &["vcc"]), (Kind::Resistor { ohms: 330.0 }, &["vcc", "a"]), (Kind::Led { vf: 2.0, color: 0xff0000 }, &["a", "0"]), (Kind::Ground, &["0"])])),
            ("sine rail + rc", ckt(&[(rail(Sine, 10.0, 0.0), &["in"]), (Kind::Resistor { ohms: 1e3 }, &["in", "out"]), (Kind::Capacitor { farads: 1.6e-7 }, &["out", "0"]), (Kind::Ground, &["0"])])),
            ("spdt relay", ckt(&[(dc(12.0), &["v", "0"]), (Kind::RelaySpdt { coil_ohms: 400.0, pull_in: 3.5 }, &["v", "0", "v", "no", "nc"]), (Kind::Resistor { ohms: 100.0 }, &["no", "0"]), (Kind::Resistor { ohms: 100.0 }, &["nc", "0"]), (Kind::Ground, &["0"])])),
            ("dpdt relay at rest", ckt(&[(dc(1.0), &["c", "0"]), (dc(12.0), &["v", "0"]), (Kind::RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching: false }, &["c", "0", "v", "a", "b", "v", "d", "e"]), (Kind::Resistor { ohms: 100.0 }, &["a", "0"]), (Kind::Resistor { ohms: 200.0 }, &["b", "0"]), (Kind::Resistor { ohms: 300.0 }, &["d", "0"]), (Kind::Resistor { ohms: 400.0 }, &["e", "0"]), (Kind::Ground, &["0"])])),
            ("dpdt relay energized", ckt(&[(dc(12.0), &["v", "0"]), (Kind::RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching: false }, &["v", "0", "v", "a", "b", "v", "d", "e"]), (Kind::Resistor { ohms: 100.0 }, &["a", "0"]), (Kind::Resistor { ohms: 200.0 }, &["b", "0"]), (Kind::Resistor { ohms: 300.0 }, &["d", "0"]), (Kind::Resistor { ohms: 400.0 }, &["e", "0"]), (Kind::Ground, &["0"])])),
            ("center tap", ckt(&[(Kind::VoltageSource { wave: Sine, vpp: 20.0, offset: 0.0, freq: 100.0, duty: 0.5, phase_deg: 0.0 }, &["p", "0"]), (Kind::CenterTapTransformer { lp: 0.1, ratio: 0.5 }, &["p", "0", "s1", "ct", "s2"]), (Kind::Resistor { ohms: 100.0 }, &["s1", "ct"]), (Kind::Resistor { ohms: 220.0 }, &["s2", "ct"]), (Kind::Ground, &["0"])])),
            ("optocoupler", ckt(&[(dc(5.0), &["a", "0"]), (Kind::Resistor { ohms: 380.0 }, &["a", "an"]), (dc(10.0), &["vc", "0"]), (Kind::Resistor { ohms: 1e3 }, &["vc", "c"]), (Kind::Optocoupler { ctr: 0.5 }, &["an", "0", "c", "0"]), (Kind::Ground, &["0"])])),
            ("nmos", ckt(&[(dc(10.0), &["v", "0"]), (Kind::Resistor { ohms: 1e3 }, &["v", "d"]), (dc(5.0), &["g", "0"]), (Kind::NMos { vth: 2.0, k: 0.02, lambda: 0.0 }, &["d", "g", "0"]), (Kind::Ground, &["0"])])),
            ("regulator", ckt(&[(dc(12.0), &["v", "0"]), (Kind::Regulator { vout: 5.0, dropout: 2.0, iq: 1e-3 }, &["v", "0", "o"]), (Kind::Resistor { ohms: 100.0 }, &["o", "0"]), (Kind::Ground, &["0"])])),
            ("pot + speaker", ckt(&[(Kind::VoltageSource { wave: Sine, vpp: 2.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 }, &["a", "0"]), (Kind::Potentiometer { ohms: 1e3, pos: 0.3 }, &["a", "0", "w"]), (Kind::Speaker { ohms: 8.0 }, &["w", "0"]), (Kind::Ground, &["0"])])),
            ("spdt switch + varistor", ckt(&[(dc(9.0), &["v", "0"]), (Kind::SwitchSpdt { to_b: true }, &["v", "a", "b"]), (Kind::Resistor { ohms: 100.0 }, &["b", "0"]), (Kind::Varistor { volts: 430.0 }, &["v", "0"]), (Kind::Ground, &["0"])])),
            ("negative regulator", ckt(&[(dc(-12.0), &["v", "0"]), (Kind::Regulator { vout: -5.0, dropout: 2.0, iq: 1e-3 }, &["v", "0", "o"]), (Kind::Resistor { ohms: 100.0 }, &["o", "0"]), (Kind::Ground, &["0"])])),
            ("tl431", ckt(&[(dc(12.0), &["v", "0"]), (Kind::Resistor { ohms: 1e3 }, &["v", "k"]), (Kind::ShuntRef { vref: 2.495 }, &["k", "0", "r"]), (Kind::Resistor { ohms: 1e4 }, &["k", "r"]), (Kind::Resistor { ohms: 1e4 }, &["r", "0"]), (Kind::Ground, &["0"])])),
            ("buck", ckt(&[(dc(12.0), &["v", "0"]), (Kind::BuckRegulator { vout: 5.0, eff: 0.85 }, &["v", "0", "o"]), (Kind::Resistor { ohms: 10.0 }, &["o", "0"]), (Kind::Ground, &["0"])])),
            ("lm35", ckt(&[(dc(5.0), &["v", "0"]), (Kind::TempSensor { temp_c: 40.0 }, &["v", "o", "0"]), (Kind::Resistor { ohms: 1e3 }, &["o", "0"]), (Kind::Ground, &["0"])])),
            ("opto-triac", ckt(&[(dc(5.0), &["a", "0"]), (Kind::Resistor { ohms: 220.0 }, &["a", "an"]), (Kind::VoltageSource { wave: Sine, vpp: 40.0, offset: 0.0, freq: 50.0, duty: 0.5, phase_deg: 0.0 }, &["ac", "0"]), (Kind::Resistor { ohms: 1e3 }, &["ac", "mt2"]), (Kind::OptoTriac { ift: 10e-3 }, &["an", "0", "0", "mt2"]), (Kind::Ground, &["0"])])),
            ("esr + slow fuse", ckt(&[(dc(9.0), &["v", "0"]), (Kind::Fuse { amps: 1.0, slow: true }, &["v", "f"]), (Kind::Resistor { ohms: 100.0 }, &["f", "c"]), (Kind::Electrolytic { farads: 1e-5, esr: 0.5 }, &["c", "0"]), (Kind::Ground, &["0"])])),
            ("clock + gate", ckt(&[(Kind::Clock { freq: 1000.0, vhigh: 5.0 }, &["ck"]), (Kind::Logic { gate: circuit::Gate::Not, vhigh: 5.0 }, &["ck", "n"]), (Kind::Resistor { ohms: 1e3 }, &["n", "0"]), (Kind::Resistor { ohms: 1e3 }, &["ck", "0"]), (Kind::Ground, &["0"])])),
        ];
        for (name, c) in &cases {
            check_run(name, c, 2.5e-5);
        }
    }

    fn sine(vpp: f64, freq: f64) -> Kind {
        Kind::VoltageSource { wave: circuit::Waveform::Sine, vpp, offset: 0.0, freq, duty: 0.5, phase_deg: 0.0 }
    }

    #[test]
    fn bridge_dots_follow_the_two_conducting_diodes() {
        let c = ckt(&[(sine(20.0, 100.0), &["ac1", "ac2"]), (Kind::Bridge, &["ac1", "ac2", "p", "0"]), (Kind::Resistor { ohms: 1e3 }, &["p", "0"]), (Kind::Ground, &["0"])]);
        let mut sim = Simulator::new(&c).unwrap();
        let (mut pos, mut neg) = (0, 0);
        for _ in 0..800 {
            sim.step(2.5e-5).unwrap(); // two periods
            let cur: Vec<f64> = (0..4).map(|pi| sim.pin_current(1, pi)).collect();
            let v = sim.pin_voltage(1, 0) - sim.pin_voltage(1, 1);
            // Paths 4..8: AC1→+, AC2→+, −→AC1, −→AC2; dots only where a diode conducts, forwards.
            let d: Vec<f32> = paths(&Kind::Bridge, &cur, false)[4..].iter().map(|p| speed(p.1)).collect();
            if v > 3.0 {
                pos += 1;
                assert!(d[0] > 0.0 && d[3] > 0.0 && d[1] == 0.0 && d[2] == 0.0, "positive half-wave: {d:?} (t {})", sim.time());
            } else if v < -3.0 {
                neg += 1;
                assert!(d[1] > 0.0 && d[2] > 0.0 && d[0] == 0.0 && d[3] == 0.0, "negative half-wave: {d:?} (t {})", sim.time());
            }
        }
        assert!(pos > 100 && neg > 100, "{pos} {neg}");
        check_run("bridge rectifier", &c, 2.5e-5);
    }

    #[test]
    fn relay_dots_through_the_coil_and_the_closed_contact_only() {
        // AC coil (12 V peak, pull-in 3.5 V), contact switching a DC supply into a lamp.
        let relay = Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 };
        let c = ckt(&[(sine(24.0, 50.0), &["c", "0"]), (dc(12.0), &["v", "0"]), (relay.clone(), &["c", "0", "v", "l"]), (Kind::Lamp { ohms: 100.0, watts: 2.0 }, &["l", "0"]), (Kind::Ground, &["0"])]);
        let mut sim = Simulator::new(&c).unwrap();
        let mut seen = [false; 2];
        for _ in 0..1600 {
            sim.step(2.5e-5).unwrap(); // two periods
            let cur: Vec<f64> = (0..4).map(|pi| sim.pin_current(2, pi)).collect();
            let on = sim.state(2) > 0.5;
            let ps = paths(&relay, &cur, on);
            let vcoil = sim.pin_voltage(2, 0) - sim.pin_voltage(2, 1);
            // Coil: A→B in the positive half-wave, B→A in the negative one.
            if vcoil.abs() > 6.0 {
                assert!(on, "energized at {vcoil} V");
                assert_eq!(speed(ps[0].1).signum(), vcoil.signum() as f32, "coil dots against the coil voltage {vcoil} V");
                seen[(vcoil > 0.0) as usize] = true;
            }
            // Contact: COM→NO through the blade while closed, never when open.
            if on {
                assert_eq!(ps.len(), 2);
                assert!(speed(ps[1].1) > 0.0, "closed contact: no dots from COM to NO");
                assert_eq!(*ps[1].0.last().unwrap(), (3.0, -2.0), "contact path ends on NO");
            } else {
                assert_eq!(ps.len(), 1, "open contact has dots");
            }
        }
        assert_eq!(seen, [true; 2]);
        // SPDT at rest: COM to NC.
        let spdt = Kind::RelaySpdt { coil_ohms: 400.0, pull_in: 3.5 };
        let ps = paths(&spdt, &[0.0, 0.0, 0.1, 0.0, -0.1], false);
        assert_eq!((ps.len(), *ps[1].0.last().unwrap(), ps[1].1), (2, (3.0, 0.0), 0.1));
    }

    #[test]
    fn paths_stay_inside_the_symbol() {
        for k in Kind::catalog() {
            let i = vec![1.0; k.pin_offsets().len()];
            for on in [false, true] {
                let (lo, hi) = bbox(&k, 0);
                for (pts, _) in paths(&k, &i, on) {
                    assert!(pts.len() >= 2, "{k:?}");
                    for (x, y) in pts {
                        assert!(x >= lo.x - 1e-4 && x <= hi.x + 1e-4 && y >= lo.y - 1e-4 && y <= hi.y + 1e-4, "{k:?}: ({x}, {y}) outside its box");
                    }
                }
            }
        }
    }

    /// Bridge rectifier and relay examples running, dark and light, plus energized relays of each
    /// kind in all 4 rotations: target/shots/paths_*.png. Run with --ignored.
    #[test]
    #[ignore]
    fn shots_paths() {
        use crate::shots::{shoot, with_example};
        for (name, ex) in [("bridge", 9), ("relay", 11)] {
            for (tag, dark) in [("dark", true), ("light", false)] {
                let mut app = with_example(ex).with_dark(dark).without_bottom_panel();
                app.start();
                shoot(&format!("paths_{name}_{tag}"), app, (1600.0, 900.0), 40);
            }
        }
        // One row per relay kind, one column per rotation; coils on a 12 V rail, COM on 5 V, contacts unloaded.
        let mut c = Circuit::default();
        let relays = [Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, Kind::RelaySpdt { coil_ohms: 400.0, pull_in: 3.5 }, Kind::RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching: false }];
        for (r, k) in relays.iter().enumerate() {
            for rot in 0..4u8 {
                let comp = part(k.clone(), (-24 + 14 * rot as i32, -14 + 14 * r as i32), rot);
                let pins = comp.pins();
                c.components.push(comp);
                for (pi, &pp) in pins.iter().enumerate() {
                    let nk = match pi {
                        0 => rail(circuit::Waveform::Dc, 0.0, 12.0),
                        1 => Kind::Ground,
                        2 | 5 => rail(circuit::Waveform::Dc, 0.0, 5.0),
                        _ => continue,
                    };
                    c.components.push(part(nk, pp, 0));
                }
            }
        }
        for (tag, dark) in [("dark", true), ("light", false)] {
            let mut app = crate::app::App::default().with_dark(dark).without_bottom_panel();
            app.editor.load(c.clone());
            app.start();
            shoot(&format!("paths_relays_{tag}"), app, (1600.0, 1000.0), 40);
        }
    }
}
