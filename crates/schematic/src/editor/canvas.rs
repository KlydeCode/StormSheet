//! Canvas: drawing, pan/zoom, selection, placement, wiring.
use super::{CanvasView, Drag, Editor, Tool, chooser, si, symbols, texts};
use circuit::{Circuit, Component, Kind, Pos, Waveform, Wire, on_segment};
use std::collections::BTreeSet;
use egui::{Align2, CursorIcon, FontId, Key, PointerButton, Pos2, Rect, Sense, Shape, Stroke, Ui, Vec2, vec2};

/// Workflow state (burst placement, chooser, inline value edit). Fields are canvas-private.
#[derive(Default)]
pub(super) struct Workflow {
    chooser: Option<chooser::Chooser>,
    edit: Option<ValueEdit>,
    /// Anchors before each wire segment of the wire being drawn (Backspace pops one).
    corners: Vec<Pos>,
    /// Last net-label name entered: the default for the next one.
    last_name: Option<String>,
    /// Selected wires (indices into the drag's `orig`) when the move drag started.
    drag_sel_w: BTreeSet<usize>,
}

struct ValueEdit {
    idx: usize,
    text: String,
    bad: bool,
    fresh: bool,
    /// Editing a net label's name instead of a value.
    name: bool,
}

/// First N1, N2… not used by `names`.
fn next_free_name<'a>(names: impl Iterator<Item = &'a str>) -> String {
    let used: Vec<&str> = names.collect();
    (1..).map(|n| format!("N{n}")).find(|c| !used.contains(&c.as_str())).unwrap()
}

/// Next free reference for `prefix` among `labels` (R1, R2…); ground has none.
fn next_label_in<'a>(labels: impl Iterator<Item = &'a str>, prefix: &str) -> String {
    if prefix == "GND" {
        return String::new();
    }
    let n = labels.filter_map(|l| l.strip_prefix(prefix)?.parse::<u32>().ok()).max().unwrap_or(0);
    format!("{prefix}{}", n + 1)
}

/// The value edited inline (value, unit), per kind.
pub(super) fn main_value(k: &Kind) -> Option<(f64, &'static str)> {
    use Kind::*;
    Some(match k {
        Resistor { ohms } | Potentiometer { ohms, .. } | Lamp { ohms, .. } | Buzzer { ohms } | Speaker { ohms } => (*ohms, "Ω"),
        Relay { coil_ohms, .. } => (*coil_ohms, "Ω"),
        Thermistor { r25, .. } => (*r25, "Ω"),
        Capacitor { farads } => (*farads, "F"),
        Inductor { henries } => (*henries, "H"),
        VoltageSource { wave: Waveform::Dc, offset, .. } | Rail { wave: Waveform::Dc, offset, .. } => (*offset, "V"),
        VoltageSource { vpp, .. } | Rail { vpp, .. } => (*vpp, "V"),
        CurrentSource { amps } | Fuse { amps, .. } => (*amps, "A"),
        Battery { volts, .. } | SymSupply { volts } | Regulator { vout: volts, .. } | Zener { vz: volts } => (*volts, "V"),
        Led { vf, .. } => (*vf, "V"),
        Crystal { freq, .. } => (*freq, "Hz"),
        _ => return None,
    })
}

/// Set the main value; false when it is not valid for this kind (non-finite, or <= 0 for R/C/L).
pub(super) fn set_main_value(k: &mut Kind, v: f64) -> bool {
    use Kind::*;
    if !v.is_finite() || (v <= 0.0 && !matches!(k, VoltageSource { .. } | Rail { .. } | Battery { .. } | SymSupply { .. } | Regulator { .. } | CurrentSource { .. } | Zener { .. } | Led { .. })) {
        return false;
    }
    match k {
        Resistor { ohms: x } | Potentiometer { ohms: x, .. } | Lamp { ohms: x, .. } | Buzzer { ohms: x } | Speaker { ohms: x } => *x = v,
        Relay { coil_ohms: x, .. } | Thermistor { r25: x, .. } | Capacitor { farads: x } | Inductor { henries: x } | CurrentSource { amps: x } | Fuse { amps: x, .. } => *x = v,
        Battery { volts: x, .. } | SymSupply { volts: x } | Regulator { vout: x, .. } | Zener { vz: x } | Led { vf: x, .. } | Crystal { freq: x, .. } => *x = v,
        VoltageSource { wave: Waveform::Dc, offset, .. } | Rail { wave: Waveform::Dc, offset, .. } => *offset = v,
        VoltageSource { vpp, .. } | Rail { vpp, .. } => *vpp = v,
        _ => return false,
    }
    true
}

fn seg_dist(p: (f32, f32), a: Pos, b: Pos) -> f32 {
    let (ax, ay, bx, by) = (a.0 as f32, a.1 as f32, b.0 as f32, b.1 as f32);
    let (dx, dy) = (bx - ax, by - ay);
    let l2 = dx * dx + dy * dy;
    let t = if l2 == 0.0 { 0.0 } else { (((p.0 - ax) * dx + (p.1 - ay) * dy) / l2).clamp(0.0, 1.0) };
    ((p.0 - ax - t * dx).powi(2) + (p.1 - ay - t * dy).powi(2)).sqrt()
}

fn on_wire(w: &Wire, p: Pos) -> bool {
    seg_dist((p.0 as f32, p.1 as f32), w.a, w.b) < 1e-3
}

/// Rubber-band wiring: the wires of `orig` once the selected components moved to `comps`
/// (any transform: move or rotation) and the selected wires by `d`. A wire end on a moved point
/// follows it with one elbow, keeping its fixed end's direction (a wire with both ends moved
/// alike just translates); a fixed pin or wire middle touching a moved point gets an L stub.
/// Zero-length and duplicate segments are dropped. Returns the wires and the selected wire indices.
fn follow_wires(orig: &Circuit, comps: &[Component], sel_c: &BTreeSet<usize>, sel_w: &BTreeSet<usize>, d: Pos) -> (Vec<Wire>, BTreeSet<usize>) {
    let shift = |p: Pos| (p.0 + d.0, p.1 + d.1);
    let pins: Vec<(Pos, Pos)> = sel_c.iter().flat_map(|&i| orig.components[i].pins().into_iter().zip(comps[i].pins())).collect();
    let moved = |p: Pos| {
        let m = pins.iter().find(|m| m.0 == p).map(|m| m.1);
        m.or_else(|| sel_w.iter().any(|&j| on_segment(orig.wires[j].a, orig.wires[j].b, p)).then(|| shift(p)))
    };
    // Route from `a` to `b`: an L leaving `a` horizontally when `horiz`, else the other L, else a Z
    // (two elbows). A route must not run over a pin or a wire end it does not end on, nor put a
    // corner on another wire (either would short nets); the wire's own T-junction points are fine.
    let all_pins: Vec<Pos> = comps.iter().flat_map(|c| c.pins()).collect();
    let orig_pts: Vec<Pos> = orig.components.iter().flat_map(|c| c.pins()).chain(orig.wires.iter().flat_map(|w| [w.a, w.b])).collect();
    let still: Vec<Wire> = orig.wires.iter().enumerate().filter(|(j, w)| !sel_w.contains(j) && moved(w.a).is_none() && moved(w.b).is_none()).map(|(_, w)| *w).collect();
    let clear = |out: &[(Wire, bool)], was: Option<Wire>, pts: &[Pos]| {
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        let obst = || out.iter().map(|(w, _)| *w).chain(still.iter().copied());
        let foreign = all_pins.iter().copied().chain(obst().flat_map(|w| [w.a, w.b]));
        let on_route = |p: Pos| pts.windows(2).any(|s| on_segment(s[0], s[1], p));
        // T-points: where the old wire met another wire or a pin, in the original drawing.
        let on_was = |p: Pos| was.is_some_and(|w| on_segment(w.a, w.b, p) && p != w.a && p != w.b) && orig_pts.contains(&p);
        // T-junction points of the old wire must stay on the new route; nothing else may touch it.
        foreign.filter(|&p| p != a && p != b).all(|p| if on_was(p) { on_route(p) } else { !on_route(p) })
            && pts[1..pts.len() - 1].iter().all(|&c| on_was(c) || obst().all(|w| !on_segment(w.a, w.b, c)))
    };
    let route = |out: &mut Vec<(Wire, bool)>, was: Option<Wire>, a: Pos, b: Pos, horiz: bool| {
        let l = |h: bool| vec![a, if h { (b.0, a.1) } else { (a.0, b.1) }, b];
        let mut cands = vec![l(horiz), l(!horiz)];
        let (x0, x1, y0, y1) = (a.0.min(b.0) - 4, a.0.max(b.0) + 4, a.1.min(b.1) - 4, a.1.max(b.1) + 4);
        let mut zs: Vec<Vec<Pos>> = (x0..=x1).map(|m| vec![a, (m, a.1), (m, b.1), b]).chain((y0..=y1).map(|m| vec![a, (a.0, m), (b.0, m), b])).collect();
        zs.sort_by_key(|p| p.windows(2).map(|s| (s[1].0 - s[0].0).abs() + (s[1].1 - s[0].1).abs()).sum::<i32>());
        cands.extend(zs);
        // Last resort (crowded rotations): a detour with three elbows.
        if !cands.iter().any(|p| clear(out, was, p)) {
            let (x0, x1, y0, y1) = (x0 - 4, x1 + 4, y0 - 4, y1 + 4);
            let mut us: Vec<Vec<Pos>> = (y0..=y1).flat_map(|m1| (x0..=x1).map(move |m2| vec![a, (a.0, m1), (m2, m1), (m2, b.1), b])).collect();
            us.extend((x0..=x1).flat_map(|m1| (y0..=y1).map(move |m2| vec![a, (m1, a.1), (m1, m2), (b.0, m2), b])));
            us.sort_by_key(|p| p.windows(2).map(|s| (s[1].0 - s[0].0).abs() + (s[1].1 - s[0].1).abs()).sum::<i32>());
            cands.extend(us);
        }
        let pts = cands.iter().find(|p| clear(out, was, p)).unwrap_or(&cands[0]).clone(); // shortcut: no clear route = keep the L
        out.extend(pts.windows(2).map(|s| (Wire { a: s[0], b: s[1] }, false)));
    };
    let long_x = |a: Pos, b: Pos| (b.0 - a.0).abs() >= (b.1 - a.1).abs();
    let mut out: Vec<(Wire, bool)> = vec![];
    let mut fixed: Vec<Wire> = vec![];
    for (j, w) in orig.wires.iter().enumerate() {
        if sel_w.contains(&j) {
            out.push((Wire { a: shift(w.a), b: shift(w.b) }, true));
            continue;
        }
        match (moved(w.a), moved(w.b)) {
            (None, None) => {
                out.push((*w, false));
                fixed.push(*w);
            }
            (ma, mb) => {
                let (a2, b2) = (ma.unwrap_or(w.a), mb.unwrap_or(w.b));
                let (anchor, end) = if mb.is_none() { (b2, a2) } else { (a2, b2) };
                route(&mut out, Some(*w), anchor, end, w.a.1 == w.b.1);
            }
        }
    }
    // Fixed pins on a moved point (pin to pin, label or ground on a pin, pin on a dragged wire).
    for (_, c) in orig.components.iter().enumerate().filter(|(i, _)| !sel_c.contains(i)) {
        for f in c.pins() {
            if let Some(f2) = moved(f).filter(|&f2| f2 != f) {
                route(&mut out, None, f, f2, long_x(f, f2));
            }
        }
    }
    // Moved points sitting in the middle of a fixed wire (T-junction): stub from where they were.
    let ends = sel_w.iter().flat_map(|&j| [orig.wires[j].a, orig.wires[j].b]).map(|p| (p, shift(p)));
    for (o, n) in pins.iter().copied().chain(ends).filter(|(o, n)| o != n) {
        if fixed.iter().any(|w| on_segment(w.a, w.b, o)) {
            route(&mut out, None, o, n, long_x(o, n));
        }
    }
    let (mut res, mut sel) = (Vec::<Wire>::new(), BTreeSet::new());
    for (w, s) in out.into_iter().filter(|(w, _)| w.a != w.b) {
        let k = res.iter().position(|x| (x.a, x.b) == (w.a, w.b) || (x.a, x.b) == (w.b, w.a)).unwrap_or_else(|| {
            res.push(w);
            res.len() - 1
        });
        if s {
            sel.insert(k);
        }
    }
    (res, sel)
}

/// Component bounding box in grid units.
fn comp_rect(c: &Component) -> Rect {
    texts::body(c)
}

/// Size of a canvas text in grid units at the nominal zoom.
fn measure(p: &egui::Painter) -> impl Fn(&str) -> Vec2 + '_ {
    move |t: &str| p.layout_no_wrap(t.to_string(), FontId::proportional(texts::FONT_PX), egui::Color32::WHITE).size() / texts::NOMINAL_SCALE
}

impl Editor {
    fn hit_comp(&self, g: (f32, f32)) -> Option<usize> {
        let p = Pos2::new(g.0, g.1);
        self.circuit
            .components
            .iter()
            .enumerate()
            .filter(|(_, c)| comp_rect(c).expand(0.1).contains(p))
            .min_by(|a, b| comp_rect(a.1).area().total_cmp(&comp_rect(b.1).area()))
            .map(|(i, _)| i)
    }

    fn hit_pin(&self, g: (f32, f32)) -> Option<Pos> {
        self.hit_pin_r(g, 0.4)
    }

    fn hit_pin_r(&self, g: (f32, f32), r: f32) -> Option<Pos> {
        let pts = self.circuit.components.iter().flat_map(|c| c.pins()).chain(self.circuit.wires.iter().flat_map(|w| [w.a, w.b]));
        pts.map(|p| (p, ((p.0 as f32 - g.0).powi(2) + (p.1 as f32 - g.1).powi(2)).sqrt())).filter(|x| x.1 < r).min_by(|a, b| a.1.total_cmp(&b.1)).map(|x| x.0)
    }

    fn hit_wire(&self, g: (f32, f32)) -> Option<usize> {
        self.circuit.wires.iter().position(|w| seg_dist(g, w.a, w.b) < 0.3)
    }

    fn is_connection(&self, p: Pos) -> bool {
        self.circuit.components.iter().any(|c| c.pins().contains(&p)) || self.circuit.wires.iter().any(|w| on_wire(w, p))
    }

    /// Orthogonal L route a -> m (long axis first).
    fn add_route(&mut self, a: Pos, m: Pos) {
        let corner = if (m.0 - a.0).abs() >= (m.1 - a.1).abs() { (m.0, a.1) } else { (a.0, m.1) };
        self.snapshot();
        for (p, q) in [(a, corner), (corner, m)] {
            if p != q {
                self.circuit.wires.push(Wire { a: p, b: q });
            }
        }
        self.topo();
    }

    /// Where a wire click lands: a nearby pin, else the grid point.
    fn wire_target(&self, g: (f32, f32)) -> Pos {
        self.hit_pin_r(g, 0.7).unwrap_or((g.0.round() as i32, g.1.round() as i32))
    }

    /// Component whose body or value text is at `g`, if it has an inline-editable value.
    fn hit_value(&self, g: (f32, f32), texts: &[texts::Texts]) -> Option<usize> {
        let i = self.hit_comp(g).or_else(|| self.hit_text(g, texts).filter(|t| t.1).map(|t| t.0))?;
        (main_value(&self.circuit.components[i].kind).is_some() || matches!(self.circuit.components[i].kind, Kind::NetLabel { .. })).then_some(i)
    }

    /// Reference and value boxes of every component (grid units), as `paint` draws them.
    fn texts(&self, p: &egui::Painter) -> Vec<texts::Texts> {
        texts::Placer::new(&self.circuit, &measure(p)).1
    }

    /// The (component, is value) text under `g`.
    fn hit_text(&self, g: (f32, f32), texts: &[texts::Texts]) -> Option<(usize, bool)> {
        let p = Pos2::new(g.0, g.1);
        let hit = |r: &Option<Rect>| r.is_some_and(|r| r.expand(0.1).contains(p));
        texts.iter().enumerate().find_map(|(i, t)| if hit(&t.reference) { Some((i, false)) } else if hit(&t.value) { Some((i, true)) } else { None })
    }

    fn start_edit(&mut self, i: usize) {
        if let Kind::NetLabel { name, .. } = &self.circuit.components[i].kind {
            self.wf.edit = Some(ValueEdit { idx: i, text: name.clone(), bad: false, fresh: true, name: true });
        } else if let Some((v, u)) = main_value(&self.circuit.components[i].kind) {
            self.wf.edit = Some(ValueEdit { idx: i, text: si::format_si(v, u), bad: false, fresh: true, name: false });
        }
    }

    /// Shift+N: next direction (Plain → Input → Output → Bidir) for the label being placed, else the selected labels.
    pub(super) fn cycle_label_dir(&mut self) {
        let next = |d: circuit::LabelDir| match d {
            circuit::LabelDir::Plain => circuit::LabelDir::Input,
            circuit::LabelDir::Input => circuit::LabelDir::Output,
            circuit::LabelDir::Output => circuit::LabelDir::Bidir,
            circuit::LabelDir::Bidir => circuit::LabelDir::Plain,
        };
        if let Tool::Place(Kind::NetLabel { dir, .. }) = &mut self.tool {
            *dir = next(*dir);
            return;
        }
        let sel: Vec<usize> = self.sel_c.iter().copied().filter(|&i| matches!(self.circuit.components[i].kind, Kind::NetLabel { .. })).collect();
        if sel.is_empty() {
            return;
        }
        self.snapshot();
        for i in sel {
            if let Kind::NetLabel { dir, .. } = &mut self.circuit.components[i].kind {
                *dir = next(*dir);
            }
        }
        self.params();
    }

    /// Default name for a new net label: the last one used, else the next free N<k>.
    pub(super) fn default_net_name(&self) -> String {
        self.wf.last_name.clone().unwrap_or_else(|| {
            next_free_name(self.circuit.components.iter().filter_map(|c| if let Kind::NetLabel { name, .. } = &c.kind { Some(name.as_str()) } else { None }))
        })
    }

    fn quick_place(&mut self, k: Kind) {
        let rot = self.ghost_rot;
        self.start_place(k);
        self.ghost_rot = rot;
    }

    /// Small text field over the component value; Enter applies, Échap cancels.
    fn value_editor(&mut self, ui: &Ui, view: &CanvasView) {
        let Some(ed) = &mut self.wf.edit else { return };
        let Some(c) = self.circuit.components.get(ed.idx) else {
            self.wf.edit = None;
            return;
        };
        let pal = crate::theme::palette(ui.ctx());
        let (_, hi) = symbols::bbox(&c.kind, c.rot);
        // Over the value text where there is one, else under the symbol.
        let idx = ed.idx;
        let vr = texts::Placer::new(&self.circuit, &measure(ui.painter())).1[idx].value;
        let at = vr.map_or(view.to_screen(c.pos) + vec2(-35.0, hi.y * view.scale + 4.0), |r| view.origin + r.left_top().to_vec2() * view.scale + vec2(-8.0, -6.0));
        let Some(ed) = &mut self.wf.edit else { return };
        let (mut apply, mut cancel) = (false, false);
        egui::Area::new(egui::Id::unique("value_edit")).order(egui::Order::Foreground).fixed_pos(at).show(ui.ctx(), |ui| {
            let stroke = if ed.bad { Stroke::new(2.0, pal.error) } else { Stroke::new(1.0, pal.accent) };
            egui::Frame::popup(ui.style()).stroke(stroke).show(ui, |ui| {
                let r = ui.add(egui::TextEdit::singleline(&mut ed.text).desired_width(70.0));
                if ed.fresh {
                    r.request_focus();
                    ed.fresh = false;
                }
                if ui.input(|i| i.key_pressed(Key::Escape)) {
                    cancel = true;
                } else if r.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter)) {
                    apply = true;
                } else if r.lost_focus() {
                    cancel = true; // clicked elsewhere
                }
            });
        });
        if cancel {
            self.wf.edit = None;
        } else if apply {
            let (idx, text, is_name) = (ed.idx, ed.text.clone(), ed.name);
            let mut k = self.circuit.components[idx].kind.clone();
            if is_name && !text.trim().is_empty() {
                let name = text.trim().to_string();
                if matches!(&self.circuit.components[idx].kind, Kind::NetLabel { name: n, .. } if *n != name) {
                    self.snapshot();
                    if let Kind::NetLabel { name: n, .. } = &mut self.circuit.components[idx].kind {
                        *n = name.clone(); // keep the label's direction
                    }
                    self.topo();
                    self.params();
                }
                if matches!(self.tool, Tool::Place(Kind::NetLabel { .. })) {
                    let dir = if let Tool::Place(Kind::NetLabel { dir, .. }) = &self.tool { *dir } else { Default::default() };
                    self.tool = Tool::Place(Kind::NetLabel { name: name.clone(), dir });
                }
                self.wf.last_name = Some(name);
                self.wf.edit = None;
            } else if !is_name && si::parse_si(&text).is_some_and(|v| set_main_value(&mut k, v)) {
                self.snapshot();
                self.remember_part(&k);
                self.circuit.components[idx].kind = k;
                self.params();
                self.wf.edit = None;
            } else if let Some(ed) = &mut self.wf.edit {
                ed.bad = true;
                ed.fresh = true; // keep it open and refocus
            }
        }
    }

    fn select_comp(&mut self, i: usize, additive: bool) {
        if !additive {
            self.clear_sel();
        }
        if !self.sel_c.remove(&i) || !additive {
            self.sel_c.insert(i);
        }
    }

    pub(super) fn canvas(&mut self, ui: &mut Ui) -> CanvasView {
        let pal = crate::theme::palette(ui.ctx());
        let (resp, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        let rect = resp.rect;
        painter.rect_filled(rect, 0.0, pal.canvas_bg);
        let painter = painter.with_clip_rect(rect);
        if std::mem::take(&mut self.fit) {
            if let Some((scale, pan)) = self.fit_view(rect.size()) {
                (self.scale, self.pan) = (scale, Some(pan));
            }
        }
        let mut pan = *self.pan.get_or_insert(rect.size() / 2.0);

        // Zoom on cursor.
        if resp.hovered() {
            let (scroll, pinch, mp) = ui.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta(), i.pointer.hover_pos()));
            let f = (scroll * 0.0015).exp() * pinch;
            if let (true, Some(mp)) = (f != 1.0, mp) {
                let ns = (self.scale * f).clamp(6.0, 90.0);
                let k = ns / self.scale;
                let origin = rect.min + pan;
                pan = mp - rect.min - (mp - origin) * k;
                self.scale = ns;
            }
        }
        // Pan: middle drag, or space + primary drag.
        let space = ui.input(|i| i.key_down(Key::Space));
        let panning = resp.dragged_by(PointerButton::Middle) || (space && resp.dragged_by(PointerButton::Primary));
        if panning {
            pan += ui.input(|i| i.pointer.delta());
        }
        self.pan = Some(pan);
        let view = CanvasView { origin: rect.min + pan, scale: self.scale, rect };
        let to_grid = |p: Pos2| ((p.x - view.origin.x) / view.scale, (p.y - view.origin.y) / view.scale);
        let snap = |g: (f32, f32)| (g.0.round() as i32, g.1.round() as i32);
        let mouse = ui.input(|i| i.pointer.latest_pos()).filter(|p| rect.contains(*p));
        let g = mouse.map(to_grid);

        if let Some(mut ch) = self.wf.chooser.take() {
            match ch.show(ui.ctx()) {
                chooser::Outcome::Open => self.wf.chooser = Some(ch),
                chooser::Outcome::Cancel => {}
                chooser::Outcome::Pick(k) => self.start_place(k),
            }
        }
        self.keys(ui, g.map(snap));

        let busy = self.wf.chooser.is_some() || self.wf.edit.is_some();
        if !panning && !busy {
            self.interact(ui, &resp, &view, mouse, g);
        }
        if resp.hovered() && !busy {
            match (&self.tool, &self.drag) {
                (_, Drag::Move { .. } | Drag::Text { .. }) if resp.dragged() => ui.ctx().set_cursor_icon(CursorIcon::Move),
                (Tool::Place(_) | Tool::Wire, _) => ui.ctx().set_cursor_icon(CursorIcon::Crosshair),
                _ => {}
            }
        }

        let m = g.map(|g| if self.tool == Tool::Wire { self.wire_target(g) } else { snap(g) });
        self.paint(ui, &painter, &view, m, g.filter(|_| !busy));
        self.value_editor(ui, &view);
        view
    }

    fn keys(&mut self, ui: &Ui, _m: Option<Pos>) {
        if ui.ctx().egui_wants_keyboard_input() || self.wf.chooser.is_some() || self.wf.edit.is_some() {
            return;
        }
        let k = |key| ui.input(|i| !i.modifiers.command && !i.modifiers.alt && i.key_pressed(key));
        let (del, bksp, esc, dup, undo, redo, cut, copy, paste, space) = ui.input(|i| {
            let (cmd, shift) = (i.modifiers.command, i.modifiers.shift);
            let ev = |f: fn(&egui::Event) -> bool| i.events.iter().any(f);
            (
                i.key_pressed(Key::Delete),
                i.key_pressed(Key::Backspace),
                i.key_pressed(Key::Escape),
                cmd && i.key_pressed(Key::D),
                cmd && !shift && i.key_pressed(Key::Z),
                cmd && (i.key_pressed(Key::Y) || (shift && i.key_pressed(Key::Z))),
                ev(|e| matches!(e, egui::Event::Cut)) || (cmd && i.key_pressed(Key::X)),
                ev(|e| matches!(e, egui::Event::Copy)) || (cmd && i.key_pressed(Key::C)),
                ev(|e| matches!(e, egui::Event::Paste(_))) || (cmd && i.key_pressed(Key::V)),
                i.key_pressed(Key::Space),
            )
        });
        let placing = matches!(self.tool, Tool::Place(_));
        if k(Key::R) {
            if placing || !self.sel_c.is_empty() {
                if placing {
                    self.ghost_rot = (self.ghost_rot + 1) % 4;
                } else {
                    self.rotate_sel_wired();
                }
            } else {
                self.pick(|k| matches!(k, Kind::Resistor { .. }));
            }
        }
        if space && placing {
            self.ghost_rot = (self.ghost_rot + 1) % 4;
        }
        if k(Key::C) {
            self.pick(|k| matches!(k, Kind::Capacitor { .. }));
        }
        if k(Key::L) {
            self.pick(|k| matches!(k, Kind::Inductor { .. }));
        }
        if k(Key::D) {
            self.pick(|k| matches!(k, Kind::Diode { .. }));
        }
        if k(Key::V) {
            self.pick(|k| matches!(k, Kind::VoltageSource { wave: Waveform::Dc, .. }));
        }
        if k(Key::G) {
            self.pick(|k| matches!(k, Kind::Ground));
        }
        if k(Key::N) {
            if ui.input(|i| i.modifiers.shift) {
                self.cycle_label_dir();
            } else {
                let name = self.default_net_name();
                self.quick_place(Kind::NetLabel { name, dir: Default::default() });
            }
        }
        if k(Key::P) {
            self.parts_open = !self.parts_open;
        }
        if k(Key::A) {
            self.wf.chooser = Some(Default::default());
        }
        if k(Key::W) {
            self.tool = Tool::Wire;
            self.anchor = None;
        }
        if bksp && self.tool == Tool::Wire && self.anchor.is_some() {
            if let Some(prev) = self.wf.corners.pop() {
                self.do_undo();
                self.tool = Tool::Wire;
                self.anchor = Some(prev);
            } else {
                self.anchor = None;
            }
        } else if (del || bksp) && self.tool != Tool::Wire {
            self.delete_sel();
        }
        if esc {
            match self.tool {
                Tool::Wire if self.anchor.is_some() => self.anchor = None,
                Tool::Select => self.clear_sel(),
                _ => {
                    self.tool = Tool::Select;
                    self.anchor = None;
                }
            }
        }
        if dup {
            self.copy();
            self.paste();
        }
        if undo {
            self.do_undo();
        }
        if redo {
            self.do_redo();
        }
        if cut {
            self.copy();
            self.delete_sel();
        }
        if copy {
            self.copy();
        }
        if paste {
            self.paste();
        }
    }

    /// Rotate the selected components (one undo step) with their wires following.
    pub(super) fn rotate_sel_wired(&mut self) {
        let orig = self.circuit.clone();
        self.rotate_sel();
        (self.circuit.wires, self.sel_w) = follow_wires(&orig, &self.circuit.components, &self.sel_c, &self.sel_w, (0, 0));
    }

    /// Start placing the first catalog kind matching `f`, keeping the ghost rotation.
    fn pick(&mut self, f: impl Fn(&Kind) -> bool) {
        if let Some(k) = Kind::catalog().into_iter().find(f) {
            self.quick_place(k);
        }
    }

    fn interact(&mut self, ui: &Ui, resp: &egui::Response, view: &CanvasView, mouse: Option<Pos2>, g: Option<(f32, f32)>) {
        let snap = |g: (f32, f32)| (g.0.round() as i32, g.1.round() as i32);
        // Push button held with the mouse (released even if the pointer left the canvas).
        if let Some(i) = self.held_button {
            if !ui.input(|i| i.pointer.primary_down()) {
                if let Some(Kind::PushButton { pressed }) = self.circuit.components.get_mut(i).map(|c| &mut c.kind) {
                    *pressed = false;
                }
                self.held_button = None;
                self.params();
            }
        }
        match self.tool.clone() {
            Tool::Place(kind) => {
                if let (true, Some(g)) = (resp.clicked_by(PointerButton::Primary), g) {
                    self.snapshot();
                    self.remember_part(&kind);
                    let is_net = matches!(kind, Kind::NetLabel { .. });
                    let label = if is_net { String::new() } else { next_label_in(self.circuit.components.iter().map(|c| c.label.as_str()), kind.prefix()) };
                    self.circuit.components.push(Component { kind, pos: snap(g), rot: self.ghost_rot, label, part: None, rating: Default::default(), ref_at: None, value_at: None });
                    self.topo();
                    if is_net {
                        // Ask the name right away; Enter keeps/changes it, Échap keeps the default.
                        self.start_edit(self.circuit.components.len() - 1);
                    }
                }
                if resp.clicked_by(PointerButton::Secondary) {
                    self.tool = Tool::Select;
                }
            }
            Tool::Wire => {
                if resp.clicked_by(PointerButton::Secondary) {
                    self.anchor = None;
                    self.tool = Tool::Select;
                } else if resp.double_clicked() {
                    self.anchor = None;
                } else if let (true, Some(g)) = (resp.clicked_by(PointerButton::Primary), g) {
                    let m = self.wire_target(g);
                    match self.anchor {
                        None => {
                            self.anchor = Some(m);
                            self.wf.corners.clear();
                        }
                        Some(a) if a == m => self.anchor = None,
                        Some(a) => {
                            let ends = self.is_connection(m);
                            self.add_route(a, m);
                            self.anchor = if ends { None } else { Some(m) };
                            if ends {
                                self.wf.corners.clear();
                            } else {
                                self.wf.corners.push(a);
                            }
                        }
                    }
                }
            }
            Tool::Select => self.interact_select(ui, resp, view, mouse, g),
        }
    }

    fn interact_select(&mut self, ui: &Ui, resp: &egui::Response, view: &CanvasView, mouse: Option<Pos2>, g: Option<(f32, f32)>) {
        let shift = ui.input(|i| i.modifiers.shift);
        let snap = |g: (f32, f32)| (g.0.round() as i32, g.1.round() as i32);
        let to_grid = |p: Pos2| ((p.x - view.origin.x) / view.scale, (p.y - view.origin.y) / view.scale);
        // Press on a push button.
        if let (true, true, Some(g)) = (resp.hovered(), ui.input(|i| i.pointer.primary_pressed()), g) {
            if let Some(i) = self.hit_comp(g) {
                if let Kind::PushButton { pressed } = &mut self.circuit.components[i].kind {
                    *pressed = true;
                    self.held_button = Some(i);
                    self.params();
                }
            }
        }
        let texts = self.texts(ui.painter());
        if self.held_button.is_none() {
            if resp.drag_started_by(PointerButton::Primary) {
                if let Some(o) = ui.input(|i| i.pointer.press_origin()) {
                    let go = to_grid(o);
                    // A reference or value text: dragged on its own (KiCad).
                    if let Some((idx, value)) = self.hit_text(go, &texts) {
                        let r = if value { texts[idx].value } else { texts[idx].reference };
                        let grab = r.map_or(Vec2::ZERO, |r| r.center() - Pos2::new(go.0, go.1));
                        self.drag = Drag::Text { idx, value, grab, orig: self.circuit.clone(), pushed: false };
                        return;
                    }
                    let hit_c = self.hit_comp(go);
                    let hit_w = if hit_c.is_none() { self.hit_wire(go) } else { None };
                    if let Some(i) = hit_c {
                        if !self.sel_c.contains(&i) {
                            self.select_comp(i, shift);
                        }
                    } else if let Some(j) = hit_w {
                        if !self.sel_w.contains(&j) {
                            if !shift {
                                self.clear_sel();
                            }
                            self.sel_w.insert(j);
                        }
                    }
                    self.wf.drag_sel_w = self.sel_w.clone();
                    self.drag = if hit_c.is_some() || hit_w.is_some() {
                        Drag::Move { start: snap(go), orig: self.circuit.clone(), last: (0, 0), pushed: false }
                    } else {
                        Drag::Rubber { start: o }
                    };
                }
            }
            if let (true, Some(g), Drag::Text { idx, value, grab, orig, pushed }) = (resp.dragged_by(PointerButton::Primary), g, &mut self.drag) {
                let (i, value) = (*idx, *value);
                let off = Some(texts::offset_for(&self.circuit.components[i], Pos2::new(g.0, g.1) + *grab));
                let c = &self.circuit.components[i];
                if off != if value { c.value_at } else { c.ref_at } {
                    if !std::mem::replace(pushed, true) {
                        let orig = orig.clone();
                        self.push_undo_of(orig);
                    }
                    let c = &mut self.circuit.components[i];
                    *(if value { &mut c.value_at } else { &mut c.ref_at }) = off;
                }
            }
            if resp.dragged_by(PointerButton::Primary) {
                if let (Some(g), Drag::Move { start, orig, last, pushed }) = (g, &mut self.drag) {
                    let cur = snap(g);
                    let d = (cur.0 - start.0, cur.1 - start.1);
                    if d != *last {
                        *last = d;
                        let orig = orig.clone();
                        if !*pushed {
                            *pushed = true;
                            self.push_undo_of(orig.clone());
                        }
                        for &i in &self.sel_c {
                            self.circuit.components[i].pos = (orig.components[i].pos.0 + d.0, orig.components[i].pos.1 + d.1);
                        }
                        (self.circuit.wires, self.sel_w) = follow_wires(&orig, &self.circuit.components, &self.sel_c, &self.wf.drag_sel_w, d);
                        self.topo();
                    }
                }
            }
            if resp.drag_stopped() {
                if let (Drag::Rubber { start }, Some(end)) = (&self.drag, mouse.or(resp.hover_pos())) {
                    let (a, b) = (to_grid(*start), to_grid(end));
                    let r = Rect::from_two_pos(Pos2::new(a.0, a.1), Pos2::new(b.0, b.1));
                    if !shift {
                        self.clear_sel();
                    }
                    let comps: Vec<usize> = self.circuit.components.iter().enumerate().filter(|(_, c)| comp_rect(c).intersects(r)).map(|(i, _)| i).collect();
                    let wires: Vec<usize> = self
                        .circuit
                        .wires
                        .iter()
                        .enumerate()
                        .filter(|(_, w)| Rect::from_two_pos(Pos2::new(w.a.0 as f32, w.a.1 as f32), Pos2::new(w.b.0 as f32, w.b.1 as f32)).intersects(r))
                        .map(|(i, _)| i)
                        .collect();
                    self.sel_c.extend(comps);
                    self.sel_w.extend(wires);
                }
                if let Drag::Text { pushed: true, .. } = self.drag {
                    self.params(); // the document changed (no effect on the simulation)
                }
                self.drag = Drag::None;
            }
            // Double-click on a moved text: back to its automatic place.
            let moved_text = g.and_then(|g| self.hit_text(g, &texts)).filter(|&(i, v)| {
                let c = &self.circuit.components[i];
                if v { c.value_at.is_some() } else { c.ref_at.is_some() }
            });
            if let (true, Some((i, v))) = (resp.double_clicked_by(PointerButton::Primary), moved_text) {
                self.snapshot();
                let c = &mut self.circuit.components[i];
                *(if v { &mut c.value_at } else { &mut c.ref_at }) = None;
                self.params();
            } else if resp.double_clicked_by(PointerButton::Primary) {
                if let Some(i) = g.and_then(|g| self.hit_value(g, &texts)) {
                    self.select_comp(i, false);
                    self.start_edit(i);
                }
            } else if resp.clicked_by(PointerButton::Primary) {
                if let Some(g) = g {
                    if let Some(pin) = self.hit_pin(g) {
                        self.tool = Tool::Wire;
                        self.anchor = Some(pin);
                        self.wf.corners.clear();
                    } else if let Some((i, _)) = self.hit_comp(g).is_none().then(|| self.hit_text(g, &texts)).flatten() {
                        self.select_comp(i, shift);
                    } else if let Some(i) = self.hit_comp(g) {
                        self.select_comp(i, shift);
                        match &mut self.circuit.components[i].kind {
                            Kind::Switch { closed: x } | Kind::LogicInput { high: x, .. } | Kind::SwitchSpdt { to_b: x } => {
                                *x = !*x;
                                self.params();
                            }
                            _ => {}
                        }
                    } else if let Some(j) = self.hit_wire(g) {
                        if !shift {
                            self.clear_sel();
                        }
                        self.sel_w.insert(j);
                    } else if !shift {
                        self.clear_sel();
                    }
                }
            }
        }
    }

    fn paint(&self, ui: &Ui, p: &egui::Painter, view: &CanvasView, m: Option<Pos>, raw: Option<(f32, f32)>) {
        let pal = crate::theme::palette(ui.ctx());
        let s = view.scale;
        let rect = view.rect;
        let (grid, wire_k) = crate::theme::canvas_style(ui.ctx());
        // Grid dots.
        let step = if s >= 12.0 { 1 } else { 5 };
        let g0 = (((rect.min - view.origin) / s).x.floor() as i32, ((rect.min - view.origin) / s).y.floor() as i32);
        let g1 = (((rect.max - view.origin) / s).x.ceil() as i32, ((rect.max - view.origin) / s).y.ceil() as i32);
        for gx in (g0.0.div_euclid(step) * step..=g1.0).step_by(step as usize).filter(|_| grid) {
            for gy in (g0.1.div_euclid(step) * step..=g1.1).step_by(step as usize) {
                p.circle_filled(view.to_screen((gx, gy)), if gx == 0 && gy == 0 { 2.5 } else { 1.0 }, pal.grid);
            }
        }
        // Wires.
        let cross = crate::overlay::crossings(&self.circuit);
        for (j, w) in self.circuit.wires.iter().enumerate() {
            let col = if self.sel_w.contains(&j) { pal.selection } else { pal.wire };
            let hops: Vec<Pos2> = cross.iter().filter(|c| c.0 == j).map(|c| view.to_screen(c.1)).collect();
            let pts = crate::overlay::hop_path(view.to_screen(w.a), view.to_screen(w.b), &hops, s * 0.3);
            p.add(Shape::line(pts, Stroke::new((s * 0.1).max(1.5) * wire_k, col)));
        }
        // Junction dots: >= 3 connections (pins, wire ends, or wire passing through counts twice).
        let mut pts: Vec<Pos> = self.circuit.components.iter().flat_map(|c| c.pins()).chain(self.circuit.wires.iter().flat_map(|w| [w.a, w.b])).collect();
        pts.sort();
        pts.dedup();
        for q in pts {
            let mut n = self.circuit.components.iter().flat_map(|c| c.pins()).filter(|&x| x == q).count();
            for w in &self.circuit.wires {
                n += if w.a == q || w.b == q {
                    1
                } else if on_wire(w, q) {
                    2
                } else {
                    0
                };
            }
            if n >= 3 {
                p.circle_filled(view.to_screen(q), s * 0.17, pal.junction);
            }
        }
        // Components.
        let hover = raw.filter(|_| self.tool != Tool::Place(Kind::Ground) && !matches!(self.drag, Drag::Rubber { .. })).and_then(|g| self.hit_comp(g));
        // Texts scale with the zoom (their boxes are in grid units), never below 9 px.
        let font = FontId::proportional((s * texts::FONT_PX / texts::NOMINAL_SCALE).clamp(9.0, 16.0));
        let placed = self.texts(p);
        // Labels sharing the hovered label's name light up together.
        let same_net = hover.and_then(|h| if let Kind::NetLabel { name, .. } = &self.circuit.components[h].kind { Some(name.as_str()) } else { None });
        // Live stress: one `issues()` per frame, then a lookup per part.
        let issues = self.stress.as_ref().map(|st| st.issues()).unwrap_or_default();
        let o = view.to_screen((0, 0));
        for (i, c) in self.circuit.components.iter().enumerate() {
            let sel = self.sel_c.contains(&i);
            let col = if sel { pal.selection } else { pal.symbol };
            let at = view.to_screen(c.pos);
            let cr = comp_rect(c);
            let sr = Rect::from_min_max(o + cr.min.to_vec2() * s, o + cr.max.to_vec2() * s);
            symbols::draw(p, &c.kind, at, c.rot, s, col);
            if issues.iter().any(|x| x.comp == i) {
                p.rect_stroke(sr.expand(4.0), 5.0, Stroke::new(6.0, pal.error.gamma_multiply(0.3)), egui::StrokeKind::Outside);
                p.rect_stroke(sr.expand(4.0), 5.0, Stroke::new(1.5, pal.error), egui::StrokeKind::Outside);
                let b = Pos2::new(sr.right() + 4.0, sr.top() - 4.0);
                let rad = (s * 0.35).max(7.0);
                p.circle_filled(b, rad, pal.error);
                p.text(b, Align2::CENTER_CENTER, "!", FontId::proportional(rad * 1.5), egui::Color32::WHITE);
            }
            let hov = hover == Some(i);
            for pin in c.pins() {
                if hov {
                    p.circle_filled(view.to_screen(pin), s * 0.14, pal.pin);
                } else {
                    p.circle_stroke(view.to_screen(pin), s * 0.08, Stroke::new(1.0, col));
                }
            }
            let twin = same_net.is_some_and(|n| matches!(&c.kind, Kind::NetLabel { name, .. } if name == n));
            if sel || hov || twin {
                let a = if sel || twin { 0.6 } else { 0.35 };
                p.rect_stroke(sr.expand(2.0), 3.0, Stroke::new(1.0, pal.selection.gamma_multiply(a)), egui::StrokeKind::Outside);
            }
            // Reference and value where `texts::Placer` put them (upright, centred in their box).
            let t = &placed[i];
            let editing = self.wf.edit.as_ref().is_some_and(|e| e.idx == i);
            for (r, txt, tc) in [(t.reference, texts::reference_text(c).to_string(), pal.text), (t.value.filter(|_| !editing), symbols::value_text(&c.kind), pal.value_text)] {
                let Some(r) = r else { continue };
                let centre = o + r.center().to_vec2() * s;
                if matches!(self.drag, Drag::Text { idx, .. } if idx == i) {
                    p.line_segment([centre, o + cr.center().to_vec2() * s], Stroke::new(1.0, pal.selection.gamma_multiply(0.5)));
                }
                p.text(centre, Align2::CENTER_CENTER, txt, font.clone(), if sel { col } else { tc });
            }
        }
        // Tool overlays.
        let Some(m) = m else { return };
        match &self.tool {
            Tool::Place(k) => {
                symbols::draw(p, k, view.to_screen(m), self.ghost_rot, s, pal.ghost);
                let label = if matches!(k, Kind::NetLabel { .. }) { String::new() } else { next_label_in(self.circuit.components.iter().map(|c| c.label.as_str()), k.prefix()) };
                let (lo, _) = symbols::bbox(k, self.ghost_rot);
                p.text(view.to_screen(m) + vec2(0.0, lo.y * s - 2.0), Align2::CENTER_BOTTOM, label, font, pal.ghost);
            }
            Tool::Wire => {
                let on_pin = raw.and_then(|g| self.hit_pin_r(g, 0.7));
                if let Some(pin) = on_pin {
                    p.circle_filled(view.to_screen(pin), s * 0.25, pal.accent);
                } else {
                    p.circle_stroke(view.to_screen(m), s * 0.2, Stroke::new(1.0, pal.wire));
                }
                if let Some(a) = self.anchor {
                    let corner = if (m.0 - a.0).abs() >= (m.1 - a.1).abs() { (m.0, a.1) } else { (a.0, m.1) };
                    let pts = vec![view.to_screen(a), view.to_screen(corner), view.to_screen(m)];
                    p.add(Shape::line(pts, Stroke::new((s * 0.1).max(1.5), pal.wire.gamma_multiply(0.6))));
                }
            }
            Tool::Select => {
                if let (Drag::Rubber { start }, Some(cur)) = (&self.drag, ui.input(|i| i.pointer.latest_pos())) {
                    let r = Rect::from_two_pos(*start, cur);
                    p.rect(r, 0.0, pal.selection.gamma_multiply(0.12), Stroke::new(1.0, pal.selection), egui::StrokeKind::Inside);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn burst_labels_count_up_per_prefix() {
        let mut ls: Vec<String> = vec![];
        for want in ["R1", "R2", "R3"] {
            let l = next_label_in(ls.iter().map(|s| s.as_str()), "R");
            assert_eq!(l, want);
            ls.push(l);
        }
        assert_eq!(next_label_in(ls.iter().map(|s| s.as_str()), "C"), "C1");
        assert_eq!(next_label_in(["R7", "Rx"].into_iter(), "R"), "R8");
        assert_eq!(next_label_in(ls.iter().map(|s| s.as_str()), "GND"), "");
    }

    /// Pin nets numbered by first appearance: equal iff the connectivity is the same up to renaming.
    fn canon(c: &Circuit) -> Vec<Vec<usize>> {
        let mut map = std::collections::HashMap::new();
        c.netlist().pin_nodes.iter().map(|ps| ps.iter().map(|n| { let k = map.len(); *map.entry(*n).or_insert(k) }).collect()).collect()
    }

    fn moved_one(orig: &Circuit, i: usize, f: impl Fn(&mut Component)) -> Circuit {
        let mut comps = orig.components.clone();
        f(&mut comps[i]);
        let (wires, _) = follow_wires(orig, &comps, &BTreeSet::from([i]), &BTreeSet::new(), (0, 0));
        Circuit { components: comps, wires, ..Default::default() }
    }

    #[test]
    fn wires_follow_moved_and_rotated_parts_in_every_example() {
        for (name, json) in crate::examples::EXAMPLES {
            let orig: Circuit = serde_json::from_str(json).unwrap();
            let want = canon(&orig);
            // A placement that drops a pin onto a wire or pin it was not touching makes a real new
            // contact (as in KiCad): not a rewiring bug, so such placements are skipped.
            let lands = |c: &Component| {
                let old = &orig.components[orig.components.iter().position(|o| o.label == c.label && o.kind == c.kind).unwrap()];
                c.pins().iter().zip(old.pins()).any(|(&p, q)| {
                    p != q && (orig.wires.iter().any(|w| on_segment(w.a, w.b, p)) || orig.components.iter().any(|o| o.pins().contains(&p)))
                })
            };
            for i in 0..orig.components.len() {
                let mv = moved_one(&orig, i, |c| c.pos = (c.pos.0 + 2, c.pos.1 + 1));
                if !lands(&mv.components[i]) {
                    assert_eq!(canon(&mv), want, "{name}: move {}", orig.components[i].label);
                }
                let rot = moved_one(&orig, i, |c| c.rot = (c.rot + 1) % 4);
                if !lands(&rot.components[i]) {
                    assert_eq!(canon(&rot), want, "{name}: rotate {}", orig.components[i].label);
                }
                for w in mv.wires.iter().chain(&rot.wires) {
                    assert!(w.a != w.b && (w.a.0 == w.b.0 || w.a.1 == w.b.1), "{name}: bad wire {w:?}");
                }
            }
        }
    }

    #[test]
    fn drag_bends_stretches_and_moves_inner_wires_rigidly() {
        let r = |x| Component { kind: Kind::Resistor { ohms: 1.0 }, pos: (x, 0), rot: 0, label: String::new(), part: None, rating: Default::default(), ref_at: None, value_at: None };
        let (p0, p1) = (r(0).pins()[0], r(0).pins()[1]);
        // R0 at the origin, a wire from its right pin to (10, y), plus a dangling wire elsewhere.
        let orig = Circuit { components: vec![r(0)], wires: vec![Wire { a: p1, b: (10, p1.1) }, Wire { a: (20, 20), b: (20, 25) }], ..Default::default() };
        let sel = BTreeSet::from([0]);
        let go = |d: Pos| {
            let mut comps = orig.components.clone();
            comps[0].pos = d;
            follow_wires(&orig, &comps, &sel, &BTreeSet::new(), d).0
        };
        // Collinear: just stretches.
        assert_eq!(go((-2, 0)), vec![Wire { a: (10, p1.1), b: (p1.0 - 2, p1.1) }, orig.wires[1]]);
        // Sideways: one elbow, wire keeps leaving (10, y) horizontally.
        let w = go((0, 3));
        assert_eq!(w[..2], [Wire { a: (10, p1.1), b: (p1.0, p1.1) }, Wire { a: (p1.0, p1.1), b: (p1.0, p1.1 + 3) }]);
        // Selected wire with both ends inside the selection moves rigidly; the free one stays.
        let orig = Circuit { components: vec![r(0)], wires: vec![Wire { a: p0, b: p1 }, Wire { a: (20, 20), b: (20, 25) }], ..Default::default() };
        let mut comps = orig.components.clone();
        comps[0].pos = (1, 1);
        let (w, s) = follow_wires(&orig, &comps, &sel, &BTreeSet::from([1]), (1, 1));
        assert_eq!(w, vec![Wire { a: (p0.0 + 1, p0.1 + 1), b: (p1.0 + 1, p1.1 + 1) }, Wire { a: (21, 21), b: (21, 26) }]);
        assert_eq!(s, BTreeSet::from([1]));
    }

    #[test]
    fn net_names_count_up_skipping_used() {
        assert_eq!(next_free_name([].into_iter()), "N1");
        assert_eq!(next_free_name(["N1", "VCC", "N3"].into_iter()), "N2");
    }

    #[test]
    fn main_value_roundtrip_per_kind() {
        for mut k in Kind::catalog() {
            let Some((v, _)) = main_value(&k) else {
                assert!(!set_main_value(&mut k, 1.0), "{:?}", k);
                continue;
            };
            assert!(set_main_value(&mut k, v * 2.0 + 1.0), "{:?}", k);
            assert_eq!(main_value(&k).unwrap().0, v * 2.0 + 1.0);
        }
    }

    #[test]
    fn main_value_rejects_invalid() {
        let mut r = Kind::Resistor { ohms: 100.0 };
        assert!(!set_main_value(&mut r, -1.0));
        assert!(!set_main_value(&mut r, f64::NAN));
        assert!(set_main_value(&mut r, 4700.0));
        assert_eq!(main_value(&r), Some((4700.0, "Ω")));
        let mut dc = Kind::VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: 5.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 };
        assert!(set_main_value(&mut dc, -3.3));
        assert_eq!(main_value(&dc), Some((-3.3, "V")));
        let mut sw = Kind::Switch { closed: false };
        assert!(main_value(&sw).is_none() && !set_main_value(&mut sw, 1.0));
    }
}
