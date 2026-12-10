//! Placement of the texts around a symbol (reference, value, live readings), KiCad-style:
//! candidate spots around the rotated symbol box, each scored against pins, wires, symbol boxes
//! and the texts already placed; the cheapest wins. Grid units, deterministic, upright text.
use super::symbols::{bbox, value_text};
use circuit::{Circuit, Component, Kind};
use egui::{Pos2, Rect, Vec2, vec2};

/// Canvas text font at the nominal zoom: 12 px at 20 px per grid unit.
pub const FONT_PX: f32 = 12.0;
pub const NOMINAL_SCALE: f32 = 20.0;

/// Where a text goes around the symbol box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Spot {
    Top,
    Bottom,
    Left,
    Right,
    /// Right side, just above / below the middle (reference and value stacked, KiCad's vertical parts).
    RightUp,
    RightDown,
    LeftUp,
    LeftDown,
    TopLeft,
    TopRight,
    BottomLeft,
    BottomRight,
    /// Over / under the box, just beside its middle (a pin leaves from the middle of that side).
    TopBesideL,
    TopBesideR,
    BottomBesideL,
    BottomBesideR,
}

use Spot::*;
const REF_ORDER: [Spot; 16] = [Top, RightUp, LeftUp, Right, Left, TopBesideR, TopBesideL, TopLeft, TopRight, Bottom, BottomBesideR, BottomBesideL, BottomLeft, BottomRight, RightDown, LeftDown];
const VALUE_ORDER: [Spot; 16] = [Bottom, RightDown, LeftDown, Right, Left, BottomBesideR, BottomBesideL, BottomLeft, BottomRight, Top, TopBesideR, TopBesideL, TopLeft, TopRight, RightUp, LeftUp];
/// Live readings (voltmeter, motor speed…): over the symbol first.
pub const READING_ORDER: [Spot; 16] = [Top, Bottom, Right, Left, TopBesideR, TopBesideL, BottomBesideR, BottomBesideL, TopLeft, TopRight, BottomLeft, BottomRight, RightUp, RightDown, LeftUp, LeftDown];

/// Reference and value boxes of one component (grid units, absolute), None = no text.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Texts {
    pub reference: Option<Rect>,
    pub value: Option<Rect>,
}

/// Gap between a symbol box and its texts.
const GAP: f32 = 0.2;

/// Quarter turns clockwise of a grid vector (y down), like `circuit::rotate`.
pub fn turn(v: Vec2, rot: u8) -> Vec2 {
    match rot % 4 {
        0 => v,
        1 => vec2(-v.y, v.x),
        2 => -v,
        _ => vec2(v.y, -v.x),
    }
}

/// Reference text drawn for a component: none for ground, net labels and power ports (KiCad's #PWR).
pub fn reference_text(c: &Component) -> &str {
    if matches!(c.kind, Kind::Rail { .. } | Kind::NetLabel { .. } | Kind::Ground) { "" } else { &c.label }
}

/// Symbol box of a component in absolute grid units.
pub fn body(c: &Component) -> Rect {
    let (lo, hi) = bbox(&c.kind, c.rot);
    let p = vec2(c.pos.0 as f32, c.pos.1 as f32);
    Rect::from_min_max((lo + p).to_pos2(), (hi + p).to_pos2())
}

/// Text box centred where a manual offset (part frame, turning with the part) puts it.
pub fn manual_rect(c: &Component, off: [f32; 2], size: Vec2) -> Rect {
    let at = Pos2::new(c.pos.0 as f32, c.pos.1 as f32) + turn(vec2(off[0], off[1]), c.rot);
    Rect::from_center_size(at, size)
}

/// Offset (part frame) that puts a text centred at `at`.
pub fn offset_for(c: &Component, at: Pos2) -> [f32; 2] {
    let d = turn(at - Pos2::new(c.pos.0 as f32, c.pos.1 as f32), (4 - c.rot % 4) % 4);
    [(d.x * 10.0).round() / 10.0, (d.y * 10.0).round() / 10.0]
}

/// Obstacles of a circuit, and the texts placed so far.
pub struct Placer {
    bodies: Vec<Rect>,
    pins: Vec<Rect>,
    /// Where a wire will leave an unconnected pin: avoided, but less than real obstacles.
    rays: Vec<Rect>,
    wires: Vec<Rect>,
    pub placed: Vec<Rect>,
}

impl Placer {
    /// Obstacles of `c`, then its references and values placed (manual ones first, so the
    /// automatic ones avoid them). `measure` gives a text's size in grid units.
    /// shortcut: rebuilt on every frame (no cache: a free spot is usually among the first tried, so it
    /// stays cheap); cache it per circuit revision if huge drawings get slow.
    pub fn new(c: &Circuit, measure: &dyn Fn(&str) -> Vec2) -> (Placer, Vec<Texts>) {
        let bodies: Vec<Rect> = c.components.iter().map(body).collect();
        let (mut pins, mut rays) = (vec![], vec![]);
        for (comp, b) in c.components.iter().zip(&bodies) {
            for p in comp.pins() {
                let q = Pos2::new(p.0 as f32, p.1 as f32);
                pins.push(Rect::from_center_size(q, vec2(0.5, 0.5)));
                let e = 0.01;
                let d = if q.x <= b.min.x + e {
                    vec2(-1.0, 0.0)
                } else if q.x >= b.max.x - e {
                    vec2(1.0, 0.0)
                } else if q.y <= b.min.y + e {
                    vec2(0.0, -1.0)
                } else if q.y >= b.max.y - e {
                    vec2(0.0, 1.0)
                } else {
                    continue;
                };
                rays.push(Rect::from_two_pos(q, q + d * 1.5).expand(0.3));
            }
        }
        let wires = c.wires.iter().map(|w| Rect::from_two_pos(Pos2::new(w.a.0 as f32, w.a.1 as f32), Pos2::new(w.b.0 as f32, w.b.1 as f32)).expand(0.12)).collect();
        let mut pl = Placer { bodies, pins, rays, wires, placed: vec![] };
        let strs: Vec<(String, String)> = c.components.iter().map(|k| (reference_text(k).to_string(), value_text(&k.kind))).collect();
        let size = |t: &str| (!t.is_empty()).then(|| measure(t) + vec2(0.1, 0.0));
        let mut out = vec![Texts::default(); c.components.len()];
        for (i, k) in c.components.iter().enumerate() {
            if let (Some(o), Some(s)) = (k.ref_at, size(&strs[i].0)) {
                out[i].reference = Some(manual_rect(k, o, s));
            }
            if let (Some(o), Some(s)) = (k.value_at, size(&strs[i].1)) {
                out[i].value = Some(manual_rect(k, o, s));
            }
            pl.placed.extend(out[i].reference.iter().chain(&out[i].value));
        }
        for (i, k) in c.components.iter().enumerate() {
            if let (None, Some(s)) = (k.ref_at, size(&strs[i].0)) {
                out[i].reference = Some(pl.place(i, s, &REF_ORDER));
            }
            if let (None, Some(s)) = (k.value_at, size(&strs[i].1)) {
                out[i].value = Some(pl.place(i, s, &VALUE_ORDER));
            }
        }
        (pl, out)
    }

    /// Best free spot around component `i` for a text of `size`, by `order` of preference; it is
    /// then an obstacle for the next texts.
    pub fn place(&mut self, i: usize, size: Vec2, order: &[Spot]) -> Rect {
        let b = self.bodies[i];
        let (w, h) = (size.x, size.y);
        let mut best = (f32::INFINITY, Rect::NOTHING);
        for (rank, &spot) in order.iter().enumerate() {
            if best.0 <= rank as f32 {
                break; // every spot from here on costs at least its rank
            }
            for (step, push) in [0.0, 0.5, 1.0, 1.6].into_iter().enumerate() {
                let g = GAP + push;
                let (top, bot) = (b.min.y - g - h / 2.0, b.max.y + g + h / 2.0);
                let (left, right) = (b.min.x - g - w / 2.0, b.max.x + g + w / 2.0);
                let (cx, cy) = (b.center().x, b.center().y);
                let c = match spot {
                    Top => Pos2::new(cx, top),
                    Bottom => Pos2::new(cx, bot),
                    Left => Pos2::new(left, cy),
                    Right => Pos2::new(right, cy),
                    RightUp => Pos2::new(right, cy - h / 2.0 - 0.05),
                    RightDown => Pos2::new(right, cy + h / 2.0 + 0.05),
                    LeftUp => Pos2::new(left, cy - h / 2.0 - 0.05),
                    LeftDown => Pos2::new(left, cy + h / 2.0 + 0.05),
                    TopLeft => Pos2::new(b.min.x + w / 2.0 - g, top),
                    TopRight => Pos2::new(b.max.x - w / 2.0 + g, top),
                    BottomLeft => Pos2::new(b.min.x + w / 2.0 - g, bot),
                    BottomRight => Pos2::new(b.max.x - w / 2.0 + g, bot),
                    TopBesideL => Pos2::new(cx - w / 2.0 - 0.4, top),
                    TopBesideR => Pos2::new(cx + w / 2.0 + 0.4, top),
                    BottomBesideL => Pos2::new(cx - w / 2.0 - 0.4, bot),
                    BottomBesideR => Pos2::new(cx + w / 2.0 + 0.4, bot),
                };
                let r = Rect::from_center_size(c, size);
                let cost = self.cost(r) + rank as f32 + 6.0 * step as f32;
                if cost < best.0 {
                    best = (cost, r);
                }
            }
        }
        self.placed.push(best.1);
        best.1
    }

    /// Hard obstacles cost 1000 each, rays 40.
    fn cost(&self, r: Rect) -> f32 {
        let hit = |v: &[Rect]| v.iter().filter(|o| o.intersects(r)).count() as f32;
        1000.0 * (hit(&self.bodies) + hit(&self.pins) + hit(&self.wires) + hit(&self.placed)) + 40.0 * hit(&self.rays)
    }

    /// Number of hard obstacles a placed text box touches, besides itself (used by the tests).
    #[cfg(test)]
    pub fn clashes(&self, r: Rect) -> usize {
        let hit = |v: &[Rect]| v.iter().filter(|o| o.intersects(r)).count();
        hit(&self.bodies) + hit(&self.pins) + hit(&self.wires) + hit(&self.placed) - 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use circuit::{Component, Rating};

    /// Text size from egui's default font metrics, as the canvas measures it.
    pub fn measure() -> impl Fn(&str) -> Vec2 {
        let ctx = egui::Context::default();
        move |t: &str| ctx.fonts_mut(|f| f.layout_no_wrap(t.to_string(), egui::FontId::proportional(FONT_PX), egui::Color32::WHITE).size()) / NOMINAL_SCALE
    }

    fn check(name: &str, c: &Circuit) {
        let m = measure();
        let (pl, texts) = Placer::new(c, &m);
        for (k, t) in c.components.iter().zip(&texts) {
            for r in t.reference.iter().chain(&t.value) {
                assert_eq!(pl.clashes(*r), 0, "{name}: a text of {} ({:?}) overlaps a pin, wire, symbol or text", k.label, k.kind.name());
            }
        }
    }

    #[test]
    fn no_text_overlaps_in_any_example() {
        for (name, json) in crate::examples::EXAMPLES {
            check(name, &serde_json::from_str(json).unwrap());
        }
    }

    #[test]
    fn no_text_overlaps_for_any_kind_and_rotation() {
        // Each part alone with a wire on every pin, going outward, then all of them on one sheet.
        let mut all = Circuit::default();
        for (n, k) in Kind::catalog().into_iter().enumerate() {
            for rot in 0..4u8 {
                let comp = Component { kind: k.clone(), pos: (30 * (n as i32 % 10), 30 * (n as i32 / 10) + 300 * rot as i32), rot, label: format!("{}{}", k.prefix(), n), part: None, rating: Rating::NONE, ref_at: None, value_at: None };
                let b = body(&comp);
                for p in comp.pins() {
                    let q = Pos2::new(p.0 as f32, p.1 as f32);
                    let d = if q.x <= b.min.x + 0.01 { (-3, 0) } else if q.x >= b.max.x - 0.01 { (3, 0) } else if q.y <= b.min.y + 0.01 { (0, -3) } else { (0, 3) };
                    all.wires.push(circuit::Wire { a: p, b: (p.0 + d.0, p.1 + d.1) });
                }
                all.components.push(comp);
            }
        }
        check("catalog", &all);
    }

    #[test]
    fn manual_offset_turns_with_the_part() {
        let mut c = Component { kind: Kind::Resistor { ohms: 1.0 }, pos: (10, 10), rot: 0, label: "R1".into(), part: None, rating: Rating::NONE, ref_at: None, value_at: None };
        let o = offset_for(&c, Pos2::new(10.0, 8.0));
        assert_eq!(o, [0.0, -2.0]);
        c.rot = 1;
        assert_eq!(manual_rect(&c, o, vec2(1.0, 1.0)).center(), Pos2::new(12.0, 10.0));
        assert_eq!(offset_for(&c, Pos2::new(12.0, 10.0)), o);
        // The check bites: a text on the symbol, on a pin or on a wire costs.
        let circ = Circuit { components: vec![c.clone()], wires: vec![circuit::Wire { a: (10, 12), b: (10, 20) }], ..Default::default() };
        let (pl, t) = Placer::new(&circ, &measure());
        for at in [(10.0, 10.0), (10.0, 8.0), (10.0, 16.0)] {
            assert!(pl.cost(Rect::from_center_size(Pos2::new(at.0, at.1), vec2(1.0, 0.6))) >= 1000.0, "{at:?}");
        }
        // Vertical part, wires up and down: reference and value beside it, not on the wires.
        let (r, v) = (t[0].reference.unwrap(), t[0].value.unwrap());
        assert!(r.min.x > 11.0 || r.max.x < 9.0, "{r:?}");
        assert!(v.min.x > 11.0 || v.max.x < 9.0, "{v:?}");
    }
}
