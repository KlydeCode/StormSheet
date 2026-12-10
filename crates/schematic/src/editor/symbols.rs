//! IEC 60617-style symbols. Drawn in grid units at rotation 0, pins land exactly on `Kind::pin_offsets`.
use super::si::format_si;
use circuit::{Gate, Kind, LabelDir, Waveform};
use egui::{Align2, Color32, FontId, Painter, Pos2, Shape, Stroke};

struct Sym<'a> {
    p: &'a Painter,
    c: Pos2,
    rot: u8,
    s: f32,
    st: Stroke,
    col: Color32,
}

impl Sym<'_> {
    fn pt(&self, x: f32, y: f32) -> Pos2 {
        let (x, y) = match self.rot % 4 {
            0 => (x, y),
            1 => (-y, x),
            2 => (-x, -y),
            _ => (y, -x),
        };
        self.c + egui::vec2(x, y) * self.s
    }
    fn line(&self, pts: &[(f32, f32)]) {
        self.p.add(Shape::line(pts.iter().map(|&(x, y)| self.pt(x, y)).collect(), self.st));
    }
    fn poly(&self, pts: &[(f32, f32)]) {
        self.p.add(Shape::closed_line(pts.iter().map(|&(x, y)| self.pt(x, y)).collect(), self.st));
    }
    fn circle(&self, x: f32, y: f32, r: f32) {
        self.p.circle_stroke(self.pt(x, y), r * self.s, self.st);
    }
    fn dot(&self, x: f32, y: f32) {
        self.p.circle_filled(self.pt(x, y), self.s * 0.1, self.col);
    }
    fn text(&self, x: f32, y: f32, t: &str, size: f32) {
        if self.s >= 10.0 {
            self.p.text(self.pt(x, y), Align2::CENTER_CENTER, t, FontId::proportional((self.s * size).max(9.0)), self.col);
        }
    }
    /// Like `text`, but a quarter-turn symbol reads bottom-to-top: the text stays perpendicular to
    /// a rail's stem and along a label's long axis in every rotation.
    fn atext(&self, x: f32, y: f32, t: &str, size: f32) {
        if self.s < 10.0 {
            return;
        }
        let g = self.p.layout_no_wrap(t.to_string(), FontId::proportional((self.s * size).max(9.0)), self.col);
        let pos = self.pt(x, y) - g.size() / 2.0;
        let angle = if self.rot % 2 == 1 { -std::f32::consts::FRAC_PI_2 } else { 0.0 };
        self.p.add(egui::epaint::TextShape::new(pos, g, self.col).with_angle_and_anchor(angle, Align2::CENTER_CENTER));
    }
    /// Pin name inside a body, upright at every rotation: starts just inside the body edge at
    /// (x, y) and runs inward along `inward` (rotation-0 frame). `along`: when the pin ends up
    /// vertical, the name turns to read bottom-to-top along it (KiCad), for tightly spaced pins.
    fn pin_text(&self, x: f32, y: f32, inward: (f32, f32), t: &str, size: f32, along: bool) {
        if self.s < 10.0 {
            return;
        }
        let g = self.p.layout_no_wrap(t.to_string(), FontId::proportional((self.s * size).max(9.0)), self.col);
        let d = self.pt(inward.0, inward.1) - self.pt(0.0, 0.0);
        let d = d / d.length();
        let vertical = d.y.abs() > 0.5;
        let turned = vertical && along;
        let extent = if turned || !vertical { g.size().x } else { g.size().y };
        let centre = self.pt(x, y) + d * (0.12 * self.s + extent / 2.0);
        let angle = if turned { -std::f32::consts::FRAC_PI_2 } else { 0.0 };
        self.p.add(egui::epaint::TextShape::new(centre - g.size() / 2.0, g, self.col).with_angle_and_anchor(angle, Align2::CENTER_CENTER));
    }
    /// Unrotated frame centred (dx, dy) grid units from the symbol centre on screen: upright glyphs.
    fn upright(&self, dx: f32, dy: f32) -> Sym<'_> {
        Sym { p: self.p, c: self.c + egui::vec2(dx, dy) * self.s, rot: 0, s: self.s, st: self.st, col: self.col }
    }
    /// Filled arrow head at `tip` pointing along (dx, dy) (rotation-0 coordinates).
    fn head(&self, tip: (f32, f32), d: (f32, f32), col: Color32) {
        let n = (d.0 * d.0 + d.1 * d.1).sqrt();
        let (dx, dy) = (d.0 / n, d.1 / n);
        let (l, w) = (0.35, 0.17);
        let b = (tip.0 - dx * l, tip.1 - dy * l);
        let pts = vec![self.pt(tip.0, tip.1), self.pt(b.0 - dy * w, b.1 + dx * w), self.pt(b.0 + dy * w, b.1 - dx * w)];
        self.p.add(Shape::convex_polygon(pts, col, Stroke::NONE));
    }
    fn arc(&self, cx: f32, cy: f32, r: f32, a0: f32, a1: f32) {
        let pts: Vec<_> = (0..=12)
            .map(|i| {
                let a = a0 + (a1 - a0) * i as f32 / 12.0;
                self.pt(cx + r * a.cos(), cy + r * a.sin())
            })
            .collect();
        self.p.add(Shape::line(pts, self.st));
    }
}

fn bez(a: (f32, f32), c: (f32, f32), b: (f32, f32)) -> Vec<(f32, f32)> {
    (0..=10)
        .map(|i| {
            let t = i as f32 / 10.0;
            let u = 1.0 - t;
            (u * u * a.0 + 2.0 * u * t * c.0 + t * t * b.0, u * u * a.1 + 2.0 * u * t * c.1 + t * t * b.1)
        })
        .collect()
}

fn ground(y: &Sym) {
    y.line(&[(0.0, 0.0), (0.0, 0.5)]);
    y.line(&[(-0.8, 0.5), (0.8, 0.5)]);
    y.line(&[(-0.5, 0.8), (0.5, 0.8)]);
    y.line(&[(-0.2, 1.1), (0.2, 1.1)]);
}

/// Width of a label's text box in grid units (the text is drawn at 0.7 grid per em).
fn label_w(name: &str) -> f32 {
    name.chars().count().max(1) as f32 * 0.4 + 0.3
}

/// Outline of a KiCad-style global label whose pin is at (0, 0), text box `w` wide and 1 high:
/// Plain = flag (flat), Input = arrow tip on the pin (signal enters the wire),
/// Output = arrow tip away from the pin, Bidir = both tips. Returns (outline, text centre x, total length).
fn label_shape(dir: LabelDir, w: f32) -> (Vec<(f32, f32)>, f32, f32) {
    match dir {
        LabelDir::Plain => (vec![(0.0, -0.5), (w, -0.5), (w, 0.5), (0.0, 0.5)], w / 2.0, w),
        LabelDir::Input => (vec![(0.0, 0.0), (0.5, -0.5), (0.5 + w, -0.5), (0.5 + w, 0.5), (0.5, 0.5)], 0.5 + w / 2.0, 0.5 + w),
        LabelDir::Output => (vec![(0.0, -0.5), (w, -0.5), (w + 0.5, 0.0), (w, 0.5), (0.0, 0.5)], w / 2.0, w + 0.5),
        LabelDir::Bidir => (vec![(0.0, 0.0), (0.5, -0.5), (0.5 + w, -0.5), (1.0 + w, 0.0), (0.5 + w, 0.5), (0.5, 0.5)], 0.5 + w / 2.0, 1.0 + w),
    }
}

/// Text drawn inside a rail symbol: "+5V" / "−12V" for DC, "1kHz 10Vpp" for a signal port.
pub fn rail_text(k: &Kind) -> String {
    match k {
        Kind::Rail { wave: Waveform::Dc, offset, .. } => format!("{}{}", if *offset < 0.0 { "−" } else { "+" }, format_si(offset.abs(), "V")),
        Kind::Rail { vpp, freq, .. } => format!("{} {}pp", format_si(*freq, "Hz"), format_si(*vpp, "V")),
        _ => String::new(),
    }
}

fn rail_font(k: &Kind) -> f32 {
    if matches!(k, Kind::Rail { wave: Waveform::Dc, .. }) { 0.6 } else { 0.5 }
}

/// Small waveform glyph centred on (cx, cy), `sc` = 1 for the generator's 1.2 x 0.8 box.
fn wave_glyph(y: &Sym, wave: Waveform, cx: f32, cy: f32, sc: f32) {
    let w = 0.6 * sc;
    let a = 0.4 * sc;
    let pts: Vec<(f32, f32)> = match wave {
        Waveform::Sine => (0..=16).map(|i| (cx - w + 2.0 * w * i as f32 / 16.0, cy - a * (i as f32 / 16.0 * std::f32::consts::TAU).sin())).collect(),
        Waveform::Square => vec![(cx - w, cy + a), (cx - w, cy - a), (cx, cy - a), (cx, cy + a), (cx + w, cy + a), (cx + w, cy - a)],
        Waveform::Triangle => vec![(cx - w, cy), (cx - w / 2.0, cy - a), (cx + w / 2.0, cy + a), (cx + w, cy)],
        Waveform::Noise => vec![(cx - w, cy), (cx - 0.7 * w, cy - a), (cx - 0.4 * w, cy + 0.5 * a), (cx - 0.1 * w, cy - 0.6 * a), (cx + 0.2 * w, cy + a), (cx + 0.5 * w, cy - 0.3 * a), (cx + w, cy + 0.4 * a)],
        _ => vec![(cx - w, cy + a), (cx, cy - a), (cx, cy + a), (cx + w, cy - a)],
    };
    y.line(&pts);
}

pub fn gate_inverted(g: Gate) -> bool {
    matches!(g, Gate::Not | Gate::Nand | Gate::Nor | Gate::Xnor)
}

/// Bounding box (min, max) in grid units relative to the position, after `rot`.
pub fn bbox(k: &Kind, rot: u8) -> (egui::Vec2, egui::Vec2) {
    use Kind::*;
    let (a, b): ((f32, f32), (f32, f32)) = match k {
        Ground => ((-0.9, 0.0), (0.9, 1.2)),
        Potentiometer { .. } => ((-2.0, -2.0), (2.0, 0.9)),
        Transformer { .. } => ((-2.0, -2.0), (2.0, 2.0)),
        Npn { .. } | Pnp { .. } | NMos { .. } | PMos { .. } => ((-2.0, -2.0), (1.3, 2.0)),
        OpAmp { .. } | DFlipFlop { .. } => ((-3.0, -2.0), (3.0, 2.0)),
        Logic { .. } => ((-3.0, -1.3), (3.0, 1.3)),
        Oscilloscope => ((-2.0, -1.5), (1.6, 2.0)),
        SymSupply { .. } => ((-2.0, -3.0), (2.0, 3.0)),
        Regulator { .. } => ((-3.0, -1.3), (3.0, 2.0)),
        Bridge => ((-3.0, -3.0), (3.0, 3.0)),
        Relay { .. } => ((-3.0, -2.0), (3.0, 2.0)),
        Thyristor { .. } | Triac { .. } => ((-2.0, -1.0), (2.0, 2.0)),
        NJfet { .. } | PJfet { .. } => ((-2.0, -2.0), (1.3, 2.0)),
        Timer555 => ((-4.0, -3.5), (4.0, 3.5)),
        Comparator { .. } | OpAmp5 { .. } => ((-3.0, -2.0), (3.0, 2.0)),
        Ldr { .. } => ((-2.0, -1.6), (2.0, 1.0)),
        Led { .. } => ((-2.0, -1.6), (2.0, 1.0)), // light arrows above
        Thermistor { .. } => ((-2.0, -1.4), (2.0, 1.0)),
        Buzzer { .. } => ((-2.0, -1.6), (2.0, 0.5)),
        Speaker { .. } => ((-2.0, -1.2), (2.0, 1.5)),
        NetLabel { name, .. } if name == "GND" || name == "0" => ((-0.9, 0.0), (0.9, 1.2)),
        NetLabel { name, dir } => ((0.0, -0.5), (label_shape(*dir, label_w(name)).2, 0.5)),
        Rail { .. } => {
            let hw = (rail_text(k).chars().count() as f32 * 0.55 * rail_font(k) / 2.0 + 0.1).max(0.8);
            match k {
                Rail { wave: Waveform::Dc, offset, .. } if *offset < 0.0 => ((-hw, 0.0), (hw, 2.0)),
                Rail { wave: Waveform::Dc, .. } => ((-hw, -2.0), (hw, 0.0)),
                _ => ((-hw, -3.1), (hw, 0.0)),
            }
        }
        RelaySpdt { .. } => ((-3.0, -2.0), (3.0, 2.0)),
        SwitchSpdt { .. } => ((-2.0, -1.0), (2.0, 1.0)),
        Optocoupler { .. } => ((-3.0, -1.7), (3.0, 1.7)),
        Igbt { .. } => ((-2.0, -2.0), (1.3, 2.0)),
        LogicInput { .. } | Clock { .. } => ((-1.2, -0.8), (2.0, 0.8)),
        LogicProbe => ((0.0, -0.6), (1.6, 0.6)),
        RelayDpdt { .. } => ((-3.0, -5.0), (3.0, 5.0)),
        CenterTapTransformer { .. } => ((-2.0, -2.0), (2.0, 2.0)),
        Connector { .. } => ((-1.5, -1.0), (0.0, 2.0 * k.pin_offsets().len() as f32 - 1.0)),
        UniversalMotor { .. } => ((-2.0, -1.1), (2.0, 1.1)),
        ShuntRef { .. } => ((-2.0, -1.0), (2.0, 2.0)),
        BuckRegulator { .. } => ((-3.0, -1.3), (3.0, 2.0)),
        TempSensor { .. } => ((-3.0, -1.3), (3.0, 2.0)),
        OptoTriac { .. } => ((-3.0, -1.7), (3.0, 1.7)),
        _ => ((-2.0, -1.0), (2.0, 1.0)),
    };
    let r = |x: f32, y: f32| match rot % 4 {
        0 => (x, y),
        1 => (-y, x),
        2 => (-x, -y),
        _ => (y, -x),
    };
    let (p, q) = (r(a.0, a.1), r(b.0, b.1));
    (egui::vec2(p.0.min(q.0), p.1.min(q.1)), egui::vec2(p.0.max(q.0), p.1.max(q.1)))
}

/// Short text shown under the symbol.
pub fn value_text(k: &Kind) -> String {
    use Kind::*;
    match k {
        Resistor { ohms } | Potentiometer { ohms, .. } => format_si(*ohms, "Ω"),
        Capacitor { farads } => format_si(*farads, "F"),
        Inductor { henries } => format_si(*henries, "H"),
        Transformer { ratio, .. } | CenterTapTransformer { ratio, .. } => format!("1:{}", (ratio * 1e3).round() / 1e3), // plain decimal: "1:0.5", not "1:500m"
        VoltageSource { wave: Waveform::Dc, offset, .. } => format_si(*offset, "V"),
        VoltageSource { freq, .. } if k.mains_rms().is_some() => format!("{} V~ {freq} Hz", (k.mains_rms().unwrap_or(0.0) * 10.0).round() / 10.0),
        VoltageSource { vpp, freq, .. } => format!("{}pp {}", format_si(*vpp, "V"), format_si(*freq, "Hz")),
        CurrentSource { amps } => format_si(*amps, "A"),
        Zener { vz } => format_si(*vz, "V"),
        Npn { beta, .. } | Pnp { beta, .. } => format!("β={}", format_si(*beta, "")),
        NMos { vth, .. } | PMos { vth, .. } => format!("Vth={}", format_si(*vth, "V")),
        Lamp { watts, .. } => format_si(*watts, "W"),
        Battery { volts, .. } | Regulator { vout: volts, .. } | ShuntRef { vref: volts } | BuckRegulator { vout: volts, .. } => format_si(*volts, "V"),
        SymSupply { volts } => format!("±{}", format_si(*volts, "V")),
        // IEC 60127 marking: T = slow-blow, F = fast.
        Fuse { amps, slow } => format!("{}{}", if *slow { "T" } else { "F" }, format_si(*amps, "A")),
        TempSensor { temp_c } => format!("{temp_c}°C"),
        OptoTriac { ift } => format!("IFT {}", format_si(*ift, "A")),
        Varistor { volts } | Diac { vbo: volts } => format_si(*volts, "V"),
        Relay { coil_ohms: ohms, .. } | RelayDpdt { coil_ohms: ohms, .. } | Buzzer { ohms } | Speaker { ohms } => format_si(*ohms, "Ω"),
        Crystal { freq, .. } => format_si(*freq, "Hz"),
        Thermistor { r25, temp_c, .. } => format!("{} {temp_c}°C", format_si(*r25, "Ω")),
        // Rail: the text is part of the symbol (see `rail_text`).
        _ => String::new(),
    }
}

pub fn draw(p: &Painter, k: &Kind, c: Pos2, rot: u8, s: f32, col: Color32) {
    use Kind::*;
    let st = Stroke::new((s * 0.07).clamp(1.0, 4.0), col);
    let y = Sym { p, c, rot, s, st, col };
    let lead = |a: f32, b: f32| {
        y.line(&[(-2.0, 0.0), (a, 0.0)]);
        y.line(&[(b, 0.0), (2.0, 0.0)]);
    };
    match k {
        Relay { .. } | RelaySpdt { .. } | RelayDpdt { .. } => crate::overlay::paint_relay(p, k, c, rot, s, col, false),
        // Varistor: resistor box crossed by a bent line (voltage-dependent), "U" beside it.
        Varistor { .. } => {
            lead(-1.0, 1.0);
            y.poly(&[(-1.0, -0.4), (1.0, -0.4), (1.0, 0.4), (-1.0, 0.4)]);
            y.line(&[(-1.4, 0.8), (-0.9, 0.8), (0.9, -0.8)]);
            y.text(1.3, -0.75, "U", 0.5);
        }
        // Diac: two opposed diodes between two bars, no gate.
        Diac { .. } => {
            lead(-0.6, 0.6);
            y.line(&[(-0.6, -0.7), (-0.6, 0.7)]);
            y.line(&[(0.6, -0.7), (0.6, 0.7)]);
            y.poly(&[(-0.6, -0.65), (-0.6, -0.05), (0.6, -0.35)]);
            y.poly(&[(0.6, 0.05), (0.6, 0.65), (-0.6, 0.35)]);
        }
        // Pin header: one socket per pin in a strip; screw terminal: a slotted screw head per pin.
        Connector { style, .. } => {
            let n = k.pin_offsets().len() as f32;
            y.poly(&[(-1.5, -1.0), (-0.6, -1.0), (-0.6, 2.0 * n - 1.0), (-1.5, 2.0 * n - 1.0)]);
            for py in (0..n as usize).map(|q| 2.0 * q as f32) {
                y.line(&[(0.0, py), (-0.6, py)]);
                if *style == circuit::ConnStyle::Screw {
                    y.circle(-1.05, py, 0.3);
                    y.line(&[(-1.25, py + 0.2), (-0.85, py - 0.2)]);
                } else {
                    y.poly(&[(-1.25, py - 0.2), (-0.85, py - 0.2), (-0.85, py + 0.2), (-1.25, py + 0.2)]);
                }
            }
        }
        // Universal motor: M in a circle, a small sine under it (runs on AC), the series field as two bumps on each lead.
        UniversalMotor { .. } => {
            for sd in [-1.0f32, 1.0] {
                y.line(&[(sd * 2.0, 0.0), (sd * 1.9, 0.0)]);
                y.line(&[(sd * 1.3, 0.0), (sd * 1.0, 0.0)]);
                for cx in [1.75, 1.45] {
                    y.arc(sd * cx, 0.0, 0.15, std::f32::consts::PI, std::f32::consts::TAU);
                }
            }
            y.circle(0.0, 0.0, 1.0);
            y.text(0.0, -0.2, "M", 0.9);
            wave_glyph(&y, Waveform::Sine, 0.0, 0.5, 0.4);
            y.text(-1.45, -0.6, "+", 0.6);
        }
        // KiCad power port: + bar with text above, − inverted triangle with text below, signal = wave in a circle.
        Rail { wave, offset, .. } => {
            let t = rail_text(k);
            match wave {
                Waveform::Dc if *offset < 0.0 => {
                    y.line(&[(0.0, 0.0), (0.0, 0.5)]);
                    y.poly(&[(-0.5, 0.5), (0.5, 0.5), (0.0, 1.1)]);
                    y.atext(0.0, 1.55, &t, 0.6);
                }
                Waveform::Dc => {
                    y.line(&[(0.0, 0.0), (0.0, -1.0)]);
                    y.line(&[(-0.6, -1.0), (0.6, -1.0)]);
                    y.atext(0.0, -1.5, &t, 0.6);
                }
                _ => {
                    y.line(&[(0.0, 0.0), (0.0, -0.6)]);
                    y.head((0.0, -0.6), (0.0, -1.0), col);
                    y.circle(0.0, -1.4, 0.8);
                    wave_glyph(&y, *wave, 0.0, -1.4, 0.8);
                    y.atext(0.0, -2.75, &t, 0.5);
                }
            }
        }
        NetLabel { name, dir } => {
            if name == "GND" || name == "0" {
                ground(&y);
            } else {
                let w = label_w(name);
                let (outline, mid, _) = label_shape(*dir, w);
                y.poly(&outline);
                y.atext(mid, 0.0, name, 0.7);
            }
        }
        Electrolytic { .. } => {
            lead(-0.25, 0.25);
            y.line(&[(-0.25, -0.8), (-0.25, 0.8)]);
            y.line(&bez((0.5, -0.8), (0.0, 0.0), (0.5, 0.8)));
            y.text(-0.75, -0.7, "+", 0.7);
        }
        SwitchSpdt { to_b } => {
            y.line(&[(-2.0, 0.0), (-1.0, 0.0)]);
            y.line(&[(2.0, -1.0), (1.0, -1.0)]);
            y.line(&[(2.0, 1.0), (1.0, 1.0)]);
            for (x, yy) in [(-1.0, 0.0), (1.0, -1.0), (1.0, 1.0)] {
                y.dot(x, yy);
            }
            y.line(&[(-1.0, 0.0), (1.0, if *to_b { 1.0 } else { -1.0 })]);
        }
        Optocoupler { .. } => {
            y.poly(&[(-2.0, -1.7), (2.0, -1.7), (2.0, 1.7), (-2.0, 1.7)]);
            y.line(&[(-3.0, -1.0), (-1.2, -1.0), (-1.2, -0.5)]);
            y.line(&[(-3.0, 1.0), (-1.2, 1.0), (-1.2, 0.3)]);
            y.poly(&[(-1.6, -0.5), (-0.8, -0.5), (-1.2, 0.3)]);
            y.line(&[(-1.6, 0.3), (-0.8, 0.3)]);
            for yy in [-0.5, 0.1] {
                y.line(&[(-0.4, yy), (0.3, yy)]);
                y.head((0.5, yy), (1.0, 0.0), col);
            }
            y.line(&[(1.0, -0.6), (1.0, 0.6)]);
            y.line(&[(1.0, -0.3), (1.5, -0.7), (1.5, -1.0), (3.0, -1.0)]);
            y.line(&[(1.0, 0.3), (1.5, 0.7), (1.5, 1.0), (3.0, 1.0)]);
            y.head((1.5, 0.7), (0.5, 0.4), col);
        }
        Igbt { .. } => {
            y.line(&[(-2.0, 0.0), (-0.9, 0.0)]);
            y.line(&[(-0.9, -0.8), (-0.9, 0.8)]);
            y.line(&[(-0.5, -0.9), (-0.5, 0.9)]);
            y.line(&[(-0.5, -0.45), (1.0, -1.2), (1.0, -2.0)]);
            y.line(&[(-0.5, 0.45), (1.0, 1.2), (1.0, 2.0)]);
            y.head((0.8, 1.1), (1.5, 0.75), col);
        }
        LogicInput { high, .. } => {
            y.poly(&[(-1.2, -0.7), (0.5, -0.7), (1.0, 0.0), (0.5, 0.7), (-1.2, 0.7)]);
            y.line(&[(1.0, 0.0), (2.0, 0.0)]);
            y.text(-0.3, 0.0, if *high { "1" } else { "0" }, 0.9);
        }
        LogicProbe => {
            y.line(&[(0.0, 0.0), (0.6, 0.0)]);
            y.circle(1.1, 0.0, 0.5);
            y.dot(1.1, 0.0);
        }
        Clock { .. } => {
            y.poly(&[(-1.2, -0.8), (1.0, -0.8), (1.0, 0.8), (-1.2, 0.8)]);
            y.line(&[(1.0, 0.0), (2.0, 0.0)]);
            y.line(&[(-0.9, 0.35), (-0.9, -0.35), (-0.4, -0.35), (-0.4, 0.35), (0.1, 0.35), (0.1, -0.35), (0.6, -0.35), (0.6, 0.35)]);
        }
        Ground => ground(&y),
        Resistor { .. } => {
            lead(-1.0, 1.0);
            y.poly(&[(-1.0, -0.4), (1.0, -0.4), (1.0, 0.4), (-1.0, 0.4)]);
        }
        Potentiometer { .. } => {
            lead(-1.0, 1.0);
            y.poly(&[(-1.0, -0.4), (1.0, -0.4), (1.0, 0.4), (-1.0, 0.4)]);
            y.line(&[(0.0, -2.0), (0.0, -0.5)]);
            y.head((0.0, -0.4), (0.0, 1.0), col);
        }
        Capacitor { .. } => {
            lead(-0.25, 0.25);
            y.line(&[(-0.25, -0.8), (-0.25, 0.8)]);
            y.line(&[(0.25, -0.8), (0.25, 0.8)]);
        }
        Inductor { .. } => {
            lead(-1.2, 1.2);
            for i in 0..4 {
                y.arc(-0.9 + 0.6 * i as f32, 0.0, 0.3, std::f32::consts::PI, std::f32::consts::TAU);
            }
        }
        // Windings from `overlay::winding`, which the current dots follow too.
        Transformer { .. } | CenterTapTransformer { .. } => {
            y.line(&[(-2.0, -2.0), (-0.5, -2.0), (-0.5, -1.2)]);
            y.line(&[(-2.0, 2.0), (-0.5, 2.0), (-0.5, 1.2)]);
            y.line(&[(2.0, -2.0), (0.5, -2.0), (0.5, -1.2)]);
            y.line(&[(2.0, 2.0), (0.5, 2.0), (0.5, 1.2)]);
            y.line(&crate::overlay::winding(-0.5, -1.2, 3, 0.4, -1.0));
            if matches!(k, CenterTapTransformer { .. }) {
                y.line(&crate::overlay::winding(0.5, -1.2, 4, 0.3, 1.0));
                y.line(&[(0.5, 0.0), (2.0, 0.0)]);
                y.dot(0.5, 0.0);
            } else {
                y.line(&crate::overlay::winding(0.5, -1.2, 3, 0.4, 1.0));
            }
            y.line(&[(-0.1, -1.2), (-0.1, 1.2)]);
            y.line(&[(0.1, -1.2), (0.1, 1.2)]);
        }
        VoltageSource { wave, .. } => {
            lead(-1.0, 1.0);
            y.circle(0.0, 0.0, 1.0);
            match wave {
                Waveform::Dc => {
                    y.text(-0.45, 0.0, "+", 0.9);
                    y.text(0.45, 0.0, "−", 0.9);
                }
                _ => {
                    y.text(-1.45, -0.5, "+", 0.6);
                    wave_glyph(&y, *wave, 0.0, 0.0, 1.0);
                }
            }
        }
        CurrentSource { .. } => {
            lead(-1.0, 1.0);
            y.circle(0.0, 0.0, 1.0);
            y.line(&[(0.5, 0.0), (-0.5, 0.0)]);
            y.head((-0.6, 0.0), (-1.0, 0.0), col);
            y.text(-1.45, -0.5, "+", 0.6);
        }
        Diode { .. } | Led { .. } | Zener { .. } => {
            lead(-0.6, 0.6);
            y.poly(&[(-0.6, -0.6), (-0.6, 0.6), (0.6, 0.0)]);
            y.line(&[(0.6, -0.6), (0.6, 0.6)]);
            if let Zener { .. } = k {
                y.line(&[(0.9, -0.6), (0.6, -0.6)]);
                y.line(&[(0.6, 0.6), (0.3, 0.6)]);
            }
            if let Led { color, .. } = k {
                let lc = Color32::from_rgb((color >> 16) as u8, (color >> 8) as u8, *color as u8);
                for dx in [0.0, 0.5] {
                    y.p.line_segment([y.pt(-0.1 + dx, -0.8), y.pt(0.5 + dx, -1.4)], Stroke::new(st.width, lc));
                    y.head((0.5 + dx, -1.4), (1.0, -1.0), lc);
                }
            }
        }
        Npn { .. } | Pnp { .. } => {
            y.line(&[(-2.0, 0.0), (-0.5, 0.0)]);
            y.line(&[(-0.5, -1.0), (-0.5, 1.0)]);
            y.line(&[(-0.5, -0.4), (1.0, -1.2), (1.0, -2.0)]);
            y.line(&[(-0.5, 0.4), (1.0, 1.2), (1.0, 2.0)]);
            y.circle(0.1, 0.0, 1.55);
            if matches!(k, Npn { .. }) {
                y.head((0.8, 1.1), (1.5, 0.8), col);
            } else {
                y.head((-0.4, 0.45), (-1.5, -0.8), col);
            }
        }
        NMos { .. } | PMos { .. } => {
            y.line(&[(-2.0, 0.0), (-0.9, 0.0)]);
            y.line(&[(-0.9, -0.8), (-0.9, 0.8)]);
            for (a, b) in [(-1.0, -0.6), (-0.2, 0.2), (0.6, 1.0)] {
                y.line(&[(-0.5, a), (-0.5, b)]);
            }
            y.line(&[(-0.5, -0.8), (1.0, -0.8), (1.0, -2.0)]);
            y.line(&[(-0.5, 0.8), (1.0, 0.8), (1.0, 2.0)]);
            y.line(&[(-0.5, 0.0), (0.3, 0.0), (0.3, 0.8)]);
            if matches!(k, NMos { .. }) {
                y.head((-0.5, 0.0), (-1.0, 0.0), col);
            } else {
                y.head((0.3, 0.0), (1.0, 0.0), col);
            }
        }
        OpAmp { .. } => {
            y.line(&[(-3.0, -1.0), (-2.0, -1.0)]);
            y.line(&[(-3.0, 1.0), (-2.0, 1.0)]);
            y.line(&[(2.0, 0.0), (3.0, 0.0)]);
            y.poly(&[(-2.0, -2.0), (-2.0, 2.0), (2.0, 0.0)]);
            y.text(-1.5, -1.0, "+", 0.8);
            y.text(-1.5, 1.0, "−", 0.8);
        }
        Logic { gate, .. } => {
            let single = matches!(gate, Gate::Not | Gate::Buffer);
            let inv = gate_inverted(*gate);
            let out = if inv { 1.6 } else { 1.2 };
            let xl = if matches!(gate, Gate::And | Gate::Nand) { -1.6 } else { -1.3 };
            if single {
                y.line(&[(-3.0, 0.0), (-1.2, 0.0)]);
                y.poly(&[(-1.2, -1.0), (-1.2, 1.0), (1.2, 0.0)]);
            } else {
                y.line(&[(-3.0, -1.0), (xl, -1.0)]);
                y.line(&[(-3.0, 1.0), (xl, 1.0)]);
                match gate {
                    Gate::And | Gate::Nand => {
                        y.line(&[(0.0, -1.2), (-1.6, -1.2), (-1.6, 1.2), (0.0, 1.2)]);
                        y.arc(0.0, 0.0, 1.2, -std::f32::consts::FRAC_PI_2, std::f32::consts::FRAC_PI_2);
                    }
                    _ => {
                        let mut top = bez((-1.6, -1.2), (0.0, -1.2), (1.2, 0.0));
                        let bot = bez((-1.6, 1.2), (0.0, 1.2), (1.2, 0.0));
                        top.extend(bot.into_iter().rev());
                        y.line(&top);
                        y.line(&bez((-1.6, -1.2), (-1.0, 0.0), (-1.6, 1.2)));
                        if matches!(gate, Gate::Xor | Gate::Xnor) {
                            y.line(&bez((-2.0, -1.2), (-1.4, 0.0), (-2.0, 1.2)));
                        }
                    }
                }
            }
            if inv {
                y.circle(1.4, 0.0, 0.2);
            }
            y.line(&[(out, 0.0), (3.0, 0.0)]);
        }
        DFlipFlop { .. } => {
            for dy in [-1.0, 1.0] {
                y.line(&[(-3.0, dy), (-2.0, dy)]);
                y.line(&[(2.0, dy), (3.0, dy)]);
            }
            y.poly(&[(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)]);
            y.text(-1.5, -1.0, "D", 0.7);
            y.poly(&[(-2.0, 0.6), (-1.6, 1.0), (-2.0, 1.4)]);
            y.text(1.5, -1.0, "Q", 0.7);
            y.text(1.5, 1.0, "Q", 0.7);
            y.line(&[(1.3, 0.55), (1.7, 0.55)]);
        }
        Switch { closed } => {
            lead(-1.0, 1.0);
            y.dot(-1.0, 0.0);
            y.dot(1.0, 0.0);
            y.line(&if *closed { [(-1.0, 0.0), (1.0, 0.0)] } else { [(-1.0, 0.0), (0.9, -0.9)] });
        }
        PushButton { pressed } => {
            lead(-1.0, 1.0);
            y.dot(-1.0, 0.0);
            y.dot(1.0, 0.0);
            let by = if *pressed { 0.0 } else { -0.5 };
            y.line(&[(-1.0, by), (1.0, by)]);
            y.line(&[(0.0, by - 0.1), (0.0, by - 0.8)]);
            y.line(&[(-0.4, by - 0.8), (0.4, by - 0.8)]);
        }
        Lamp { .. } => {
            lead(-1.0, 1.0);
            y.circle(0.0, 0.0, 1.0);
            y.line(&[(-0.7, -0.7), (0.7, 0.7)]);
            y.line(&[(-0.7, 0.7), (0.7, -0.7)]);
        }
        Voltmeter | Ammeter => {
            lead(-1.0, 1.0);
            y.circle(0.0, 0.0, 1.0);
            y.text(0.0, 0.0, if matches!(k, Voltmeter) { "V" } else { "A" }, 1.0);
            y.text(-1.45, -0.5, "+", 0.6);
        }
        Oscilloscope => {
            y.line(&[(-2.0, -1.0), (-1.5, -1.0)]);
            y.line(&[(-2.0, 1.0), (-1.5, 1.0)]);
            y.line(&[(0.0, 1.5), (0.0, 2.0)]);
            y.poly(&[(-1.5, -1.5), (1.6, -1.5), (1.6, 1.5), (-1.5, 1.5)]);
            y.text(-0.9, -1.0, "CH1", 0.45);
            y.text(-0.9, 1.0, "CH2", 0.45);
            y.text(0.6, 1.15, "COM", 0.4);
            let pts: Vec<_> = (0..=12).map(|i| (0.3 + 1.0 * i as f32 / 12.0, -0.3 * (i as f32 / 12.0 * std::f32::consts::TAU).sin())).collect();
            y.line(&pts);
        }
        Battery { .. } => {
            lead(-0.6, 0.6);
            for (x, h) in [(-0.6, 0.8), (-0.2, 0.45), (0.2, 0.8), (0.6, 0.45)] {
                y.line(&[(x, -h), (x, h)]);
            }
            y.text(-1.2, -0.7, "+", 0.6);
        }
        SymSupply { .. } => {
            y.line(&[(0.0, -3.0), (0.0, -1.6)]);
            y.line(&[(-0.7, -1.6), (0.7, -1.6)]);
            y.line(&[(-0.4, -1.2), (0.4, -1.2)]);
            y.line(&[(0.0, -1.2), (0.0, 0.4)]);
            y.line(&[(-0.7, 0.4), (0.7, 0.4)]);
            y.line(&[(-0.4, 0.8), (0.4, 0.8)]);
            y.line(&[(0.0, 0.8), (0.0, 3.0)]);
            y.line(&[(0.0, 0.0), (2.0, 0.0)]);
            y.dot(0.0, 0.0);
            y.text(-1.0, -2.4, "+V", 0.5);
            y.text(1.3, -0.4, "0", 0.5);
            y.text(-1.0, 2.4, "−V", 0.5);
        }
        Regulator { vout, .. } | BuckRegulator { vout, .. } | TempSensor { temp_c: vout } => {
            // Three-pin IC box: pins left, right and bottom.
            y.line(&[(-3.0, 0.0), (-2.0, 0.0)]);
            y.line(&[(2.0, 0.0), (3.0, 0.0)]);
            y.line(&[(0.0, 1.2), (0.0, 2.0)]);
            y.poly(&[(-2.0, -1.2), (2.0, -1.2), (2.0, 1.2), (-2.0, 1.2)]);
            // LM317 / LM337 style (|vout| = 1.25 V): the bottom pin is ADJ.
            let adj = matches!(k, Regulator { .. }) && vout.abs() <= 1.25 + 1e-9;
            let (title, l, r, b) = match k {
                BuckRegulator { .. } => ("BUCK", "IN", "OUT", "GND"),
                TempSensor { .. } => ("LM35", "+Vs", "OUT", "GND"),
                _ if adj => ("317", "IN", "OUT", "ADJ"),
                _ if *vout < 0.0 => ("79xx", "IN", "OUT", "GND"),
                _ => ("78xx", "IN", "OUT", "GND"),
            };
            // Upright at every rotation: pin names hug their pin, the title sits towards the side
            // without pins (a smaller title beside the side pin when the box stands upright).
            y.pin_text(-2.0, 0.0, (1.0, 0.0), l, 0.4, false);
            y.pin_text(2.0, 0.0, (-1.0, 0.0), r, 0.4, false);
            y.pin_text(0.0, 1.2, (0.0, -1.0), b, 0.35, false);
            let free = y.pt(0.0, -1.0) - y.pt(0.0, 0.0);
            let free = free / free.length();
            let (tc, gc, size) = if rot % 2 == 0 { (free * 0.45, -free * 0.3, 0.7) } else { (egui::vec2(free.x * 0.4, -0.55), egui::vec2(free.x * 0.4, 0.75), 0.5) };
            y.upright(tc.x, tc.y).text(0.0, 0.0, title, size);
            let g = y.upright(gc.x, gc.y);
            if matches!(k, BuckRegulator { .. }) {
                // Switching: a small inductor under the title.
                for cx in [-0.4, 0.0, 0.4] {
                    g.arc(cx, 0.0, 0.2, std::f32::consts::PI, std::f32::consts::TAU);
                }
            }
            if matches!(k, TempSensor { .. }) {
                // Thermometer: bulb and stem.
                g.circle(0.0, 0.05, 0.15);
                g.line(&[(0.0, -0.1), (0.0, -0.35)]);
            }
        }
        // TL431: Zener-like diode, triangle towards K, REF lead to the triangle from below.
        ShuntRef { .. } => {
            lead(-0.6, 0.6);
            y.poly(&[(-0.6, -0.6), (-0.6, 0.6), (0.6, 0.0)]);
            y.line(&[(0.9, -0.6), (0.6, -0.6), (0.6, 0.6), (0.3, 0.6)]);
            y.line(&[(0.0, 2.0), (0.0, 0.3)]);
            y.text(0.5, 1.4, "REF", 0.35);
        }
        // MOC3021: the optocoupler's LED and light arrows, a vertical triac on the output side.
        OptoTriac { .. } => {
            y.poly(&[(-2.0, -1.7), (2.0, -1.7), (2.0, 1.7), (-2.0, 1.7)]);
            y.line(&[(-3.0, -1.0), (-1.2, -1.0), (-1.2, -0.5)]);
            y.line(&[(-3.0, 1.0), (-1.2, 1.0), (-1.2, 0.3)]);
            y.poly(&[(-1.6, -0.5), (-0.8, -0.5), (-1.2, 0.3)]);
            y.line(&[(-1.6, 0.3), (-0.8, 0.3)]);
            for yy in [-0.5, 0.1] {
                y.line(&[(-0.5, yy), (0.2, yy)]);
                y.head((0.4, yy), (1.0, 0.0), col);
            }
            let cx = 1.2;
            y.line(&[(3.0, -1.0), (cx, -1.0), (cx, -0.6)]);
            y.line(&[(3.0, 1.0), (cx, 1.0), (cx, 0.6)]);
            y.line(&[(cx - 0.7, -0.6), (cx + 0.7, -0.6)]);
            y.line(&[(cx - 0.7, 0.6), (cx + 0.7, 0.6)]);
            y.poly(&[(cx - 0.65, -0.6), (cx - 0.05, -0.6), (cx - 0.35, 0.6)]);
            y.poly(&[(cx + 0.05, 0.6), (cx + 0.65, 0.6), (cx + 0.35, -0.6)]);
        }
        Bridge => {
            let r = std::f32::consts::FRAC_1_SQRT_2;
            for (a, b) in [((0.0, -2.0), (2.0, 0.0)), ((0.0, 2.0), (2.0, 0.0)), ((-2.0, 0.0), (0.0, -2.0)), ((-2.0, 0.0), (0.0, 2.0))] {
                let (m, d) = (((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0), ((b.0 - a.0) * r / 2.0f32.sqrt(), (b.1 - a.1) * r / 2.0f32.sqrt()));
                let n = (-d.1, d.0);
                let at = |t: f32, w: f32| (m.0 + d.0 * t + n.0 * w, m.1 + d.1 * t + n.1 * w);
                y.line(&[a, at(-0.3, 0.0)]);
                y.line(&[at(0.3, 0.0), b]);
                y.poly(&[at(-0.3, -0.4), at(-0.3, 0.4), at(0.3, 0.0)]);
                y.line(&[at(0.3, -0.4), at(0.3, 0.4)]);
            }
            y.line(&[(0.0, -3.0), (0.0, -2.0)]);
            y.line(&[(0.0, 2.0), (0.0, 3.0)]);
            y.line(&[(2.0, 0.0), (3.0, 0.0)]);
            y.line(&[(-3.0, 0.0), (-2.0, 0.0)]);
            y.text(0.5, -2.5, "~", 0.7);
            y.text(0.5, 2.5, "~", 0.7);
            y.text(2.5, -0.5, "+", 0.7);
            y.text(-2.5, -0.5, "−", 0.7);
        }
        Fuse { .. } => {
            lead(-1.0, 1.0);
            y.poly(&[(-1.0, -0.35), (1.0, -0.35), (1.0, 0.35), (-1.0, 0.35)]);
            y.line(&[(-1.0, 0.0), (1.0, 0.0)]);
        }
        DcMotor { .. } => {
            lead(-1.0, 1.0);
            y.circle(0.0, 0.0, 1.0);
            y.text(0.0, 0.0, "M", 1.0);
            y.text(-1.45, -0.5, "+", 0.6); // polarity: forward rotation when + is positive
        }
        Thyristor { .. } | Triac { .. } => {
            lead(-0.6, 0.6);
            if matches!(k, Thyristor { .. }) {
                y.poly(&[(-0.6, -0.6), (-0.6, 0.6), (0.6, 0.0)]);
                y.line(&[(0.6, -0.6), (0.6, 0.6)]);
            } else {
                y.line(&[(-0.6, -0.7), (-0.6, 0.7)]);
                y.line(&[(0.6, -0.7), (0.6, 0.7)]);
                y.poly(&[(-0.6, -0.65), (-0.6, -0.05), (0.6, -0.35)]);
                y.poly(&[(0.6, 0.05), (0.6, 0.65), (-0.6, 0.35)]);
            }
            y.line(&[(1.0, 2.0), (1.0, 1.0), (0.6, 0.7)]);
        }
        Schottky { .. } => {
            lead(-0.6, 0.6);
            y.poly(&[(-0.6, -0.6), (-0.6, 0.6), (0.6, 0.0)]);
            y.line(&[(0.9, -0.4), (0.9, -0.6), (0.6, -0.6), (0.6, 0.6), (0.3, 0.6), (0.3, 0.4)]);
        }
        NJfet { .. } | PJfet { .. } => {
            y.line(&[(-2.0, 0.0), (-0.3, 0.0)]);
            y.line(&[(-0.3, -1.2), (-0.3, 1.2)]);
            y.line(&[(1.0, -2.0), (1.0, -1.0), (-0.3, -1.0)]);
            y.line(&[(1.0, 2.0), (1.0, 1.0), (-0.3, 1.0)]);
            if matches!(k, NJfet { .. }) {
                y.head((-0.3, 0.0), (1.0, 0.0), col);
            } else {
                y.head((-1.1, 0.0), (-1.0, 0.0), col);
            }
        }
        Timer555 => {
            for (py, l, r) in [(-3.0, "RESET", "VCC"), (-2.0, "", "DIS"), (-1.0, "TRIG", ""), (0.0, "", "OUT"), (1.0, "CTRL", ""), (2.0, "", "THR"), (3.0, "GND", "")] {
                for (sx, name) in [(-1.0, l), (1.0, r)] {
                    if !name.is_empty() {
                        y.line(&[(sx * 4.0, py), (sx * 3.0, py)]);
                        y.pin_text(sx * 3.0, py, (-sx, 0.0), name, 0.42, true);
                    }
                }
            }
            y.poly(&[(-3.0, -3.5), (3.0, -3.5), (3.0, 3.5), (-3.0, 3.5)]);
            y.text(0.0, 0.0, "NE555", 0.7);
        }
        Comparator { .. } | OpAmp5 { .. } => {
            y.line(&[(-3.0, -1.0), (-2.0, -1.0)]);
            y.line(&[(-3.0, 1.0), (-2.0, 1.0)]);
            y.line(&[(2.0, 0.0), (3.0, 0.0)]);
            y.poly(&[(-2.0, -2.0), (-2.0, 2.0), (2.0, 0.0)]);
            y.text(-1.5, -1.0, "+", 0.8);
            y.text(-1.5, 1.0, "−", 0.8);
            if matches!(k, Comparator { .. }) {
                y.line(&[(-0.3, 0.4), (0.1, 0.4), (0.1, -0.4), (0.5, -0.4)]);
            } else {
                y.line(&[(0.0, -2.0), (0.0, -1.0)]);
                y.line(&[(0.0, 2.0), (0.0, 1.0)]);
                y.text(0.6, -1.6, "V+", 0.4);
                y.text(0.6, 1.6, "V−", 0.4);
            }
        }
        Crystal { .. } => {
            lead(-0.55, 0.55);
            y.line(&[(-0.55, -0.7), (-0.55, 0.7)]);
            y.line(&[(0.55, -0.7), (0.55, 0.7)]);
            y.poly(&[(-0.25, -0.5), (0.25, -0.5), (0.25, 0.5), (-0.25, 0.5)]);
        }
        Ldr { .. } | Thermistor { .. } => {
            lead(-1.0, 1.0);
            y.poly(&[(-1.0, -0.4), (1.0, -0.4), (1.0, 0.4), (-1.0, 0.4)]);
            if matches!(k, Ldr { .. }) {
                for dx in [0.0, 0.7] {
                    y.line(&[(-1.0 + dx, -1.5), (-0.4 + dx, -0.7)]);
                    y.head((-0.35 + dx, -0.6), (0.6, 0.9), col);
                }
            } else {
                y.line(&[(-1.0, 0.9), (1.0, -0.9)]);
                y.text(-0.8, -1.0, "−t°", 0.5);
            }
        }
        Buzzer { .. } => {
            lead(-0.8, 0.8);
            y.line(&[(-0.8, 0.0), (0.8, 0.0)]);
            y.arc(0.0, 0.0, 0.8, std::f32::consts::PI, std::f32::consts::TAU);
            for r in [1.1, 1.4] {
                y.arc(0.0, 0.0, r, 1.3 * std::f32::consts::PI, 1.7 * std::f32::consts::PI);
            }
            y.text(-1.3, -0.4, "+", 0.6);
        }
        Speaker { .. } => {
            y.line(&[(-2.0, 0.0), (-1.0, 0.0)]);
            y.line(&[(2.0, 0.0), (1.6, 0.0), (1.6, 1.4), (-0.7, 1.4), (-0.7, 0.5)]);
            y.poly(&[(-1.0, -0.5), (-0.4, -0.5), (-0.4, 0.5), (-1.0, 0.5)]);
            y.poly(&[(-0.4, -0.5), (0.6, -1.1), (0.6, 1.1), (-0.4, 0.5)]);
            y.text(-1.5, -0.4, "+", 0.6);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mains_value_text() {
        let mains = Kind::catalog().into_iter().find(|k| k.name() == "AC Mains").unwrap();
        assert_eq!(value_text(&mains), "230 V~ 50 Hz");
    }

    #[test]
    fn bbox_contains_all_pins() {
        for k in Kind::catalog() {
            for rot in 0..4 {
                let (lo, hi) = bbox(&k, rot);
                for &o in k.pin_offsets() {
                    let (x, y) = circuit::rotate(o, rot);
                    let (x, y) = (x as f32, y as f32);
                    assert!(x >= lo.x && x <= hi.x && y >= lo.y && y <= hi.y, "{k:?} rot {rot}: pin {o:?} outside bbox");
                }
            }
        }
    }

    /// Renders every catalog kind (plus extra rotations) to target/shots/symbols.png. Run with --ignored.
    #[test]
    #[ignore]
    fn symbol_sheet() {
        let s = 20.0;
        let mut items: Vec<(Kind, u8)> = Kind::catalog().into_iter().map(|k| (k, 0)).collect();
        for k in [Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, Kind::RelaySpdt { coil_ohms: 100.0, pull_in: 5.0 }, Kind::Optocoupler { ctr: 1.0 }, Kind::Electrolytic { farads: 1e-6, esr: 0.1 }, Kind::SwitchSpdt { to_b: true }, Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, Kind::RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching: false }, Kind::CenterTapTransformer { lp: 10.0, ratio: 0.05 }, Kind::Varistor { volts: 430.0 }, Kind::Connector { pins: 3, style: circuit::ConnStyle::Screw }, Kind::UniversalMotor { ohms: 5.0, henries: 0.05, k: 0.1, inertia: 1e-3, load: 0.0 }, Kind::ShuntRef { vref: 2.495 }, Kind::BuckRegulator { vout: 5.0, eff: 0.85 }, Kind::TempSensor { temp_c: 25.0 }, Kind::OptoTriac { ift: 10e-3 }, Kind::Regulator { vout: 5.0, dropout: 2.0, iq: 1e-3 }, Kind::Timer555, Kind::OpAmp5 { gain: 1e5 }, Kind::Oscilloscope] {
            items.extend((1..4).map(|r| (k.clone(), r)));
        }
        let (cw, ch, cols) = (10.0 * s, 8.0 * s, 6usize);
        let rows = items.len().div_ceil(cols);
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/shots");
        std::fs::create_dir_all(&dir).unwrap();
        // Dark sheet, then light sheet (symbols.png, symbols_light.png).
        for (file, fg, bg) in [("symbols.png", Color32::from_gray(230), Color32::from_gray(30)), ("symbols_light.png", Color32::from_gray(25), Color32::from_gray(250))] {
            let items = items.clone();
            let mut h = egui_kittest::Harness::builder().with_size(egui::vec2(cw * cols as f32, ch * rows as f32)).build_ui(move |ui| {
                ui.painter().rect_filled(ui.max_rect(), 0.0, bg);
                for (i, (k, rot)) in items.iter().enumerate() {
                    let origin = ui.min_rect().min + egui::vec2((i % cols) as f32 * cw, (i / cols) as f32 * ch);
                    let c = origin + egui::vec2(cw / 2.0, ch / 2.0 - s);
                    draw(ui.painter(), k, c, *rot, s, fg);
                    for &o in k.pin_offsets() {
                        let (x, y) = circuit::rotate(o, *rot);
                        ui.painter().circle_filled(c + egui::vec2(x as f32, y as f32) * s, 2.5, Color32::RED);
                    }
                    let t = format!("{} r{rot}  {}", k.name(), value_text(k));
                    ui.painter().text(origin + egui::vec2(cw / 2.0, ch - 14.0), Align2::CENTER_CENTER, t, FontId::proportional(12.0), Color32::GRAY);
                }
            });
            h.run();
            h.render().expect("wgpu render failed").save(dir.join(file)).unwrap();
        }
    }
}
