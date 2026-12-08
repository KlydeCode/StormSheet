//! Shared colors. CONTRACT: every painter (canvas, symbols, overlay, scope chrome) takes its
//! colors from `palette(ctx)` so the dark/light toggle (owned by the shell task) recolors all.
use egui::Color32;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Palette {
    pub canvas_bg: Color32,
    pub grid: Color32,
    pub symbol: Color32,
    pub wire: Color32,
    pub pin: Color32,
    pub junction: Color32,
    pub text: Color32,
    pub value_text: Color32,
    pub selection: Color32,
    pub accent: Color32,
    pub ghost: Color32,
    pub error: Color32,
    pub warning: Color32,
    pub ok: Color32,
    /// Side panels / menu bar background, cards on top of it, and hairlines.
    pub panel: Color32,
    pub card: Color32,
    pub border: Color32,
}

pub const DARK: Palette = Palette {
    canvas_bg: Color32::from_rgb(20, 23, 28),
    grid: Color32::from_rgb(62, 68, 80),
    symbol: Color32::from_rgb(235, 205, 110),
    wire: Color32::from_rgb(70, 200, 120),
    pin: Color32::from_rgb(200, 90, 90),
    junction: Color32::from_rgb(70, 200, 120),
    text: Color32::from_rgb(225, 228, 235),
    value_text: Color32::from_rgb(170, 180, 195),
    selection: Color32::from_rgb(90, 175, 255),
    accent: Color32::from_rgb(90, 175, 255),
    ghost: Color32::from_rgba_premultiplied(120, 120, 120, 120),
    error: Color32::from_rgb(240, 80, 80),
    warning: Color32::from_rgb(240, 180, 60),
    ok: Color32::from_rgb(90, 210, 120),
    panel: Color32::from_rgb(30, 34, 41),
    card: Color32::from_rgb(40, 45, 54),
    border: Color32::from_rgb(58, 64, 76),
};

/// KiCad-like paper schematic.
pub const LIGHT: Palette = Palette {
    canvas_bg: Color32::from_rgb(250, 248, 240),
    grid: Color32::from_rgb(190, 190, 185),
    symbol: Color32::from_rgb(132, 0, 0),
    wire: Color32::from_rgb(0, 132, 0),
    pin: Color32::from_rgb(132, 0, 0),
    junction: Color32::from_rgb(0, 132, 0),
    text: Color32::from_rgb(20, 20, 20),
    value_text: Color32::from_rgb(0, 100, 100),
    selection: Color32::from_rgb(0, 110, 220),
    accent: Color32::from_rgb(0, 110, 220),
    ghost: Color32::from_rgba_premultiplied(90, 90, 90, 110),
    error: Color32::from_rgb(200, 30, 30),
    warning: Color32::from_rgb(200, 130, 0),
    ok: Color32::from_rgb(20, 140, 60),
    panel: Color32::from_rgb(238, 235, 224),
    card: Color32::from_rgb(250, 248, 240),
    border: Color32::from_rgb(205, 200, 185),
};

pub fn palette(ctx: &egui::Context) -> Palette {
    if ctx.theme() == egui::Theme::Dark { DARK } else { LIGHT }
}

fn visuals(p: &Palette, dark: bool) -> egui::Visuals {
    use egui::{CornerRadius, Stroke};
    let mut v = if dark { egui::Visuals::dark() } else { egui::Visuals::light() };
    let r = CornerRadius::same(6);
    v.panel_fill = p.panel;
    v.window_fill = p.card;
    v.window_stroke = Stroke::new(1.0, p.border);
    v.window_corner_radius = CornerRadius::same(10);
    v.menu_corner_radius = r;
    v.extreme_bg_color = if dark { p.canvas_bg } else { Color32::WHITE };
    v.faint_bg_color = p.card;
    v.hyperlink_color = p.accent;
    v.selection.bg_fill = p.accent.gamma_multiply(if dark { 0.45 } else { 0.30 });
    v.selection.stroke = Stroke::new(1.0, p.accent);
    let w = &mut v.widgets;
    w.noninteractive.bg_stroke = Stroke::new(1.0, p.border);
    w.noninteractive.fg_stroke.color = p.text;
    w.inactive.bg_fill = p.border; // slider rails, checkboxes: visible on card-coloured windows
    w.inactive.weak_bg_fill = p.card;
    w.inactive.bg_stroke = Stroke::new(1.0, p.border);
    w.inactive.fg_stroke.color = p.text;
    w.hovered.weak_bg_fill = p.accent.gamma_multiply(0.25);
    w.hovered.bg_fill = p.accent.gamma_multiply(0.25);
    w.hovered.bg_stroke = Stroke::new(1.0, p.accent);
    w.active.weak_bg_fill = p.accent.gamma_multiply(0.45);
    w.active.bg_fill = p.accent.gamma_multiply(0.45);
    w.active.bg_stroke = Stroke::new(1.0, p.accent);
    for x in [&mut w.noninteractive, &mut w.inactive, &mut w.hovered, &mut w.active, &mut w.open] {
        x.corner_radius = r;
    }
    v
}

/// Installs both themes (visuals, 14 px body font, airy spacing) and selects `dark`/light.
pub fn apply(ctx: &egui::Context, dark: bool) {
    use egui::{FontId, TextStyle};
    crate::icons::install(ctx);
    ctx.set_visuals_of(egui::Theme::Dark, visuals(&DARK, true));
    ctx.set_visuals_of(egui::Theme::Light, visuals(&LIGHT, false));
    ctx.all_styles_mut(|s| {
        s.text_styles.insert(TextStyle::Body, FontId::proportional(14.0));
        s.text_styles.insert(TextStyle::Button, FontId::proportional(14.0));
        s.text_styles.insert(TextStyle::Small, FontId::proportional(11.5));
        s.text_styles.insert(TextStyle::Monospace, FontId::monospace(13.5));
        s.text_styles.insert(TextStyle::Heading, FontId::proportional(18.0));
        s.spacing.item_spacing = egui::vec2(8.0, 6.0);
        s.spacing.button_padding = egui::vec2(8.0, 4.0);
        s.spacing.interact_size.y = 24.0;
        s.spacing.menu_margin = egui::Margin::same(8);
    });
    ctx.set_theme(if dark { egui::ThemePreference::Dark } else { egui::ThemePreference::Light });
}

const CANVAS_STYLE: &str = "canvas_style";

/// Schematic grid shown, and wire width factor (1.0 = default), from the preferences.
pub fn canvas_style(ctx: &egui::Context) -> (bool, f32) {
    ctx.data(|d| d.get_temp(egui::Id::unique(CANVAS_STYLE))).unwrap_or((true, 1.0))
}

pub fn set_canvas_style(ctx: &egui::Context, grid: bool, wire_width: f32) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::unique(CANVAS_STYLE), (grid, wire_width)));
}
