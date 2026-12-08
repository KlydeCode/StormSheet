//! Real vector icons (Phosphor icon font) instead of emojis. CONTRACT: write `icons::ph::PLAY`
//! etc. in any label/button text; `install` (called by theme::apply) registers the font.
//! Never put emojis in the UI: the bundled fonts have no emoji glyphs (tests panic on them).
pub use egui_phosphor::regular as ph;

pub fn install(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    egui_phosphor::add_to_fonts(&mut fonts, egui_phosphor::Variant::Regular);
    // Also in monospace (after Hack, which keeps a-z), for the ↓/↑ current arrows of pin readouts.
    let mono = fonts.families.entry(egui::FontFamily::Monospace).or_default();
    mono.insert(mono.len().min(1), "phosphor".into());
    ctx.set_fonts(fonts);
}
