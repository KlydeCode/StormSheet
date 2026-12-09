//! "Limites" section of the inspector: the component's ratings and the live stress evaluation
//! (dissipated power, overstress alerts).
use super::si::{format_si, parse_si};
use crate::theme::palette;
use circuit::{Component, Rating};
use egui::{RichText, TextEdit, Ui};
use sim::stress::{Stress, StressIssue, StressKind};

/// Rating of the built-in part `name` (imported models carry none).
pub fn part_rating(name: &str) -> Rating {
    circuit::parts().iter().find(|p| p.name == name).map_or(Rating::NONE, |p| p.rating)
}

/// A real part was (re)chosen: take its limits.
pub fn adopt_part(c: &mut Component) {
    let Some(name) = &c.part else { return };
    c.rating = part_rating(name);
}

/// "32 V" style readout with a French decimal comma.
fn val(v: f64, unit: &str) -> String {
    let s = format_si(v, unit).replace('.', ",");
    let n = s.find(|ch: char| !(ch.is_ascii_digit() || ch == ',' || ch == '-')).unwrap_or(s.len());
    format!("{} {}", &s[..n], &s[n..])
}

/// Alert text in French with its values, e.g. "Surtension : 32 V > 25 V".
pub fn issue_text(i: &StressIssue) -> String {
    let (what, unit) = match i.what {
        StressKind::OverVoltage => ("Surtension", "V"),
        StressKind::ReverseVoltage => ("Tension inverse sur un électrolytique", "V"),
        StressKind::OverCurrent => ("Surintensité", "A"),
        StressKind::OverPower => ("Puissance dépassée", "W"),
    };
    format!("{what} : {} > {}", val(i.value, unit), val(i.limit, unit))
}

/// Optional limit: empty text = not checked.
fn opt_field(ui: &mut Ui, begin: &mut bool, changed: &mut bool, label: &str, v: &mut Option<f64>, unit: &str) {
    let l = ui.label(label);
    let id = ui.scope_id().with(("rating", label));
    let shown = v.map_or(String::new(), |x| format_si(x, unit));
    let mut text = if ui.memory(|m| m.has_focus(id)) { ui.data_mut(|d| d.get_temp::<String>(id)).unwrap_or(shown) } else { shown };
    let r = ui.add(TextEdit::singleline(&mut text).id(id).hint_text("non vérifiée").desired_width(f32::INFINITY).align(egui::Align2::RIGHT_CENTER)).labelled_by(l.id);
    if r.has_focus() {
        ui.data_mut(|d| d.insert_temp(id, text.clone()));
    }
    *begin |= r.gained_focus();
    if r.changed() {
        let new = if text.trim().is_empty() { None } else { parse_si(&text).filter(|x| *x > 0.0) };
        if new.is_some() || text.trim().is_empty() {
            *v = new;
            *changed = true;
        }
    }
    ui.end_row();
}

/// Draws the section; returns (begin an undo step, values changed).
pub fn show(ui: &mut Ui, c: &mut Component, i: usize, stress: Option<&Stress>) -> (bool, bool) {
    let (mut begin, mut changed) = (false, false);
    let col = palette(ui.ctx());
    ui.separator();
    ui.label(RichText::new("Limites").strong());
    let presets = Rating::presets(&c.kind);
    egui::Grid::new("rating_grid").num_columns(2).min_col_width(96.0).spacing([12.0, 8.0]).show(ui, |ui| {
        // Generic passives: standard ratings.
        if !presets.is_empty() {
            let current = presets.iter().find(|(_, r)| *r == c.rating).map(|p| p.0);
            ui.label("Calibre");
            let mut pick = None;
            let r = egui::ComboBox::from_id_salt("rating_preset").width(ui.available_width()).selected_text(current.unwrap_or(if c.rating.is_empty() { "Aucun" } else { "Personnalisé" })).show_ui(ui, |ui| {
                for (n, r) in &presets {
                    if ui.selectable_label(current == Some(*n), *n).clicked() {
                        pick = Some(*r);
                    }
                }
            });
            r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Calibre"));
            ui.end_row();
            if let Some(r) = pick {
                begin = true;
                changed = true;
                c.rating = r;
            }
        }
        opt_field(ui, &mut begin, &mut changed, "Tension max", &mut c.rating.vmax, "V");
        opt_field(ui, &mut begin, &mut changed, "Courant max", &mut c.rating.imax, "A");
        opt_field(ui, &mut begin, &mut changed, "Puissance max", &mut c.rating.pmax, "W");
        let Some(st) = stress else { return };
        if !c.rating.is_empty() {
            ui.label("P dissipée");
            ui.label(RichText::new(val(st.power(i).max(0.0), "W")).monospace());
            ui.end_row();
        }
    });
    if c.rating.is_empty() {
        ui.label(RichText::new("Aucune limite : choisissez un calibre ou un modèle réel pour surveiller ce composant.").small().weak());
    }
    if let Some(st) = stress {
        for issue in st.issues().iter().filter(|x| x.comp == i) {
            ui.label(RichText::new(format!("{}  {}", crate::icons::ph::WARNING_OCTAGON, issue_text(issue))).color(col.error));
        }
    }
    (begin, changed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alert_texts_are_french_with_values() {
        let t = |what, value, limit| issue_text(&StressIssue { comp: 0, what, value, limit });
        assert_eq!(t(StressKind::OverVoltage, 32.0, 25.0), "Surtension : 32 V > 25 V");
        assert_eq!(t(StressKind::OverPower, 0.4, 0.25), "Puissance dépassée : 400 mW > 250 mW");
        assert_eq!(t(StressKind::ReverseVoltage, 5.0, 1.0), "Tension inverse sur un électrolytique : 5 V > 1 V");
        assert_eq!(t(StressKind::OverCurrent, 1.25, 1.0), "Surintensité : 1,25 A > 1 A");
    }

    #[test]
    fn adopting_a_part_takes_its_rating() {
        let mut c = Component { kind: circuit::Kind::Resistor { ohms: 1.0 }, pos: (0, 0), rot: 0, label: String::new(), part: None, rating: Rating { vmax: Some(9.0), ..Rating::NONE } };
        adopt_part(&mut c);
        assert_eq!(c.rating.vmax, Some(9.0), "generic: the user's values stay");
        c.part = Some("LM7805".into());
        adopt_part(&mut c);
        assert_eq!(c.rating, part_rating("LM7805"));
        assert!(c.rating.vmax.is_some());
    }
}
