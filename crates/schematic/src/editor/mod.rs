//! Schematic editor. CONTRACT: `Editor::circuit` is the document; `show` draws the
//! canvas and returns the grid->screen transform so overlays (current dots) can be painted.
mod canvas;
mod chooser;
mod props;
mod rating;
mod symbols;
mod texts;

use circuit::{Circuit, Kind, Pos};
use egui::{Color32, Sense, Ui};
use serde::{Deserialize, Serialize};
use ui_common::si;
use crate::icons::ph;
use crate::theme::palette;
use std::collections::BTreeSet;
use std::sync::Arc;

pub use si::{fmt_si, format_si};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct View {
    /// Pixels per grid unit.
    pub zoom: f32,
    /// Screen offset of grid (0, 0) from the canvas' top-left corner.
    pub pan: [f32; 2],
}

/// A real part used by the circuit, with its parameters (so imported models travel with the file).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UsedPart {
    pub name: String,
    pub kind: Kind,
}
pub use symbols::bbox;
pub use texts::{FONT_PX, NOMINAL_SCALE, Placer, READING_ORDER, Texts};
pub use chooser::pin_names;
pub use rating::issue_text;

#[derive(Clone, PartialEq, Default)]
enum Tool {
    #[default]
    Select,
    Place(Kind),
    Wire,
}

enum Drag {
    None,
    Move { start: Pos, orig: Circuit, last: Pos, pushed: bool },
    Rubber { start: egui::Pos2 },
    /// A reference (`value` false) or value text dragged by `grab` (text centre minus pointer, grid units).
    Text { idx: usize, value: bool, grab: egui::Vec2, orig: Circuit, pushed: bool },
}

pub struct Editor {
    pub circuit: Circuit,
    /// Bumped on any change to the component set, positions, rotations or wires.
    pub topology_rev: u64,
    /// Bumped on value/property changes, including switch toggles.
    pub params_rev: u64,
    /// Index of the selected component when exactly one or more are selected (first one).
    pub selected: Option<usize>,
    sel_c: BTreeSet<usize>,
    sel_w: BTreeSet<usize>,
    undo: Vec<Circuit>,
    redo: Vec<Circuit>,
    tool: Tool,
    ghost_rot: u8,
    anchor: Option<Pos>,
    pan: Option<egui::Vec2>,
    scale: f32,
    /// Fit the drawing in the canvas on the next frame (a document opened without a saved view).
    fit: bool,
    drag: Drag,
    clip: Option<Circuit>,
    paste_n: i32,
    held_button: Option<usize>,
    status: Option<(String, bool)>,
    /// Set by the tool rail / Ctrl+L / Ctrl+F: opens the "Bibliothèque" window (owned by the canvas) next frame.
    open_library: bool,
    /// Placement/editing workflow state, owned by canvas.rs (workflow task).
    wf: canvas::Workflow,
    /// "Composants" tab: one entry per kind placed so far, with the value (and real part) last used.
    /// Kept in memory for the session.
    parts: Vec<(Kind, Option<String>)>,
    /// The "Composants" side panel is shown.
    pub parts_open: bool,
    /// Imported SPICE models ("Mes modèles"), persisted in models.json.
    pub models: Arc<Vec<UsedPart>>,
    /// Real part reference given to the components placed with the current `Tool::Place`.
    place_part: Option<String>,
    import_report: Option<ImportReport>,
    /// Live stress evaluation of the running simulation (set by the app; None when stopped).
    pub stress: Option<sim::stress::Stress>,
}

/// Result of "Importer des modèles SPICE…", shown in a window.
struct ImportReport {
    file: String,
    results: Vec<Result<library::SpiceModel, String>>,
    /// models.json could not be written.
    save_error: Option<String>,
}

fn models_path() -> Option<std::path::PathBuf> {
    ui_common::files::data_dir().map(|d| d.join("models.json"))
}

fn load_models() -> Vec<UsedPart> {
    models_path().and_then(|p| std::fs::read_to_string(p).ok()).and_then(|s| serde_json::from_str(&s).ok()).unwrap_or_default()
}

impl Default for Editor {
    fn default() -> Self {
        Self {
            circuit: Circuit::default(),
            topology_rev: 0,
            params_rev: 0,
            selected: None,
            sel_c: BTreeSet::new(),
            sel_w: BTreeSet::new(),
            undo: vec![],
            redo: vec![],
            tool: Tool::Select,
            ghost_rot: 0,
            anchor: None,
            pan: None,
            scale: 20.0,
            fit: false,
            drag: Drag::None,
            clip: None,
            paste_n: 0,
            held_button: None,
            status: None,
            wf: Default::default(),
            open_library: false,
            parts: vec![],
            parts_open: true,
            models: Arc::new(load_models()),
            place_part: None,
            import_report: None,
            stress: None,
        }
    }
}

pub struct CanvasView {
    /// Screen position of grid point (0, 0) and pixels per grid unit.
    pub origin: egui::Pos2,
    pub scale: f32,
    pub rect: egui::Rect,
}

impl CanvasView {
    pub fn to_screen(&self, p: circuit::Pos) -> egui::Pos2 {
        self.origin + egui::vec2(p.0 as f32, p.1 as f32) * self.scale
    }
}

impl Editor {
    /// Draws the canvas in the remaining space (the app lays out panels around it first).
    pub fn show(&mut self, ui: &mut Ui) -> CanvasView {
        let ctx = ui.ctx().clone();
        self.pump_library(&ctx);
        ctx.data_mut(|d| d.insert_temp(egui::Id::unique(chooser::MODELS_ID), self.models.clone()));
        let (n0, placing) = (self.circuit.components.len(), self.place_target());
        let view = egui::CentralPanel::default().frame(egui::Frame::NONE).show(ui, |ui| self.canvas(ui)).inner;
        self.tag_new_parts(n0, placing);
        if let Some(p) = ctx.data_mut(|d| d.remove_temp::<Option<String>>(egui::Id::unique(chooser::PICKED_ID))) {
            self.place_part = p;
        }
        if !matches!(self.tool, Tool::Place(_)) {
            self.place_part = None;
        }
        if ctx.data_mut(|d| d.remove_temp::<bool>(egui::Id::unique(chooser::IMPORT_ID))).is_some() {
            self.import_spice();
        }
        self.import_window(&ctx);
        self.selected = self.sel_c.iter().next().copied();
        view
    }

    /// Components added since index `n0` while placing a real part get its reference.
    fn tag_new_parts(&mut self, n0: usize, placing: Option<(String, Kind)>) {
        let Some((name, k)) = placing else { return };
        for c in self.circuit.components.iter_mut().skip(n0).filter(|c| c.part.is_none() && std::mem::discriminant(&c.kind) == std::mem::discriminant(&k)) {
            c.part = Some(name.clone());
            rating::adopt_part(c);
        }
    }

    fn place_target(&self) -> Option<(String, Kind)> {
        match (&self.place_part, &self.tool) {
            (Some(n), Tool::Place(k)) => Some((n.clone(), k.clone())),
            _ => None,
        }
    }

    /// Current zoom and pan (None before the canvas was first shown).
    pub fn view(&self) -> Option<View> {
        self.pan.map(|p| View { zoom: self.scale, pan: [p.x, p.y] })
    }

    /// Restore a saved zoom/pan; None = the whole drawing in view on the next frame (at most the
    /// default zoom; an empty document is centred on the origin).
    pub fn set_view(&mut self, v: Option<View>) {
        let ok = v.filter(|v| v.zoom.is_finite() && v.pan.iter().all(|x| x.is_finite()));
        self.scale = ok.map_or(20.0, |v| v.zoom.clamp(6.0, 90.0));
        self.pan = ok.map(|v| egui::vec2(v.pan[0], v.pan[1]));
        self.fit = ok.is_none();
    }

    /// Zoom (≤ the default) and pan showing every pin and wire of the drawing, with a margin for
    /// symbols and their texts, in a canvas of `size`; None for an empty drawing.
    pub fn fit_view(&self, size: egui::Vec2) -> Option<(f32, egui::Vec2)> {
        let pts = self.circuit.components.iter().flat_map(|c| c.pins()).chain(self.circuit.wires.iter().flat_map(|w| [w.a, w.b]));
        let (lo, hi) = pts.fold(None, |b: Option<(Pos, Pos)>, p| Some(b.map_or((p, p), |(l, h)| ((l.0.min(p.0), l.1.min(p.1)), (h.0.max(p.0), h.1.max(p.1))))))?;
        const MARGIN: f32 = 4.0; // grid units around the pins: symbol bodies, labels, values
        let mut r = egui::Rect::from_min_max(egui::pos2(lo.0 as f32, lo.1 as f32), egui::pos2(hi.0 as f32, hi.1 as f32)).expand(MARGIN);
        // Long references and values (a mains source's "230 V~ 50 Hz") stay in view too; text size
        // approximated (no painter here): 0.36 grid unit per character.
        let approx = |t: &str| egui::vec2(t.chars().count() as f32 * 0.36, 0.75);
        for t in texts::Placer::new(&self.circuit, &approx).1 {
            for b in t.reference.iter().chain(&t.value) {
                r = r.union(b.expand(0.5));
            }
        }
        let scale = (size.x / r.width()).min(size.y / r.height()).clamp(6.0, 20.0);
        let centre = r.center().to_vec2();
        Some((scale, size / 2.0 - centre * scale))
    }

    /// Message in the status bar (text, is_error).
    pub fn set_status(&mut self, msg: impl Into<String>, error: bool) {
        self.status = Some((msg.into(), error));
    }

    /// Edit counters: differ from a saved value once the document changed.
    pub fn revs(&self) -> (u64, u64) {
        (self.topology_rev, self.params_rev)
    }

    /// Add parts used by an opened file that are neither built in nor imported (session only).
    pub fn adopt_parts(&mut self, used: &[UsedPart]) {
        let known = |n: &str| library::parts().iter().any(|p| p.name == n) || self.models.iter().any(|m| m.name == n);
        let new: Vec<UsedPart> = used.iter().filter(|u| !known(&u.name)).cloned().collect();
        if !new.is_empty() {
            Arc::make_mut(&mut self.models).extend(new);
        }
    }

    /// "Importer des modèles SPICE…": pick a file, parse it, add the models to "Mes modèles".
    pub fn import_spice(&mut self) {
        let Some(path) = rfd::FileDialog::new().set_title("Importer des modèles SPICE").add_filter("Modèles SPICE (*.lib, *.mod, *.txt)", &["lib", "mod", "txt", "cir", "sp", "model"]).add_filter("Tous les fichiers", &["*"]).pick_file() else { return };
        match std::fs::read(&path) {
            Ok(bytes) => self.import_text(&path.file_name().map_or_else(|| path.display().to_string(), |n| n.to_string_lossy().into_owned()), &String::from_utf8_lossy(&bytes), true),
            Err(e) => self.set_status(format!("Impossible de lire {} : {e}", path.display()), true),
        }
    }

    /// Parses `text` and adds its models (same name: replaced), then saves models.json (`save`).
    pub fn import_text(&mut self, file: &str, text: &str, save: bool) {
        let results = library::parse_spice_models(text);
        self.add_models(&results);
        let save_error = match models_path().filter(|_| save) {
            None if !save => None,
            Some(p) => ui_common::files::write_file(&p, &serde_json::to_string_pretty(&*self.models).unwrap_or_default()).err().map(|e| e.to_string()),
            None => Some("dossier de données introuvable".into()),
        };
        self.import_report = Some(ImportReport { file: file.into(), results, save_error });
    }

    fn add_models(&mut self, results: &[Result<library::SpiceModel, String>]) {
        let models = Arc::make_mut(&mut self.models);
        for m in results.iter().flatten() {
            models.retain(|x| x.name != m.name);
            models.push(UsedPart { name: m.name.clone(), kind: m.kind.clone() });
        }
    }

    fn import_window(&mut self, ctx: &egui::Context) {
        let Some(rep) = &self.import_report else { return };
        let col = palette(ctx);
        let mut open = true;
        let mut close = false;
        egui::Window::new(format!("{}  Import de modèles SPICE", ph::FILE_ARROW_DOWN)).id(egui::Id::unique("import_report")).open(&mut open).collapsible(false).default_width(560.0).anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO).show(ctx, |ui| {
            let ok = rep.results.iter().filter(|r| r.is_ok()).count();
            let err = rep.results.len() - ok;
            ui.label(egui::RichText::new(&rep.file).strong());
            ui.label(match (ok, err) {
                (0, 0) => "Aucune carte .model trouvée dans ce fichier.".to_string(),
                _ => format!("{ok} modèle(s) ajouté(s) à « Mes modèles » de la bibliothèque, {err} élément(s) non importé(s)."),
            });
            if let Some(e) = &rep.save_error {
                ui.colored_label(col.error, format!("Modèles non enregistrés sur le disque (perdus à la fermeture) : {e}"));
            }
            ui.separator();
            egui::ScrollArea::vertical().max_height(320.0).show(ui, |ui| {
                egui::Grid::new("import_grid").num_columns(3).striped(true).spacing([12.0, 4.0]).show(ui, |ui| {
                    for r in &rep.results {
                        match r {
                            Ok(m) => {
                                ui.label(egui::RichText::new(ph::CHECK_CIRCLE).color(col.ok));
                                ui.label(egui::RichText::new(&m.name).strong().monospace());
                                let t = ui.label(m.kind.name());
                                if !m.ignored.is_empty() {
                                    t.on_hover_text(format!("Paramètres non simulés (ignorés) : {}", m.ignored.join(", ")));
                                }
                            }
                            Err(e) => {
                                ui.label(egui::RichText::new(ph::WARNING).color(col.warning));
                                ui.label("");
                                ui.label(egui::RichText::new(e).color(col.warning));
                            }
                        }
                        ui.end_row();
                    }
                });
            });
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button("Fermer").clicked() {
                    close = true;
                }
                ui.label(egui::RichText::new("Survolez un modèle pour voir les paramètres ignorés (capacités, temps de transit…).").small().weak());
            });
        });
        if !open || close {
            self.import_report = None;
        }
    }

    /// Ask for the library window (the canvas opens it on the "A" key, so feed it that key once no modifier is held).
    pub fn request_library(&mut self) {
        self.open_library = true;
    }

    fn pump_library(&mut self, ctx: &egui::Context) {
        if self.open_library && !ctx.input(|i| i.modifiers.any()) && !ctx.egui_wants_keyboard_input() {
            self.open_library = false;
            ctx.input_mut(|i| i.events.push(egui::Event::Key { key: egui::Key::A, physical_key: Some(egui::Key::A), pressed: true, repeat: false, modifiers: egui::Modifiers::NONE }));
        } else if self.open_library {
            ctx.request_repaint();
        }
    }

    pub fn has_selection(&self) -> bool {
        !self.sel_c.is_empty() || !self.sel_w.is_empty()
    }

    /// Selection summary and last file message (text, is_error) for the status bar.
    pub fn status_line(&self) -> (String, Option<(&str, bool)>) {
        let sel = match (self.sel_c.len(), self.sel_w.len()) {
            (0, 0) => "Aucune sélection".to_string(),
            (1, 0) => {
                let c = &self.circuit.components[*self.sel_c.iter().next().unwrap()];
                format!("{} sélectionné", if c.label.is_empty() { c.kind.name() } else { &c.label })
            }
            (c, w) => format!("{c} composant(s), {w} fil(s) sélectionné(s)"),
        };
        (sel, self.status.as_ref().map(|(m, e)| (m.as_str(), *e)))
    }

    /// Start placing `k` (as if clicked in the library).
    pub fn start_place(&mut self, k: Kind) {
        self.place_part = None;
        self.tool = Tool::Place(k);
        self.ghost_rot = 0;
        self.anchor = None;
    }

    /// Hook for the app: replace the document (undoable), e.g. to open an example.
    pub fn load(&mut self, c: Circuit) {
        self.snapshot();
        self.restore(c);
    }

    /// Hook for the app: select one component (e.g. from an ERC issue).
    pub fn select(&mut self, i: usize) {
        self.clear_sel();
        self.sel_c.insert(i);
        self.selected = Some(i);
    }

    // ---- state helpers -------------------------------------------------------------

    fn topo(&mut self) {
        self.topology_rev += 1;
    }
    fn params(&mut self) {
        self.params_rev += 1;
    }
    fn push_undo_of(&mut self, c: Circuit) {
        self.undo.push(c);
        if self.undo.len() > 200 {
            self.undo.remove(0);
        }
        self.redo.clear();
    }
    fn snapshot(&mut self) {
        self.push_undo_of(self.circuit.clone());
    }
    fn clear_sel(&mut self) {
        self.sel_c.clear();
        self.sel_w.clear();
    }
    fn restore(&mut self, c: Circuit) {
        self.circuit = c;
        self.clear_sel();
        self.anchor = None;
        self.topo();
        self.params();
    }
    fn do_undo(&mut self) {
        if let Some(c) = self.undo.pop() {
            self.redo.push(self.circuit.clone());
            self.restore(c);
        }
    }
    fn do_redo(&mut self) {
        if let Some(c) = self.redo.pop() {
            self.undo.push(self.circuit.clone());
            self.restore(c);
        }
    }

    fn next_label(&self, prefix: &str) -> String {
        if prefix == "GND" {
            return String::new();
        }
        let n = self.circuit.components.iter().filter_map(|c| c.label.strip_prefix(prefix)?.parse::<u32>().ok()).max().unwrap_or(0);
        format!("{prefix}{}", n + 1)
    }

    fn delete_sel(&mut self) {
        if self.sel_c.is_empty() && self.sel_w.is_empty() {
            return;
        }
        self.snapshot();
        for &i in self.sel_c.iter().rev() {
            self.circuit.components.remove(i);
        }
        for &i in self.sel_w.iter().rev() {
            self.circuit.wires.remove(i);
        }
        self.clear_sel();
        self.held_button = None;
        self.topo();
    }

    fn rotate_sel(&mut self) {
        if self.sel_c.is_empty() {
            return;
        }
        self.snapshot();
        for &i in &self.sel_c {
            let c = &mut self.circuit.components[i];
            c.rot = (c.rot + 1) % 4;
        }
        self.topo();
    }

    fn copy(&mut self) {
        let comps = self.sel_c.iter().map(|&i| self.circuit.components[i].clone()).collect();
        let wires = self.sel_w.iter().map(|&i| self.circuit.wires[i]).collect();
        self.clip = Some(Circuit { components: comps, wires, ..Default::default() });
        self.paste_n = 0;
    }

    fn paste(&mut self) {
        let Some(clip) = self.clip.clone() else { return };
        if clip.components.is_empty() && clip.wires.is_empty() {
            return;
        }
        self.snapshot();
        self.paste_n += 1;
        let d = 2 * self.paste_n;
        self.clear_sel();
        for mut c in clip.components {
            c.pos = (c.pos.0 + d, c.pos.1 + d);
            c.label = self.next_label(c.kind.prefix());
            self.circuit.components.push(c);
            self.sel_c.insert(self.circuit.components.len() - 1);
        }
        for mut w in clip.wires {
            w.a = (w.a.0 + d, w.a.1 + d);
            w.b = (w.b.0 + d, w.b.1 + d);
            self.circuit.wires.push(w);
            self.sel_w.insert(self.circuit.wires.len() - 1);
        }
        self.topo();
    }

    // ---- panels --------------------------------------------------------------------

    fn rotate_or_ghost(&mut self) {
        if matches!(self.tool, Tool::Place(_)) {
            self.ghost_rot = (self.ghost_rot + 1) % 4;
        } else {
            self.rotate_sel_wired();
        }
    }

    fn cut(&mut self) {
        self.copy();
        self.delete_sel();
    }

    /// Content of the "Édition" menu.
    pub fn menu_edit(&mut self, ui: &mut Ui) {
        let sel = self.has_selection();
        let item = |ui: &mut Ui, on: bool, text: &str, hint: &str| {
            let b = ui.add_enabled(on, egui::Button::new(text).shortcut_text(hint));
            if b.clicked() {
                ui.close();
            }
            b.clicked()
        };
        if item(ui, !self.undo.is_empty(), "Annuler", "Ctrl+Z") {
            self.do_undo();
        }
        if item(ui, !self.redo.is_empty(), "Rétablir", "Ctrl+Y") {
            self.do_redo();
        }
        ui.separator();
        if item(ui, sel, "Couper", "Ctrl+X") {
            self.cut();
        }
        if item(ui, sel, "Copier", "Ctrl+C") {
            self.copy();
        }
        if item(ui, self.clip.is_some(), "Coller", "Ctrl+V") {
            self.paste();
        }
        if item(ui, sel, "Dupliquer", "Ctrl+D") {
            self.copy();
            self.paste();
        }
        ui.separator();
        if item(ui, sel, "Supprimer", "Suppr") {
            self.delete_sel();
        }
        if item(ui, !self.sel_c.is_empty() || matches!(self.tool, Tool::Place(_)), "Pivoter", "R") {
            self.rotate_or_ghost();
        }
        let moved = self.sel_c.iter().any(|&i| self.circuit.components[i].ref_at.is_some() || self.circuit.components[i].value_at.is_some());
        if item(ui, moved, "Réinitialiser la position du texte", "Double-clic") {
            self.reset_texts(&self.sel_c.clone());
        }
    }

    /// Reference and value texts of `comps` back to automatic placement (one undo step).
    fn reset_texts(&mut self, comps: &BTreeSet<usize>) {
        self.snapshot();
        for &i in comps {
            let c = &mut self.circuit.components[i];
            (c.ref_at, c.value_at) = (None, None);
        }
        self.params();
    }

    /// Slim vertical rail of icon buttons (tooltips carry the shortcuts).
    pub fn tool_rail(&mut self, ui: &mut Ui) {
        ui.add_space(6.0);
        ui.vertical_centered(|ui| {
            ui.spacing_mut().item_spacing.y = 6.0;
            let tool = self.tool.clone();
            let sel = self.has_selection();
            if rail_button(ui, tool == Tool::Select, true, ph::CURSOR, "Sélection (Échap)") {
                self.tool = Tool::Select;
                self.anchor = None;
            }
            if rail_button(ui, tool == Tool::Wire, true, ph::LINE_SEGMENT, "Fil (W)") {
                self.tool = Tool::Wire;
                self.anchor = None;
            }
            // No fitting Phosphor glyph: the IEC ground symbol, drawn with the painter.
            if rail_button_painted(ui, tool == Tool::Place(Kind::Ground), "Masse (G)", |p, r, col| {
                symbols::draw(p, &Kind::Ground, r.center() - egui::vec2(0.0, 6.5), 0, 11.0, col);
            }) {
                self.start_place(Kind::Ground);
            }
            let rail5 = Kind::Rail { wave: circuit::Waveform::Dc, vpp: 0.0, offset: 5.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 };
            if rail_button_painted(ui, matches!(tool, Tool::Place(Kind::Rail { .. })), "Rail d'alimentation +5 V, source à un seul fil (autres rails : bibliothèque, section Sources & alimentations)", |p, r, col| {
                symbols::draw(p, &rail5, r.center() + egui::vec2(0.0, 9.0), 0, 10.0, col);
            }) {
                self.start_place(Kind::Rail { wave: circuit::Waveform::Dc, vpp: 0.0, offset: 5.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 });
            }
            if rail_button(ui, matches!(tool, Tool::Place(Kind::NetLabel { .. })), true, ph::TAG, "Étiquette de réseau (N ; Maj+N change sa direction : simple, entrée, sortie, bidirectionnelle)") {
                let name = self.default_net_name();
                self.start_place(Kind::NetLabel { name, dir: Default::default() });
            }
            if rail_button(ui, false, true, ph::BOOKS, "Bibliothèque de composants (A ou Ctrl+L)") {
                self.request_library();
            }
            if rail_button(ui, self.parts_open, true, ph::STACK, "Onglet Composants : pièces déjà posées (P)") {
                self.parts_open = !self.parts_open;
            }
            ui.separator();
            if rail_button(ui, false, true, ph::ARROW_CLOCKWISE, "Pivoter (R)") {
                self.rotate_or_ghost();
            }
            if rail_button(ui, false, sel, ph::TRASH, "Supprimer (Suppr)") {
                self.delete_sel();
            }
            ui.separator();
            if rail_button(ui, false, !self.undo.is_empty(), ph::ARROW_U_UP_LEFT, "Annuler (Ctrl+Z)") {
                self.do_undo();
            }
            if rail_button(ui, false, !self.redo.is_empty(), ph::ARROW_U_UP_RIGHT, "Rétablir (Ctrl+Y)") {
                self.do_redo();
            }
        });
    }

    /// Screenshots (the app's shots tests): pretend `k` was placed from the library.
    #[doc(hidden)]
    pub fn remember_part_for_shot(&mut self, k: &Kind) {
        self.remember_part(k);
    }

    /// Remember `k` (with its current value and real part) in the "Composants" tab, replacing the entry of the same kind.
    fn remember_part(&mut self, k: &Kind) {
        let key = part_key(k);
        let e = (k.clone(), self.place_part.clone());
        match self.parts.iter_mut().find(|p| part_key(&p.0) == key) {
            Some(p) => *p = e,
            None => self.parts.insert(0, e),
        }
    }

    /// Left "Composants" panel: the parts placed so far. Click = place it again with its last value
    /// (burst placement), right click = remove from the list. The library stays the place for new parts.
    pub fn parts_panel(&mut self, ui: &mut Ui) {
        let col = palette(ui.ctx());
        ui.horizontal(|ui| {
            ui.heading("Composants");
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button(ph::CARET_LEFT).on_hover_text("Replier (P)").clicked() {
                    self.parts_open = false;
                }
            });
        });
        ui.label(egui::RichText::new("Pièces déjà posées : clic = reposer avec la dernière valeur, clic droit = retirer de la liste.").small().weak());
        ui.separator();
        if self.parts.is_empty() {
            ui.label(egui::RichText::new("Aucune pièce pour l'instant. Posez un composant depuis la bibliothèque (A) : il apparaîtra ici.").weak());
            return;
        }
        let placing = if let Tool::Place(k) = &self.tool { Some(part_key(k)) } else { None };
        let (mut place, mut remove) = (None, None);
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            for (i, (k, real)) in self.parts.iter().enumerate() {
                let (r, p) = ui.allocate_painter(egui::vec2(ui.available_width(), 42.0), Sense::click());
                if placing.as_deref() == Some(part_key(k).as_str()) || r.hovered() {
                    p.rect_filled(r.rect, 4.0, col.accent.gamma_multiply(if r.hovered() { 0.2 } else { 0.35 }));
                }
                let icon = egui::Rect::from_min_size(r.rect.min, egui::vec2(48.0, r.rect.height())).shrink(4.0);
                draw_fit(&p, k, icon, col.symbol);
                let text = p.with_clip_rect(egui::Rect::from_min_max(egui::pos2(icon.right() + 6.0, r.rect.top()), r.rect.max));
                let x = icon.right() + 8.0;
                let name = real.clone().unwrap_or_else(|| part_name(k));
                text.text(egui::pos2(x, r.rect.top() + 5.0), egui::Align2::LEFT_TOP, &name, egui::FontId::proportional(13.5), col.text);
                text.text(egui::pos2(x, r.rect.top() + 23.0), egui::Align2::LEFT_TOP, if real.is_some() { part_name(k) } else { part_value(k) }, egui::FontId::proportional(12.0), col.value_text);
                r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, &name));
                let r = r.on_hover_text(format!("{} — clic : poser ; clic droit : retirer", chooser::describe(k)));
                if r.clicked() {
                    place = Some((k.clone(), real.clone()));
                }
                r.context_menu(|ui| {
                    if ui.button(format!("{}  Retirer de la liste", ph::TRASH)).clicked() {
                        remove = Some(i);
                        ui.close();
                    }
                });
            }
        });
        if let Some(i) = remove {
            self.parts.remove(i);
        }
        if let Some((k, real)) = place {
            let rot = self.ghost_rot;
            self.start_place(k);
            self.place_part = real;
            self.ghost_rot = rot;
        }
    }

    /// Right panel content: header, properties, then `live` (measures). Call only when `has_selection`.
    pub fn inspector(&mut self, ui: &mut Ui, live: &mut dyn FnMut(&mut Ui, usize, &circuit::Component)) {
        let col = palette(ui.ctx());
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| match (self.sel_c.len(), self.sel_w.len()) {
            (1, 0) => {
                let i = *self.sel_c.iter().next().unwrap();
                let c = &self.circuit.components[i];
                ui.horizontal(|ui| {
                    let (r, p) = ui.allocate_painter(egui::vec2(48.0, 40.0), Sense::hover());
                    p.rect_filled(r.rect, 6.0, col.canvas_bg);
                    draw_fit(&p, &c.kind, r.rect.shrink(5.0), col.symbol);
                    ui.vertical(|ui| {
                        ui.label(egui::RichText::new(if c.label.is_empty() { "—" } else { &c.label }).heading());
                        let kind = match &c.part {
                            Some(p) => format!("{p}  ·  {}", c.kind.name()),
                            None => c.kind.name().to_string(),
                        };
                        ui.label(egui::RichText::new(kind).color(col.value_text));
                    });
                });
                ui.add_space(8.0);
                let before = self.circuit.clone();
                let o = props::show(ui, &mut self.circuit.components[i], &self.models);
                let c = &mut self.circuit.components[i];
                if c.part.is_some() && c.part != before.components[i].part {
                    rating::adopt_part(c);
                }
                let (begin, changed) = rating::show(ui, c, i, self.stress.as_ref());
                if o.begin || begin {
                    self.push_undo_of(before);
                }
                if o.params || changed {
                    self.params();
                }
                if o.topology {
                    self.topo();
                }
                ui.add_space(8.0);
                live(ui, i, &self.circuit.components[i]);
            }
            (c, w) => {
                ui.heading("Sélection");
                ui.label(format!("{c} composant(s), {w} fil(s)"));
            }
        });
    }
}

/// Draws `k` centered and scaled to fit `area`; returns the scale used.
fn draw_fit(p: &egui::Painter, k: &Kind, area: egui::Rect, col: Color32) -> f32 {
    let (lo, hi) = symbols::bbox(k, 0);
    let size = hi - lo;
    let s = (area.width() / size.x.max(0.1)).min(area.height() / size.y.max(0.1)).min(14.0);
    symbols::draw(p, k, area.center() - (lo + hi) * 0.5 * s, 0, s, col);
    s
}

/// One entry per kind: same name, waveform (generators, rails) and label direction.
fn part_key(k: &Kind) -> String {
    match k {
        Kind::NetLabel { dir, .. } => format!("{}/{dir:?}", chooser::label(k)),
        Kind::Rail { wave, .. } => format!("{}/{wave:?}", k.name()),
        _ => chooser::label(k),
    }
}

/// English name in the parts list (rails: the value has its own line).
fn part_name(k: &Kind) -> String {
    match k {
        Kind::Rail { .. } => k.name().to_string(),
        Kind::NetLabel { dir, .. } => format!("{} ({})", k.name(), match dir {
            circuit::LabelDir::Plain => "plain",
            circuit::LabelDir::Input => "input",
            circuit::LabelDir::Output => "output",
            circuit::LabelDir::Bidir => "bidirectional",
        }),
        _ => chooser::label(k),
    }
}

/// Last-used value shown under the part's name.
fn part_value(k: &Kind) -> String {
    match k {
        Kind::NetLabel { name, .. } => name.clone(),
        Kind::Rail { .. } => symbols::rail_text(k),
        _ => symbols::value_text(k),
    }
}

/// Rail button whose glyph is drawn with the painter (`paint(painter, button rect, colour)`).
fn rail_button_painted(ui: &mut Ui, selected: bool, tip: &str, paint: impl FnOnce(&egui::Painter, egui::Rect, Color32)) -> bool {
    let r = ui.add(egui::Button::new("").selected(selected).min_size(egui::vec2(34.0, 34.0))).on_hover_text(tip);
    r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, tip));
    paint(&ui.painter().with_clip_rect(r.rect), r.rect, ui.style().interact(&r).fg_stroke.color);
    r.clicked()
}

fn rail_button(ui: &mut Ui, selected: bool, enabled: bool, icon: &str, tip: &str) -> bool {
    let b = egui::Button::new(egui::RichText::new(icon).size(19.0)).selected(selected).min_size(egui::vec2(34.0, 34.0));
    ui.add_enabled(enabled, b).on_hover_text(tip).clicked()
}

#[cfg(test)]
mod tests {
    use super::*;
    use circuit::{LabelDir, Waveform};

    #[test]
    fn parts_list_keeps_one_entry_per_kind_with_last_value() {
        let mut e = Editor::default();
        e.remember_part(&Kind::Resistor { ohms: 1000.0 });
        e.remember_part(&Kind::Capacitor { farads: 1e-6 });
        e.remember_part(&Kind::Resistor { ohms: 4700.0 });
        assert_eq!(e.parts, vec![(Kind::Capacitor { farads: 1e-6 }, None), (Kind::Resistor { ohms: 4700.0 }, None)]);
        // Labels of different direction, rails of different waveform are different parts; two DC rails share one.
        let rail = |wave, offset| Kind::Rail { wave, vpp: 0.0, offset, freq: 0.0, duty: 0.5, phase_deg: 0.0 };
        for k in [rail(Waveform::Dc, 5.0), rail(Waveform::Dc, -12.0), rail(Waveform::Sine, 0.0)] {
            e.remember_part(&k);
        }
        for dir in [LabelDir::Plain, LabelDir::Input, LabelDir::Input] {
            e.remember_part(&Kind::NetLabel { name: "A".into(), dir });
        }
        assert_eq!(e.parts.len(), 2 + 2 + 2);
        assert_eq!(e.parts.iter().filter(|(k, _)| matches!(k, Kind::Rail { wave: Waveform::Dc, offset, .. } if *offset == -12.0)).count(), 1);
    }

    #[test]
    fn real_parts_are_tagged_when_placed_and_models_imported() {
        let mut e = Editor::default();
        let k = library::parts().iter().find(|p| p.name == "1N4007").unwrap().kind.clone();
        e.start_place(k.clone());
        e.place_part = Some("1N4007".into());
        let placing = e.place_target();
        e.circuit.components.push(circuit::Component { kind: k, pos: (0, 0), rot: 0, label: "D1".into(), part: None, rating: Default::default(), ref_at: None, value_at: None });
        e.tag_new_parts(0, placing);
        assert_eq!(e.circuit.components[0].part.as_deref(), Some("1N4007"));
        // Choosing another tool forgets the part.
        e.start_place(Kind::Resistor { ohms: 1.0 });
        assert!(e.place_target().is_none());
        // Import: models added, same name replaced, errors kept for the report only.
        e.models = Arc::new(vec![]);
        e.add_models(&library::parse_spice_models(".model DX D(IS=1n)
.model DX D(IS=2n N=2)
.model Q1 NPN(BF=50)
.model S SW(Ron=1)
"));
        assert_eq!(e.models.len(), 2);
        assert!(matches!(e.models[0].kind, Kind::Diode { n, .. } if n == 2.0));
        assert_eq!(props::same_kind_parts(&Kind::Npn { beta: 1.0, is: 1.0, br: 1.0, vaf: 0.0 }, &e.models).last().unwrap().0, "Q1");
    }

    #[test]
    fn shift_n_cycles_label_direction() {
        let mut e = Editor::default();
        e.circuit.components.push(circuit::Component { kind: Kind::NetLabel { name: "A".into(), dir: LabelDir::Plain }, pos: (0, 0), rot: 0, label: String::new(), part: None, rating: Default::default(), ref_at: None, value_at: None });
        e.select(0);
        for want in [LabelDir::Input, LabelDir::Output, LabelDir::Bidir, LabelDir::Plain] {
            e.cycle_label_dir();
            assert!(matches!(&e.circuit.components[0].kind, Kind::NetLabel { dir, .. } if *dir == want));
        }
        e.start_place(Kind::NetLabel { name: "B".into(), dir: LabelDir::Plain });
        e.cycle_label_dir();
        assert!(e.tool == Tool::Place(Kind::NetLabel { name: "B".into(), dir: LabelDir::Input }));
    }

    #[test]
    fn documents_without_a_view_fit_in_the_canvas() {
        let mut e = Editor::default();
        assert_eq!(e.fit_view(egui::vec2(800.0, 600.0)), None, "empty drawing: centred, default zoom");
        for (name, json) in crate::examples::EXAMPLES {
            e.load(serde_json::from_str(json).unwrap());
            e.set_view(None);
            assert!(e.fit);
            let size = egui::vec2(900.0, 780.0); // canvas of a 1600 × 900 window with both side panels
            let (scale, pan) = e.fit_view(size).unwrap();
            assert!((6.0..=20.0).contains(&scale), "{name}: {scale}");
            for p in e.circuit.components.iter().flat_map(|c| c.pins()) {
                let s = pan + egui::vec2(p.0 as f32, p.1 as f32) * scale;
                assert!(s.x > 0.0 && s.y > 0.0 && s.x < size.x && s.y < size.y, "{name}: pin {p:?} at {s:?}");
            }
        }
        // A small drawing keeps the default zoom.
        e.load(Circuit { components: vec![circuit::Component { kind: Kind::Resistor { ohms: 1.0 }, pos: (30, 0), rot: 0, label: String::new(), part: None, rating: Default::default(), ref_at: None, value_at: None }], ..Default::default() });
        assert_eq!(e.fit_view(egui::vec2(800.0, 600.0)), Some((20.0, egui::vec2(400.0 - 600.0, 300.0))));
        e.set_view(Some(View { zoom: 30.0, pan: [1.0, 2.0] }));
        assert!(!e.fit, "a saved view is kept");
    }
}
