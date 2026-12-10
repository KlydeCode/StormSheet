//! Top-level layout: menu bar, tool rail, parts tab, canvas with floating sim bar, right dock
//! (scopes on top, inspector below), ERC bottom panel, status bar. Also the document (.storm file,
//! autosave, recent files), the preferences and the live simulation loop.
use crate::editor::{Editor, pin_names};
use crate::erc::{self, ErcIssue, Severity};
use crate::file::{ScopeSettings, StormFile};
use crate::icons::ph;
use crate::overlay::{Overlay, amps_in, state_text};
use crate::prefs::{Precision, Prefs};
use scope::{ScopeView, Trace, fmt_si};
use crate::theme::{self, palette};
use circuit::{Circuit, Kind, Start, Waveform};
use egui::{Align2, Key, Modifiers, PointerButton, RichText, vec2};
use sim::stress::Stress;
use sim::{SimError, Simulator};
use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

mod dock;
mod examples;
mod menus;
mod sim_loop;
#[cfg(test)]
mod app_tests;
#[cfg(test)]
mod ui_flow;

pub use examples::EXAMPLES;


/// `scope_sel` value that selects the probe traces in the dock.
const PROBES: &str = "sondes";

/// Wall-clock budget for simulation per frame, so the UI stays fluid.
const CPU_BUDGET: Duration = Duration::from_millis(8);

/// Keyboard shortcuts (Aide > Raccourcis, Préférences > Raccourcis).
const SHORTCUTS: [(&str, &str); 22] = [
    ("Ctrl+N", "Nouveau schéma"),
    ("Ctrl+O", "Ouvrir un schéma"),
    ("Ctrl+S / Ctrl+Maj+S", "Enregistrer / enregistrer sous"),
    ("Ctrl+,", "Préférences"),
    ("Ctrl+Q", "Quitter"),
    ("Espace", "Lancer / mettre en pause la simulation"),
    ("Échap", "Outil de sélection / annuler l'action en cours"),
    ("W", "Outil fil"),
    ("G", "Placer une masse"),
    ("N / Maj+N", "Placer une étiquette de réseau / changer sa direction"),
    ("R, C, L, D, V", "Placer résistance, condensateur, bobine, diode, source"),
    ("P", "Afficher ou replier l'onglet Composants"),
    ("Ctrl+J", "Afficher ou replier le panneau de droite (oscilloscopes + propriétés)"),
    ("R (sélection)", "Pivoter"),
    ("Suppr", "Supprimer la sélection"),
    ("Ctrl+Z / Ctrl+Y", "Annuler / rétablir"),
    ("Ctrl+C / Ctrl+V / Ctrl+D", "Copier / coller / dupliquer"),
    ("A ou Ctrl+L (Ctrl+F)", "Bibliothèque de composants"),
    ("Ctrl+= / Ctrl+- / Ctrl+0", "Taille de l'interface"),
    ("Molette", "Zoom du schéma"),
    ("Clic milieu ou Espace + glisser", "Déplacer la vue"),
    ("Double-clic sur un oscilloscope", "Afficher son onglet dans le panneau de droite"),
];

/// One probed signal of a component, found again by its reference label.
#[derive(Clone, PartialEq)]
struct Probe {
    label: String,
    current: bool,
}

impl Probe {
    fn name(&self) -> String {
        format!("{}({})", if self.current { "I" } else { "V" }, self.label)
    }
}

/// Seconds of simulated time kept for the live statistics of the selected component.
const HIST_SPAN: f64 = 1.0;

/// Speed presets (simulated seconds per real second).
const SPEEDS: [f64; 7] = [1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 1e-1, 1.0];

/// Max simulation chunk presets (0 = automatic).
const MAX_STEPS: [f64; 5] = [0.0, 1e-4, 1e-5, 1e-6, 1e-7];

struct ScopeSlot {
    view: ScopeView,
    /// Shown as a tab of the right dock (otherwise as a floating window when `open`).
    docked: bool,
    open: bool,
}

/// What to do once unsaved changes are dealt with.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Pending {
    New,
    Open(Option<PathBuf>),
    Example(usize),
    Quit,
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum PrefTab {
    General,
    Look,
    Sim,
    Keys,
}

pub struct App {
    /// ERC bottom panel toggle; also hidden while there is no issue.
    bottom_on: bool,
    probes: Vec<Probe>,
    probe_view: ScopeView,
    help_open: bool,
    pub(crate) about_open: bool,
    pub(crate) prefs_open: Option<PrefTab>,
    prefs: Prefs,
    /// Preferences changed, written to disk once no button is held.
    prefs_dirty: bool,
    themed: bool,
    scope_sel: String,
    cursor: Option<(i32, i32)>,
    /// (t, V across pins 0-1, I of pin 0) of the selected component, last `HIST_SPAN` seconds.
    hist: VecDeque<(f64, f64, f64)>,
    hist_sel: Option<usize>,
    pub editor: Editor,
    sim: Option<Simulator>,
    running: bool,
    /// Simulated seconds per real second.
    speed: f64,
    /// Error shown in the simulation bar (French).
    error: Option<String>,
    seen: Option<(u64, u64)>,
    erc: Vec<ErcIssue>,
    /// Live overstress of the running simulation, as issues of the bottom list (refreshed each frame).
    stress_issues: Vec<ErcIssue>,
    /// One scope per Oscilloscope label.
    scopes: HashMap<String, ScopeSlot>,
    pub(crate) overlay: Overlay,
    // ---- document ----
    path: Option<PathBuf>,
    /// `editor.revs()` when the document was last saved or opened.
    saved: (u64, u64),
    autosaved: (u64, u64),
    last_autosave: Instant,
    pub(crate) pending: Option<Pending>,
    /// Close confirmed (or nothing to save): let the window go.
    quitting: bool,
    pub(crate) recovery: Option<StormFile>,
    pub(crate) file_error: Option<String>,
    title: String,
    /// Real app (`App::new`): preferences and autosave go to disk. Off in tests and screenshots.
    persist: bool,
    /// Canvas origin and pixels per grid unit of the last frame, for the UI tests' mouse.
    #[cfg(test)]
    canvas: (egui::Pos2, f32),
}

impl Default for App {
    fn default() -> Self {
        Self::with_prefs(Prefs::default())
    }
}

fn sim_msg(e: SimError) -> String {
    match e {
        SimError::Invalid(s) | SimError::Diverged(s) => format!("Erreur de simulation : {s}"),
    }
}

fn scope_title(label: &str) -> &str {
    if label.is_empty() { "Oscilloscope" } else { label }
}

fn autosave_path() -> Option<PathBuf> {
    crate::prefs::data_dir().map(|d| d.join("autosave.storm"))
}

fn file_name(p: &Path) -> String {
    p.file_name().map_or_else(|| p.display().to_string(), |n| n.to_string_lossy().into_owned())
}

impl App {
    fn with_prefs(prefs: Prefs) -> Self {
        let mut app = Self {
            bottom_on: true,
            probes: vec![],
            probe_view: ScopeView::default(),
            help_open: false,
            about_open: false,
            prefs_open: None,
            prefs_dirty: false,
            themed: false,
            scope_sel: String::new(),
            cursor: None,
            hist: VecDeque::new(),
            hist_sel: None,
            editor: Editor::default(),
            sim: None,
            running: false,
            speed: prefs.speed,
            error: None,
            seen: None,
            erc: vec![],
            stress_issues: vec![],
            scopes: HashMap::new(),
            overlay: Overlay::default(),
            path: None,
            saved: (0, 0),
            autosaved: (0, 0),
            last_autosave: Instant::now(),
            pending: None,
            quitting: false,
            recovery: None,
            file_error: None,
            title: String::new(),
            persist: false,
            #[cfg(test)]
            canvas: (egui::Pos2::ZERO, 1.0),
            prefs,
        };
        app.overlay.opts.dots = app.prefs.current_view;
        app.overlay.opts.colors = app.prefs.current_view;
        app
    }

    /// The real app: saved preferences, recovery prompt when an autosave was left behind.
    pub fn new() -> Self {
        let mut app = Self::with_prefs(Prefs::load());
        app.persist = true;
        app.recovery = autosave_path().and_then(|p| std::fs::read_to_string(p).ok()).and_then(|s| StormFile::parse(&s).ok());
        app
    }

    fn erc_errors(&self) -> usize {
        self.erc.iter().filter(|i| i.severity == Severity::Error).count()
    }

    fn dirty(&self) -> bool {
        self.editor.revs() != self.saved
    }

    fn set_theme(&mut self, ctx: &egui::Context, dark: bool) {
        self.prefs.dark = dark;
        theme::apply(ctx, dark);
        self.prefs_dirty = true;
    }

    // ---- document ------------------------------------------------------------------

    /// The open document as a `.storm` file.
    fn doc(&self) -> StormFile {
        let mut f = StormFile::new(self.editor.circuit.clone());
        let mut names: Vec<&String> = self.scopes.keys().collect();
        names.sort();
        f.scopes = names.into_iter().map(|n| ScopeSettings { label: n.clone(), detached: !self.scopes[n].docked }).collect();
        for p in &self.probes {
            if !f.probes.contains(&p.label) {
                f.probes.push(p.label.clone());
            }
        }
        f.view = self.editor.view();
        f
    }

    /// Replace the document by `f` (simulation stopped, scopes and probes from the file).
    fn apply_doc(&mut self, f: StormFile) {
        self.running = false;
        self.sim = None;
        self.editor.stress = None;
        self.error = None;
        self.editor.load(f.circuit);
        self.editor.set_view(f.view);
        self.editor.adopt_parts(&f.parts);
        self.scopes = f.scopes.into_iter().map(|s| (s.label, ScopeSlot { view: ScopeView::default(), docked: !s.detached, open: s.detached })).collect();
        self.probes = f.probes.iter().flat_map(|l| [false, true].map(|current| Probe { label: l.clone(), current })).collect();
        self.sync_probe_traces();
        self.scope_sel.clear();
        self.saved = self.editor.revs();
        self.autosaved = self.saved;
        self.last_autosave = Instant::now();
    }

    /// Run `p` now, or ask first when the document has unsaved changes.
    fn request(&mut self, p: Pending) {
        if self.dirty() {
            self.pending = Some(p);
        } else {
            self.perform(p);
        }
    }

    fn perform(&mut self, p: Pending) {
        self.pending = None;
        match p {
            Pending::New => {
                self.apply_doc(StormFile::new(Circuit::default()));
                self.path = None;
                self.speed = self.prefs.speed;
                self.editor.set_status("Nouveau schéma", false);
            }
            Pending::Open(None) => {
                if let Some(path) = rfd::FileDialog::new().set_title("Ouvrir un schéma").add_filter("Schémas StormSheet (*.storm, *.json)", &["storm", "json"]).add_filter("Tous les fichiers", &["*"]).pick_file() {
                    self.open_path(&path);
                }
            }
            Pending::Open(Some(path)) => self.open_path(&path),
            Pending::Example(i) => match StormFile::parse(EXAMPLES[i].1) {
                Ok(f) => {
                    self.apply_doc(f);
                    self.path = None;
                    self.editor.set_status(format!("Exemple : {}", EXAMPLES[i].0), false);
                }
                Err(e) => self.file_error = Some(format!("Exemple invalide : {e}")),
            },
            Pending::Quit => {
                self.remove_autosave();
                self.save_prefs_now();
                self.quitting = true;
            }
        }
    }

    pub(crate) fn open_path(&mut self, path: &Path) {
        let res = std::fs::read(path).map_err(|e| format!("lecture impossible ({e})")).and_then(|b| StormFile::parse(&String::from_utf8_lossy(&b)));
        match res {
            Ok(f) => {
                self.apply_doc(f);
                self.path = Some(path.to_path_buf());
                self.prefs.push_recent(path);
                self.prefs_dirty = true;
                self.editor.set_status(format!("Ouvert : {}", path.display()), false);
            }
            Err(e) => {
                self.file_error = Some(format!("Impossible d'ouvrir « {} » : {e}.", file_name(path)));
                self.editor.set_status(format!("Échec de l'ouverture de {}", path.display()), true);
            }
        }
    }

    /// Save to the current `.storm` file, or ask for one (`ask`, no file yet, or an old `.json`).
    /// Returns whether the document was written.
    fn save(&mut self, ask: bool) -> bool {
        let current = self.path.clone().filter(|p| !ask && p.extension().is_some_and(|e| e == "storm"));
        let path = match current {
            Some(p) => p,
            None => {
                let stem = self.path.as_ref().and_then(|p| p.file_stem()).map_or("schema".to_string(), |s| s.to_string_lossy().trim_end_matches(".stormsheet").to_string());
                let Some(mut p) = rfd::FileDialog::new().set_title("Enregistrer le schéma").add_filter("Schéma StormSheet (*.storm)", &["storm"]).set_file_name(format!("{stem}.storm")).save_file() else { return false };
                if p.extension().is_none_or(|e| e != "storm") {
                    p.set_extension("storm");
                }
                p
            }
        };
        self.save_to(&path)
    }

    pub(crate) fn save_to(&mut self, path: &Path) -> bool {
        match crate::prefs::write_file(path, &self.doc().to_json()) {
            Ok(()) => {
                self.path = Some(path.to_path_buf());
                self.saved = self.editor.revs();
                self.prefs.push_recent(path);
                self.prefs_dirty = true;
                self.remove_autosave();
                self.editor.set_status(format!("Enregistré : {}", path.display()), false);
                true
            }
            Err(e) => {
                self.file_error = Some(format!("Impossible d'enregistrer « {} » : {e}.", file_name(path)));
                false
            }
        }
    }

    fn remove_autosave(&mut self) {
        if let Some(p) = autosave_path().filter(|_| self.persist) {
            let _ = std::fs::remove_file(p); // absent is fine
        }
        self.autosaved = self.editor.revs();
    }

    /// Writes autosave.storm at most every `autosave_secs` while there are unsaved changes; wakes
    /// the UI once when the next one is due (no repaint loop when idle).
    fn autosave_tick(&mut self, ctx: &egui::Context) {
        let due = Duration::from_secs(self.prefs.autosave_secs as u64);
        if due.is_zero() || !self.dirty() || self.editor.revs() == self.autosaved || self.recovery.is_some() {
            return;
        }
        let el = self.last_autosave.elapsed();
        if el < due {
            ctx.request_repaint_after(due - el);
            return;
        }
        self.last_autosave = Instant::now();
        let Some(p) = autosave_path().filter(|_| self.persist) else { return };
        match crate::prefs::write_file(&p, &self.doc().to_json()) {
            Ok(()) => self.autosaved = self.editor.revs(),
            Err(e) => self.editor.set_status(format!("Sauvegarde automatique impossible : {e}"), true),
        }
    }

    fn save_prefs_now(&mut self) {
        self.prefs_dirty = false;
        if !self.persist {
            return;
        }
        if let Err(e) = self.prefs.save() {
            self.editor.set_status(e, true);
        }
    }

    fn window_title(&self) -> String {
        let name = self.path.as_deref().map_or("Sans titre".to_string(), file_name);
        format!("{}{name} — StormSheet", if self.dirty() { "• " } else { "" })
    }


}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        if !self.themed {
            self.themed = true;
            theme::apply(&ctx, self.prefs.dark);
            ctx.set_zoom_factor(self.prefs.ui_scale);
        }
        // egui's own Ctrl+=/- also changes the zoom: keep the preference in step.
        if (ctx.zoom_factor() - self.prefs.ui_scale).abs() > 1e-3 {
            self.prefs.ui_scale = ctx.zoom_factor();
            self.prefs_dirty = true;
        }
        theme::set_canvas_style(&ctx, self.prefs.grid, self.prefs.wire_width);
        // Window close: ask first when there are unsaved changes.
        if ctx.input(|i| i.viewport().close_requested()) && !self.quitting {
            if self.dirty() {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.pending = Some(Pending::Quit);
            } else {
                self.perform(Pending::Quit);
            }
        }
        self.sync();
        let dt = ui.input(|i| i.stable_dt).min(0.05) as f64;
        self.advance(dt);

        self.shortcuts(&ctx);
        if !ctx.egui_wants_keyboard_input() && ui.input(|i| i.key_pressed(Key::Space) && !i.modifiers.any()) {
            self.toggle_run();
        }
        if ui.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::F) | i.consume_key(Modifiers::COMMAND, Key::L)) {
            self.editor.request_library();
        }

        egui::Panel::top("menu").show(ui, |ui| self.menu_bar(ui));
        egui::Panel::bottom("status").show(ui, |ui| self.status_bar(ui));
        self.refresh_stress();
        if self.bottom_on && !(self.erc.is_empty() && self.stress_issues.is_empty()) {
            egui::Panel::bottom("bottom_erc").resizable(true).default_size(110.0).size_range(70.0..=420.0).show(ui, |ui| self.erc_panel(ui));
        }
        egui::Panel::left("tools").resizable(false).exact_size(46.0).show(ui, |ui| self.editor.tool_rail(ui));
        if self.editor.parts_open {
            egui::Panel::left("parts").resizable(true).default_size(210.0).size_range(160.0..=340.0).show(ui, |ui| self.editor.parts_panel(ui));
        }
        if self.prefs.dock_open {
            egui::Panel::right("dock").resizable(true).default_size(400.0).size_range(280.0..=760.0).show(ui, |ui| self.dock(ui));
        } else {
            egui::Panel::right("dock_closed").resizable(false).exact_size(34.0).show(ui, |ui| {
                ui.add_space(6.0);
                ui.vertical_centered(|ui| {
                    if ui.add(egui::Button::new(RichText::new(ph::CARET_DOUBLE_LEFT).size(16.0)).min_size(vec2(26.0, 26.0))).on_hover_text("Afficher le panneau de droite : oscilloscopes et propriétés (Ctrl+J)").clicked() {
                        self.prefs.dock_open = true;
                    }
                    ui.label(RichText::new(ph::PULSE).size(16.0).weak());
                });
            });
        }
        let view = self.editor.show(ui);
        #[cfg(test)]
        {
            self.canvas = (view.origin, view.scale);
        }
        self.cursor = ui.input(|i| i.pointer.hover_pos()).filter(|m| view.rect.contains(*m)).map(|m| {
            let g = (m - view.origin) / view.scale;
            (g.x.round() as i32, g.y.round() as i32)
        });
        if let Some(sim) = &self.sim {
            self.overlay.paint(ui, &view, &self.editor.circuit, self.editor.topology_rev, sim, self.running, self.editor.selected);
        }
        self.sim_bar(&ctx, &view);

        // Double-click on a scope symbol focuses its tab in the dock (or its window when detached).
        if let Some(m) = ui.input(|i| i.pointer.button_double_clicked(PointerButton::Primary).then(|| i.pointer.hover_pos())).flatten().filter(|m| view.rect.contains(*m)) {
            let g = (m - view.origin) / view.scale;
            for c in self.editor.circuit.components.iter().filter(|c| c.kind == Kind::Oscilloscope) {
                let (lo, hi) = crate::editor::bbox(&c.kind, c.rot);
                let (x, y) = (g.x - c.pos.0 as f32, g.y - c.pos.1 as f32);
                if x >= lo.x && x <= hi.x && y >= lo.y && y <= hi.y {
                    if let Some(s) = self.scopes.get_mut(&c.label) {
                        self.scope_sel = c.label.clone();
                        if s.docked {
                            self.prefs.dock_open = true;
                        } else {
                            s.open = true;
                        }
                    }
                }
            }
        }
        for (title, slot) in self.scopes.iter_mut().filter(|(_, s)| !s.docked) {
            let (view, open, docked) = (&mut slot.view, &mut slot.open, &mut slot.docked);
            egui::Window::new(scope_title(title)).id(egui::Id::unique(("scope_win", title.as_str()))).open(open).default_size([640.0, 420.0]).show(&ctx, |ui| {
                if ui.button(format!("{}  Ancrer à droite", ph::ARROW_LINE_RIGHT)).clicked() {
                    *docked = true;
                }
                view.ui(ui);
            });
        }
        self.help_window(&ctx);
        self.about_window(&ctx);
        self.prefs_window(&ctx);
        self.dialogs(&ctx);
        if self.quitting {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        self.autosave_tick(&ctx);
        if self.prefs_dirty && !ctx.input(|i| i.pointer.any_down()) {
            self.save_prefs_now();
        }
        let t = self.window_title();
        if t != self.title {
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(t.clone()));
            self.title = t;
        }
        // Only a running simulation animates; otherwise egui repaints on input alone.
        if self.running {
            ctx.request_repaint();
        }
    }
}
