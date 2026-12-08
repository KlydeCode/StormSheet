//! Top-level layout: menu bar, tool rail, parts tab, canvas with floating sim bar, right dock
//! (scopes on top, inspector below), ERC bottom panel, status bar. Also the document (.storm file,
//! autosave, recent files), the preferences and the live simulation loop.
use crate::editor::{Editor, pin_names};
use crate::erc::{self, ErcIssue, Severity};
use crate::file::{ScopeSettings, StormFile};
use crate::icons::ph;
use crate::overlay::{Overlay, amps_in, state_text};
use crate::prefs::{Precision, Prefs};
use crate::scope::{ScopeView, Trace, fmt_si};
use crate::theme::{self, palette};
use circuit::{Circuit, Kind, Waveform};
use egui::{Align2, Key, Modifiers, PointerButton, RichText, vec2};
use sim::stress::{Stress, StressKind};
use sim::{SimError, Simulator};
use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

pub const EXAMPLES: [(&str, &str); 25] = [
    ("Diviseur de tension", include_str!("../../../examples/diviseur_tension.json")),
    ("Charge RC avec oscilloscope", include_str!("../../../examples/charge_rc.json")),
    ("Filtre RC passe-bas (FFT)", include_str!("../../../examples/filtre_rc_fft.json")),
    ("Ampli non-inverseur (AOP)", include_str!("../../../examples/ampli_non_inverseur.json")),
    ("LED + transistor (signal carré)", include_str!("../../../examples/led_transistor.json")),
    ("Bascule D diviseur par 2", include_str!("../../../examples/bascule_d.json")),
    ("Circuit LC résonant", include_str!("../../../examples/lc_resonant.json")),
    ("Astable NE555 + LED", include_str!("../../../examples/astable_555.json")),
    ("Redresseur double alternance (pont + condensateur)", include_str!("../../../examples/redresseur_pont.json")),
    ("Alimentation régulée 5 V (transfo, pont, 7805)", include_str!("../../../examples/alim_regulee_7805.json")),
    ("AOP alimenté ±15 V (alim symétrique, inverseur)", include_str!("../../../examples/aop_alim_symetrique.json")),
    ("Relais commandé par transistor + diode de roue libre + lampe", include_str!("../../../examples/relais_lampe.json")),
    ("Moteur CC piloté en PWM par MOSFET", include_str!("../../../examples/moteur_pwm.json")),
    ("Thyristor commandé par bouton", include_str!("../../../examples/thyristor_bouton.json")),
    ("Comparateur + LDR (détecteur de lumière)", include_str!("../../../examples/comparateur_ldr.json")),
    ("Moteur avec charge (couple résistant + ampèremètre)", include_str!("../../../examples/moteur_charge.json")),
    ("Relais inverseur (SPDT)", include_str!("../../../examples/relais_spdt.json")),
    ("Optocoupleur", include_str!("../../../examples/optocoupleur.json")),
    ("Compteur avec horloge + sondes logiques", include_str!("../../../examples/compteur_horloge.json")),
    ("Bruit + filtre RC", include_str!("../../../examples/bruit_rc.json")),
    ("Alimentation par rails et étiquettes", include_str!("../../../examples/rails_etiquettes.json")),
    ("Redressement double alternance (transformateur à point milieu)", include_str!("../../../examples/redresseur_point_milieu.json")),
    ("Inverseur de sens d'un moteur (relais 2RT)", include_str!("../../../examples/inverseur_moteur_dpdt.json")),
    ("Gradateur TRIAC + DIAC sur lampe 230 V~", include_str!("../../../examples/gradateur_triac.json")),
    ("Alimentation 5 V LM7805 (vraies références)", include_str!("../../../examples/alim_5v_lm7805.json")),
];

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

    /// Fresh simulator at t = 0 (scopes cleared). Stops the run on failure.
    fn rebuild(&mut self) {
        self.scopes.values_mut().for_each(|s| s.view.clear());
        self.probe_view.clear();
        self.hist.clear();
        self.sim = None;
        self.editor.stress = None;
        if self.erc_errors() > 0 {
            let first = self.erc.iter().find(|i| i.severity == Severity::Error).map(|i| i.message_fr.clone()).unwrap_or_default();
            self.error = Some(format!("Simulation bloquée : {} erreur(s) électrique(s) — {first}", self.erc_errors()));
            self.running = false;
            return;
        }
        match Simulator::new(&self.editor.circuit) {
            Ok(mut s) => {
                s.set_reltol(self.prefs.precision.reltol());
                let mut st = Stress::new(&self.editor.circuit);
                st.set_ambient(self.prefs.ambient);
                self.editor.stress = Some(st);
                self.sim = Some(s);
                self.error = None;
            }
            Err(e) => {
                self.error = Some(sim_msg(e));
                self.running = false;
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn add_probe_for_shot(&mut self, label: &str) {
        self.add_probe(label);
    }

    /// Screenshots: run the started simulation for `sim_secs`, then let the junctions settle for
    /// `thermal_secs` on the last electrical state (a few frames would only heat them by a fraction of a degree).
    #[cfg(test)]
    pub(crate) fn heat_for_shot(&mut self, sim_secs: f64, thermal_secs: usize) {
        let (Some(sim), Some(st)) = (self.sim.as_mut(), self.editor.stress.as_mut()) else { panic!("simulation not started") };
        let h = 1e-4;
        for _ in 0..(sim_secs / h) as usize {
            sim.step(h).unwrap();
            st.update(sim, &self.editor.circuit, h);
        }
        for _ in 0..thermal_secs {
            st.update(sim, &self.editor.circuit, 1.0);
        }
    }

    #[cfg(test)]
    pub(crate) fn with_dark(mut self, dark: bool) -> Self {
        self.prefs.dark = dark;
        self
    }

    #[cfg(test)]
    pub(crate) fn without_bottom_panel(mut self) -> Self {
        self.bottom_on = false;
        self
    }

    #[cfg(test)]
    pub(crate) fn mark_dirty_for_shot(&mut self, pending: bool) {
        self.saved = (u64::MAX, u64::MAX);
        if pending {
            self.pending = Some(Pending::New);
        }
    }

    pub(crate) fn start(&mut self) {
        if self.sim.is_none() {
            self.rebuild();
        }
        self.running = self.sim.is_some();
    }

    fn toggle_run(&mut self) {
        if self.running {
            self.running = false;
        } else {
            self.start();
        }
    }

    /// React to editor changes: topology -> new simulator, parameters -> `update_params`.
    fn sync(&mut self) {
        let now = (self.editor.topology_rev, self.editor.params_rev);
        if self.seen == Some(now) {
            return;
        }
        let topo = self.seen.is_none_or(|s| s.0 != now.0);
        self.seen = Some(now);
        self.erc = erc::check(&self.editor.circuit);
        if topo {
            if self.running {
                self.rebuild();
            } else {
                self.sim = None;
                self.editor.stress = None;
            }
        } else if let Some(s) = &mut self.sim {
            s.update_params(&self.editor.circuit);
        }
        // One scope per oscilloscope label; keep the state of those that remain.
        let labels: Vec<&str> = self.editor.circuit.components.iter().filter(|c| c.kind == Kind::Oscilloscope).map(|c| c.label.as_str()).collect();
        self.scopes.retain(|k, _| labels.contains(&k.as_str()));
        for l in labels {
            self.scopes.entry(l.to_string()).or_insert_with(|| ScopeSlot { view: ScopeView::default(), docked: true, open: false });
        }
        let before = self.probes.len();
        let comps = &self.editor.circuit.components;
        self.probes.retain(|p| comps.iter().any(|c| c.label == p.label));
        if self.probes.len() != before {
            self.sync_probe_traces();
        }
        if !(self.scope_sel == PROBES && !self.probes.is_empty()) && !self.scopes.contains_key(&self.scope_sel) {
            self.scope_sel = self.scopes.keys().min().cloned().unwrap_or_else(|| if self.probes.is_empty() { String::new() } else { PROBES.into() });
        }
    }

    fn sync_probe_traces(&mut self) {
        self.probe_view.set_traces(self.probes.iter().map(|p| Trace { name: p.name(), unit: if p.current { "A" } else { "V" } }).collect());
        self.probe_view.clear();
    }

    /// Adds V (and I) of the component labelled `label` to the "Sondes" tab of the dock.
    fn add_probe(&mut self, label: &str) {
        for current in [false, true] {
            let p = Probe { label: label.to_string(), current };
            if !self.probes.contains(&p) {
                self.probes.push(p);
            }
        }
        self.sync_probe_traces();
        self.scope_sel = PROBES.into();
        self.prefs.dock_open = true;
    }

    fn advance(&mut self, real_dt: f64) {
        if let Some(st) = &mut self.editor.stress {
            st.set_ambient(self.prefs.ambient); // no-op unless the preference changed
        }
        let Some(sim) = self.sim.as_mut().filter(|_| self.running) else { return };
        // shortcut: below 1 s/s the stress filters run in real time, so a junction heats in seconds
        // instead of hours at 1 ms/s; AC power averages then follow the waveform at slow speeds.
        // Upgrade: separate electrical and thermal time steps in `Stress::update`.
        let stress_k = 1.0 / self.speed.min(1.0);
        let comps = &self.editor.circuit.components;
        let budget = self.speed * real_dt;
        let fmax = comps.iter().filter_map(|c| match c.kind {
            Kind::VoltageSource { wave, freq, .. } | Kind::Rail { wave, freq, .. } if wave != Waveform::Dc => Some(freq),
            _ => None,
        });
        let fmax = fmax.fold(0.0, f64::max);
        // Chunk = one sim substep (50 per source period) so scopes see every sample; bounded count per frame.
        let chunk = if fmax > 0.0 { (1.0 / (50.0 * fmax)).max(budget / 2000.0) } else { budget / 100.0 };
        // "Pas max" preference: no chunk longer than it (step() substeps inside a chunk as needed).
        let chunk = if self.prefs.max_step > 0.0 { chunk.min(self.prefs.max_step) } else { chunk };
        let scopes: Vec<(&String, usize)> = comps.iter().enumerate().filter(|(_, c)| c.kind == Kind::Oscilloscope).map(|(i, c)| (&c.label, i)).collect();
        let probe_idx: Vec<Option<(usize, bool)>> = self.probes.iter().map(|p| comps.iter().position(|c| c.label == p.label).map(|i| (i, p.current))).collect();
        let mut probe_vals = vec![0.0; probe_idx.len()];
        let sel = self.editor.selected.filter(|&i| i < comps.len());
        if sel != self.hist_sel {
            self.hist.clear();
            self.hist_sel = sel;
        }
        let (t0, mut left) = (Instant::now(), budget);
        while left > 1e-15 && t0.elapsed() < CPU_BUDGET {
            let h = chunk.min(left);
            if let Err(e) = sim.step(h) {
                self.error = Some(sim_msg(e));
                self.running = false;
                return;
            }
            left -= h;
            if let Some(st) = &mut self.editor.stress {
                st.update(sim, &self.editor.circuit, h * stress_k);
            }
            if let Some(i) = sel {
                let t = sim.time();
                self.hist.push_back((t, sim.pin_voltage(i, 0) - sim.pin_voltage(i, 1), sim.pin_current(i, 0)));
                while self.hist.front().is_some_and(|f| t - f.0 > HIST_SPAN) {
                    self.hist.pop_front();
                }
            }
            if !probe_idx.is_empty() {
                for (v, p) in probe_vals.iter_mut().zip(&probe_idx) {
                    *v = match *p {
                        Some((i, false)) => sim.pin_voltage(i, 0) - sim.pin_voltage(i, 1),
                        Some((i, true)) => sim.pin_current(i, 0),
                        None => 0.0,
                    };
                }
                self.probe_view.push_multi(sim.time(), &probe_vals);
            }
            for &(label, i) in &scopes {
                let com = sim.pin_voltage(i, 2);
                if let Some(s) = self.scopes.get_mut(label) {
                    s.view.push(sim.time(), sim.pin_voltage(i, 0) - com, sim.pin_voltage(i, 1) - com);
                }
            }
        }
    }

    /// Overstress (errors) and hot junctions (warnings) of the last step, for the bottom list.
    fn refresh_stress(&mut self) {
        self.stress_issues.clear();
        let Some(st) = &self.editor.stress else { return };
        let comps = &self.editor.circuit.components;
        let name = |i: usize| comps.get(i).map_or(String::new(), |c| if c.label.is_empty() { c.kind.name().to_string() } else { c.label.clone() });
        let issues = st.issues();
        for x in &issues {
            self.stress_issues.push(ErcIssue { severity: Severity::Error, message_fr: format!("{} : {}", name(x.comp), crate::editor::issue_text(x)), component: Some(x.comp) });
        }
        for (i, c) in comps.iter().enumerate() {
            let (Some(tj), Some(max)) = (st.tj(i), c.rating.tj_max) else { continue };
            if tj > max - crate::editor::TJ_MARGIN && !issues.iter().any(|x| x.comp == i && x.what == StressKind::OverTemp) {
                self.stress_issues.push(ErcIssue { severity: Severity::Warning, message_fr: format!("{} : jonction chaude, Tj {tj:.0} °C (max {max:.0} °C)", name(i)), component: Some(i) });
            }
        }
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

    // ---- menus ---------------------------------------------------------------------

    fn shortcuts(&mut self, ctx: &egui::Context) {
        let (cmd, cmd_shift) = (Modifiers::COMMAND, Modifiers::COMMAND | Modifiers::SHIFT);
        let [save_as, save, new, open, prefs, quit, dock] = ctx.input_mut(|i| {
            [
                i.consume_key(cmd_shift, Key::S),
                i.consume_key(cmd, Key::S),
                i.consume_key(cmd, Key::N),
                i.consume_key(cmd, Key::O),
                i.consume_key(cmd, Key::Comma),
                i.consume_key(cmd, Key::Q),
                i.consume_key(cmd, Key::J),
            ]
        });
        if save_as || save {
            self.save(save_as);
        }
        if new {
            self.request(Pending::New);
        }
        if open {
            self.request(Pending::Open(None));
        }
        if prefs {
            self.prefs_open = Some(self.prefs_open.unwrap_or(PrefTab::General));
        }
        if quit {
            self.request(Pending::Quit);
        }
        if dock {
            self.prefs.dock_open = !self.prefs.dock_open;
        }
    }

    fn menu_bar(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let item = |ui: &mut egui::Ui, text: String, keys: &str| {
            let r = ui.add(egui::Button::new(text).shortcut_text(keys));
            if r.clicked() {
                ui.close();
            }
            r.clicked()
        };
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("Fichier", |ui| {
                if item(ui, format!("{}  Nouveau", ph::FILE_PLUS), "Ctrl+N") {
                    self.request(Pending::New);
                }
                if item(ui, format!("{}  Ouvrir…", ph::FOLDER_OPEN), "Ctrl+O") {
                    self.request(Pending::Open(None));
                }
                ui.menu_button(format!("{}  Fichiers récents", ph::CLOCK_COUNTER_CLOCKWISE), |ui| {
                    if self.prefs.recent.is_empty() {
                        ui.label(RichText::new("Aucun fichier récent").weak());
                    }
                    for p in self.prefs.recent.clone() {
                        if ui.button(file_name(&p)).on_hover_text(p.display().to_string()).clicked() {
                            ui.close();
                            if p.exists() {
                                self.request(Pending::Open(Some(p)));
                            } else {
                                self.prefs.recent.retain(|x| *x != p);
                                self.prefs_dirty = true;
                                self.file_error = Some(format!("Le fichier « {} » n'existe plus ; il a été retiré de la liste.", p.display()));
                            }
                        }
                    }
                    if !self.prefs.recent.is_empty() {
                        ui.separator();
                        if ui.button("Effacer la liste").clicked() {
                            self.prefs.recent.clear();
                            self.prefs_dirty = true;
                            ui.close();
                        }
                    }
                });
                ui.menu_button(format!("{}  Exemples", ph::LIGHTBULB), |ui| {
                    for (i, (name, _)) in EXAMPLES.iter().enumerate() {
                        if ui.button(*name).clicked() {
                            self.request(Pending::Example(i));
                            ui.close();
                        }
                    }
                });
                ui.separator();
                if item(ui, format!("{}  Enregistrer", ph::FLOPPY_DISK), "Ctrl+S") {
                    self.save(false);
                }
                if item(ui, "      Enregistrer sous…".into(), "Ctrl+Maj+S") {
                    self.save(true);
                }
                ui.separator();
                if item(ui, format!("{}  Importer des modèles SPICE…", ph::FILE_ARROW_DOWN), "") {
                    self.editor.import_spice();
                }
                ui.separator();
                if item(ui, format!("{}  Préférences…", ph::GEAR), "Ctrl+,") {
                    self.prefs_open = Some(PrefTab::General);
                }
                ui.separator();
                if item(ui, format!("{}  Quitter", ph::SIGN_OUT), "Ctrl+Q") {
                    self.request(Pending::Quit);
                }
            });
            ui.menu_button("Édition", |ui| self.editor.menu_edit(ui));
            ui.menu_button("Affichage", |ui| {
                if ui.radio(self.prefs.dark, "Thème sombre").clicked() {
                    self.set_theme(&ctx, true);
                }
                if ui.radio(!self.prefs.dark, "Thème clair").clicked() {
                    self.set_theme(&ctx, false);
                }
                ui.separator();
                ui.checkbox(&mut self.overlay.opts.dots, "Animation du courant");
                ui.checkbox(&mut self.overlay.opts.colors, "Couleurs de tension");
                ui.checkbox(&mut self.overlay.opts.pin_values, "Valeurs sur les broches").on_hover_text("Écrit la tension et le courant à côté de chaque broche du composant sélectionné");
                ui.separator();
                if item(ui, format!("{}  Bibliothèque…", ph::BOOKS), "Ctrl+L") {
                    self.editor.request_library();
                }
                let dock = if self.prefs.dock_open { "Replier le panneau de droite" } else { "Afficher le panneau de droite" };
                if item(ui, format!("{}  {dock}", ph::SIDEBAR_SIMPLE), "Ctrl+J") {
                    self.prefs.dock_open = !self.prefs.dock_open;
                }
                ui.checkbox(&mut self.bottom_on, "Panneau Règles électriques");
                ui.checkbox(&mut self.editor.parts_open, "Onglet Composants (P)");
                ui.separator();
                let z = ctx.zoom_factor();
                if item(ui, format!("{}  Agrandir l'interface", ph::MAGNIFYING_GLASS_PLUS), "Ctrl+=") {
                    self.set_ui_scale(&ctx, z + 0.1);
                }
                if item(ui, format!("{}  Réduire l'interface", ph::MAGNIFYING_GLASS_MINUS), "Ctrl+-") {
                    self.set_ui_scale(&ctx, z - 0.1);
                }
                if item(ui, "      Taille normale".into(), "Ctrl+0") {
                    self.set_ui_scale(&ctx, 1.0);
                }
            });
            ui.menu_button("Simulation", |ui| {
                if ui.add_enabled(!self.running, egui::Button::new(format!("{}  Lancer", ph::PLAY)).shortcut_text("Espace")).clicked() {
                    self.start();
                    ui.close();
                }
                if ui.add_enabled(self.running, egui::Button::new(format!("{}  Pause", ph::PAUSE)).shortcut_text("Espace")).clicked() {
                    self.running = false;
                    ui.close();
                }
                if item(ui, format!("{}  Réinitialiser (t = 0)", ph::ARROW_COUNTER_CLOCKWISE), "") {
                    self.rebuild();
                }
                ui.separator();
                ui.menu_button(format!("{}  Vitesse", ph::GAUGE), |ui| {
                    for v in SPEEDS {
                        ui.radio_value(&mut self.speed, v, fmt_si(v, "s/s"));
                    }
                });
                if item(ui, format!("{}  Réglages de simulation…", ph::SLIDERS), "") {
                    self.prefs_open = Some(PrefTab::Sim);
                }
            });
            ui.menu_button("Aide", |ui| {
                if item(ui, format!("{}  Raccourcis clavier", ph::KEYBOARD), "") {
                    self.help_open = true;
                }
                if item(ui, format!("{}  À propos de StormSheet", ph::INFO), "") {
                    self.about_open = true;
                }
            });
        });
    }

    fn set_ui_scale(&mut self, ctx: &egui::Context, z: f32) {
        self.prefs.ui_scale = (z * 10.0).round().clamp(7.0, 20.0) / 10.0;
        ctx.set_zoom_factor(self.prefs.ui_scale);
        self.prefs_dirty = true;
    }

    fn shortcut_grid(ui: &mut egui::Ui) {
        egui::Grid::new("keys").num_columns(2).striped(true).spacing([24.0, 6.0]).show(ui, |ui| {
            for (k, d) in SHORTCUTS {
                ui.label(RichText::new(k).monospace().strong());
                ui.label(d);
                ui.end_row();
            }
        });
    }

    fn help_window(&mut self, ctx: &egui::Context) {
        egui::Window::new(format!("{}  Raccourcis clavier", ph::KEYBOARD)).open(&mut self.help_open).collapsible(false).resizable(false).show(ctx, Self::shortcut_grid);
    }

    fn about_window(&mut self, ctx: &egui::Context) {
        let col = palette(ctx);
        egui::Window::new("À propos de StormSheet").open(&mut self.about_open).collapsible(false).resizable(false).anchor(Align2::CENTER_CENTER, egui::Vec2::ZERO).show(ctx, |ui| {
            ui.set_width(380.0);
            ui.vertical_centered(|ui| {
                ui.label(RichText::new(ph::LIGHTNING).size(40.0).color(col.accent));
                ui.label(RichText::new("StormSheet").size(24.0).strong());
                ui.label(RichText::new(format!("Version {}", env!("CARGO_PKG_VERSION"))).color(col.value_text));
                ui.add_space(6.0);
                ui.label("Simulateur de circuits électroniques en temps réel : schéma, simulation transitoire, oscilloscopes et contrôle des règles électriques.");
                ui.add_space(6.0);
                ui.label(RichText::new(format!("{} types de composants · {} références réelles · import de modèles SPICE", Kind::catalog().len(), circuit::parts().len())).small().weak());
                ui.label(RichText::new("Interface egui / eframe · icônes Phosphor").small().weak());
            });
        });
    }

    // ---- preferences -----------------------------------------------------------------

    fn prefs_window(&mut self, ctx: &egui::Context) {
        let Some(mut tab) = self.prefs_open else { return };
        let before = self.prefs.clone();
        let mut open = true;
        egui::Window::new(format!("{}  Préférences", ph::GEAR)).id(egui::Id::unique("prefs")).open(&mut open).collapsible(false).resizable(false).default_width(560.0).anchor(Align2::CENTER_CENTER, egui::Vec2::ZERO).show(ctx, |ui| {
            ui.horizontal(|ui| {
                for (t, name, icon) in [(PrefTab::General, "Général", ph::GEAR_SIX), (PrefTab::Look, "Apparence", ph::PALETTE), (PrefTab::Sim, "Simulation", ph::PULSE), (PrefTab::Keys, "Raccourcis", ph::KEYBOARD)] {
                    if ui.selectable_label(tab == t, format!("{icon}  {name}")).clicked() {
                        tab = t;
                    }
                }
            });
            ui.separator();
            ui.set_min_height(280.0);
            let row = |ui: &mut egui::Ui, label: &str| {
                ui.label(label);
            };
            match tab {
                PrefTab::General => {
                    egui::Grid::new("pref_general").num_columns(2).spacing([24.0, 10.0]).show(ui, |ui| {
                        row(ui, "Langue");
                        ui.add_enabled(false, egui::Button::new("Français"));
                        ui.end_row();
                        row(ui, "Sauvegarde automatique");
                        let r = egui::ComboBox::from_id_salt("autosave").selected_text(if self.prefs.autosave_secs == 0 { "Désactivée".to_string() } else { format!("toutes les {} s", self.prefs.autosave_secs) }).show_ui(ui, |ui| {
                            for s in [0, 30, 60, 120, 300] {
                                ui.selectable_value(&mut self.prefs.autosave_secs, s, if s == 0 { "Désactivée".to_string() } else { format!("toutes les {s} s") });
                            }
                        });
                        r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Sauvegarde automatique"));
                        ui.end_row();
                        row(ui, "Fichiers récents");
                        let n = self.prefs.recent_max;
                        ui.add(egui::Slider::new(&mut self.prefs.recent_max, 1..=20).show_value(false).text(format!("{n} fichiers")));
                        ui.end_row();
                    });
                    ui.add_space(8.0);
                    ui.label(RichText::new("La sauvegarde automatique protège le travail non enregistré (fichier autosave.storm dans le dossier StormSheet de %APPDATA%) ; il est proposé à la récupération au démarrage suivant après une fermeture imprévue.").small().weak());
                }
                PrefTab::Look => {
                    egui::Grid::new("pref_look").num_columns(2).spacing([24.0, 10.0]).show(ui, |ui| {
                        row(ui, "Thème");
                        ui.horizontal(|ui| {
                            if ui.selectable_label(self.prefs.dark, format!("{}  Sombre", ph::MOON)).clicked() {
                                self.set_theme(ctx, true);
                            }
                            if ui.selectable_label(!self.prefs.dark, format!("{}  Clair", ph::SUN)).clicked() {
                                self.set_theme(ctx, false);
                            }
                        });
                        ui.end_row();
                        row(ui, "Taille de l'interface");
                        let mut z = self.prefs.ui_scale * 100.0;
                        let shown = z;
                        if ui.add(egui::Slider::new(&mut z, 70.0..=200.0).step_by(10.0).show_value(false).text(format!("{shown:.0} %"))).changed() {
                            self.set_ui_scale(ctx, z / 100.0);
                        }
                        ui.end_row();
                        row(ui, "Épaisseur des fils");
                        let ww = self.prefs.wire_width;
                        ui.add(egui::Slider::new(&mut self.prefs.wire_width, 0.5..=3.0).step_by(0.25).show_value(false).text(format!("{ww:.2} ×")));
                        ui.end_row();
                        row(ui, "Grille du schéma");
                        ui.checkbox(&mut self.prefs.grid, "Afficher les points de grille");
                        ui.end_row();
                        row(ui, "Courant");
                        if ui.checkbox(&mut self.prefs.current_view, "Animation du courant et couleurs de tension").changed() {
                            self.overlay.opts.dots = self.prefs.current_view;
                            self.overlay.opts.colors = self.prefs.current_view;
                        }
                        ui.end_row();
                    });
                }
                PrefTab::Sim => {
                    egui::Grid::new("pref_sim").num_columns(2).spacing([24.0, 10.0]).show(ui, |ui| {
                        row(ui, "Vitesse par défaut");
                        let r = egui::ComboBox::from_id_salt("pref_speed").selected_text(fmt_si(self.prefs.speed, "s/s")).show_ui(ui, |ui| {
                            for v in SPEEDS {
                                ui.selectable_value(&mut self.prefs.speed, v, fmt_si(v, "s/s"));
                            }
                        });
                        r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Vitesse par défaut"));
                        ui.end_row();
                        row(ui, "Pas maximal");
                        let name = |v: f64| if v == 0.0 { "Automatique".to_string() } else { fmt_si(v, "s") };
                        let r = egui::ComboBox::from_id_salt("pref_step").selected_text(name(self.prefs.max_step)).show_ui(ui, |ui| {
                            for v in MAX_STEPS {
                                ui.selectable_value(&mut self.prefs.max_step, v, name(v));
                            }
                        });
                        r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Pas maximal"));
                        ui.end_row();
                        row(ui, "Température ambiante");
                        let a = self.prefs.ambient;
                        ui.add(egui::Slider::new(&mut self.prefs.ambient, -40.0..=125.0).step_by(1.0).show_value(false).text(format!("{a:.0} °C")));
                        ui.end_row();
                        row(ui, "Précision");
                        ui.horizontal(|ui| {
                            for (p, n, tip) in [(Precision::Rapide, "Rapide", "Tolérance relative 0,1 % : plus fluide sur les gros schémas"), (Precision::Normal, "Normale", "Tolérance relative 0,01 % (par défaut)"), (Precision::Precis, "Précise", "Tolérance relative 0,001 % : plus lent")] {
                                ui.selectable_value(&mut self.prefs.precision, p, n).on_hover_text(tip);
                            }
                        });
                        ui.end_row();
                    });
                    ui.add_space(8.0);
                    ui.label(RichText::new("La vitesse par défaut s'applique aux nouveaux schémas (la barre de simulation la change pour le schéma ouvert). Le pas maximal limite la durée simulée entre deux échantillons des oscilloscopes. La précision s'applique à la prochaine réinitialisation de la simulation. La température ambiante sert au calcul de la température de jonction des composants.").small().weak());
                }
                PrefTab::Keys => {
                    egui::ScrollArea::vertical().max_height(360.0).show(ui, Self::shortcut_grid);
                }
            }
        });
        self.prefs_open = open.then_some(tab);
        if self.prefs != before {
            self.prefs.recent.truncate(self.prefs.recent_max);
            self.prefs_dirty = true;
        }
    }

    // ---- dialogs ---------------------------------------------------------------------

    fn dialogs(&mut self, ctx: &egui::Context) {
        let col = palette(ctx);
        if let Some(p) = self.pending.clone() {
            let name = self.path.as_deref().map_or("Sans titre".to_string(), file_name);
            let mut choice = None;
            let m = egui::Modal::new(egui::Id::unique("confirm")).show(ctx, |ui| {
                ui.set_width(420.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new(ph::WARNING).size(28.0).color(col.warning));
                    ui.vertical(|ui| {
                        ui.label(RichText::new(format!("Enregistrer les modifications de « {name} » ?")).strong().size(16.0));
                        ui.label("Sinon, les modifications depuis le dernier enregistrement seront perdues.");
                    });
                });
                ui.add_space(10.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.add(egui::Button::new(RichText::new("Enregistrer").strong()).fill(col.accent.gamma_multiply(0.5))).clicked() {
                        choice = Some(0);
                    }
                    if ui.button("Ne pas enregistrer").clicked() {
                        choice = Some(1);
                    }
                    if ui.button("Annuler").clicked() {
                        choice = Some(2);
                    }
                });
            });
            match choice {
                Some(0) => {
                    if self.save(false) {
                        self.perform(p);
                    }
                }
                Some(1) => self.perform(p),
                Some(_) => self.pending = None,
                None if m.should_close() => self.pending = None,
                None => {}
            }
        }
        if let Some(f) = &self.recovery {
            let n = f.circuit.components.len();
            let mut choice = None;
            egui::Modal::new(egui::Id::unique("recovery")).show(ctx, |ui| {
                ui.set_width(440.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new(ph::LIFEBUOY).size(28.0).color(col.accent));
                    ui.vertical(|ui| {
                        ui.label(RichText::new("Récupérer le travail non enregistré ?").strong().size(16.0));
                        ui.label(format!("StormSheet n'a pas été fermé normalement. Une sauvegarde automatique du schéma ({n} composant(s)) est disponible."));
                    });
                });
                ui.add_space(10.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.add(egui::Button::new(RichText::new("Récupérer").strong()).fill(col.accent.gamma_multiply(0.5))).clicked() {
                        choice = Some(true);
                    }
                    if ui.button("Ignorer").clicked() {
                        choice = Some(false);
                    }
                });
            });
            match choice {
                Some(true) => {
                    let f = self.recovery.take().unwrap();
                    self.apply_doc(f);
                    self.path = None;
                    self.saved = (u64::MAX, u64::MAX); // recovered = not saved anywhere
                    self.editor.set_status("Schéma récupéré depuis la sauvegarde automatique : enregistrez-le (Ctrl+S).", false);
                }
                Some(false) => {
                    self.recovery = None;
                    self.remove_autosave();
                }
                None => {}
            }
        }
        if let Some(msg) = self.file_error.clone() {
            let m = egui::Modal::new(egui::Id::unique("file_error")).show(ctx, |ui| {
                ui.set_width(420.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new(ph::WARNING_OCTAGON).size(28.0).color(col.error));
                    ui.add(egui::Label::new(msg).wrap());
                });
                ui.add_space(8.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.button("OK").clicked()).inner
            });
            if m.inner || m.should_close() {
                self.file_error = None;
            }
        }
    }

    // ---- floating simulation bar ---------------------------------------------------

    fn sim_bar(&mut self, ctx: &egui::Context, view: &crate::editor::CanvasView) {
        let col = palette(ctx);
        let pos = egui::pos2(view.rect.center().x, view.rect.top() + 10.0);
        egui::Area::new(egui::Id::unique("sim_bar")).order(egui::Order::Foreground).pivot(Align2::CENTER_TOP).fixed_pos(pos).show(ctx, |ui| {
            egui::Frame::window(ui.style()).corner_radius(14).inner_margin(egui::Margin::symmetric(12, 8)).show(ui, |ui| {
                ui.horizontal(|ui| {
                    let (icon, tip) = if self.running { (ph::PAUSE, "Pause (Espace)") } else { (ph::PLAY, "Lancer (Espace)") };
                    let fill = if self.running { col.warning } else { col.ok };
                    let b = egui::Button::new(RichText::new(icon).size(22.0).color(egui::Color32::BLACK)).fill(fill).min_size(vec2(44.0, 34.0)).corner_radius(10);
                    if ui.add(b).on_hover_text(tip).clicked() {
                        self.toggle_run();
                    }
                    if ui.add(egui::Button::new(RichText::new(ph::ARROW_COUNTER_CLOCKWISE).size(18.0)).min_size(vec2(34.0, 34.0))).on_hover_text("Réinitialiser (t = 0)").clicked() {
                        self.rebuild();
                    }
                    ui.separator();
                    let r = egui::ComboBox::from_id_salt("speed").width(86.0).selected_text(fmt_si(self.speed, "s/s")).show_ui(ui, |ui| {
                        for v in SPEEDS {
                            ui.selectable_value(&mut self.speed, v, fmt_si(v, "s/s"));
                        }
                    });
                    r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Vitesse de simulation"));
                    ui.separator();
                    ui.label(RichText::new(format!("t = {}", fmt_si(self.sim.as_ref().map_or(0.0, |s| s.time()), "s"))).monospace());
                    ui.separator();
                    let (txt, c) = self.run_state(&col);
                    let r = ui.label(RichText::new(format!("{}  {txt}", ph::CIRCLE)).color(c).strong());
                    if let Some(e) = &self.error {
                        r.on_hover_text(e);
                    }
                });
            });
        });
        let Some(msg) = self.error.clone() else { return };
        let target = self.erc.iter().find(|i| i.severity == Severity::Error).and_then(|i| i.component);
        let mut jump = None;
        egui::Area::new(egui::Id::unique("sim_error")).order(egui::Order::Foreground).pivot(Align2::CENTER_TOP).fixed_pos(pos + vec2(0.0, 64.0)).show(ctx, |ui| {
            egui::Frame::new().fill(col.error.gamma_multiply(0.25)).stroke(egui::Stroke::new(1.0, col.error)).corner_radius(8).inner_margin(egui::Margin::symmetric(12, 8)).show(ui, |ui| {
                ui.set_max_width((view.rect.width() - 40.0).clamp(200.0, 620.0));
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(ph::WARNING_OCTAGON).color(col.error));
                    ui.label(RichText::new(&msg).color(col.text));
                    if let Some(i) = target {
                        if ui.button("Voir le problème").clicked() {
                            jump = Some(i);
                        }
                    }
                });
            });
        });
        if let Some(i) = jump {
            self.editor.select(i);
        }
    }

    fn run_state(&self, col: &theme::Palette) -> (&'static str, egui::Color32) {
        match (&self.error, &self.sim, self.running) {
            (Some(_), ..) => ("Erreur", col.error),
            (None, Some(_), true) => ("En cours", col.ok),
            (None, Some(_), false) => ("Pause", col.warning),
            _ => ("Arrêté", col.value_text),
        }
    }

    // ---- right dock: scopes on top, inspector below -----------------------------------

    fn probes_view(&mut self, ui: &mut egui::Ui) {
        let mut remove = None;
        ui.horizontal_wrapped(|ui| {
            for (n, p) in self.probes.iter().enumerate() {
                if ui.small_button(format!("{}  {}", ph::X, p.name())).on_hover_text("Retirer cette courbe").clicked() {
                    remove = Some(n);
                }
            }
        });
        if let Some(n) = remove {
            self.probes.remove(n);
            self.sync_probe_traces();
        }
        if !self.probes.is_empty() {
            egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| self.probe_view.ui(ui));
        }
    }

    fn scope_area(&mut self, ui: &mut egui::Ui) {
        let col = palette(ui.ctx());
        let mut names: Vec<String> = self.scopes.keys().cloned().collect();
        names.sort();
        ui.horizontal(|ui| {
            ui.label(RichText::new(ph::PULSE).color(col.accent));
            for n in &names {
                let slot = self.scopes.get_mut(n).unwrap();
                let t = if slot.docked { scope_title(n).to_string() } else { format!("{}  {}", scope_title(n), ph::ARROW_SQUARE_OUT) };
                let r = ui.selectable_label(self.scope_sel == *n, t);
                if r.clicked() {
                    self.scope_sel = n.clone();
                    slot.open |= !slot.docked;
                }
                if !slot.docked {
                    r.on_hover_text("Détaché dans une fenêtre");
                }
            }
            if !self.probes.is_empty() && ui.selectable_label(self.scope_sel == PROBES, format!("Sondes ({})", self.probes.len())).clicked() {
                self.scope_sel = PROBES.into();
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button(ph::CARET_DOUBLE_RIGHT).on_hover_text("Replier le panneau (Ctrl+J)").clicked() {
                    self.prefs.dock_open = false;
                }
                if let Some(slot) = self.scopes.get_mut(&self.scope_sel).filter(|s| s.docked) {
                    if ui.small_button(format!("{}  Détacher", ph::ARROW_SQUARE_OUT)).on_hover_text("Afficher cet oscilloscope dans une fenêtre flottante").clicked() {
                        slot.docked = false;
                        slot.open = true;
                    }
                }
            });
        });
        ui.separator();
        let sel = self.scope_sel.clone();
        match self.scopes.get_mut(&sel) {
            _ if sel == PROBES => self.probes_view(ui),
            Some(slot) if slot.docked => {
                egui::ScrollArea::both().id_salt("dock_scope_view").auto_shrink([false, false]).show(ui, |ui| slot.view.ui(ui));
            }
            Some(slot) => {
                ui.add_space(12.0);
                ui.vertical_centered(|ui| {
                    ui.label(RichText::new(format!("{} est affiché dans une fenêtre.", scope_title(&sel))).weak());
                    if ui.button(format!("{}  Ancrer ici", ph::ARROW_LINE_RIGHT)).clicked() {
                        slot.docked = true;
                        slot.open = false;
                    }
                });
            }
            None => {}
        }
    }

    fn dock(&mut self, ui: &mut egui::Ui) {
        let col = palette(ui.ctx());
        if !self.scopes.is_empty() || !self.probes.is_empty() {
            let max = (ui.available_height() - 160.0).max(160.0);
            let r = egui::Panel::top("dock_scope").resizable(true).default_size(self.prefs.dock_scope_h.min(max)).size_range(140.0..=max).show(ui, |ui| self.scope_area(ui));
            let h = r.response.rect.height();
            if (h - self.prefs.dock_scope_h).abs() > 1.0 && !ui.input(|i| i.pointer.any_down()) {
                self.prefs.dock_scope_h = h;
                self.prefs_dirty = true;
            }
        }
        if self.editor.has_selection() {
            let (sim, running, hist, probed) = (&self.sim, self.running, &self.hist, &self.probes);
            let mut want_probe = None;
            ui.add_space(4.0);
            self.editor.inspector(ui, &mut |ui, i, comp| live_panel(ui, i, comp, sim.as_ref(), running, hist, probed, &mut want_probe));
            if let Some(l) = want_probe {
                self.add_probe(&l);
            }
        } else {
            ui.add_space(24.0);
            ui.vertical_centered(|ui| {
                ui.label(RichText::new(ph::CURSOR_CLICK).size(30.0).color(col.value_text));
                ui.label(RichText::new("Aucune sélection").strong());
                ui.label(RichText::new("Cliquez sur un composant pour régler ses valeurs, choisir son modèle réel et suivre ses mesures en direct.").small().weak());
            });
            if self.scopes.is_empty() && self.probes.is_empty() {
                ui.with_layout(egui::Layout::bottom_up(egui::Align::Max), |ui| {
                    if ui.small_button(ph::CARET_DOUBLE_RIGHT).on_hover_text("Replier le panneau (Ctrl+J)").clicked() {
                        self.prefs.dock_open = false;
                    }
                });
            }
        }
    }

    fn erc_panel(&mut self, ui: &mut egui::Ui) {
        let col = palette(ui.ctx());
        let mut pick = None;
        ui.horizontal(|ui| {
            let t = if self.stress_issues.is_empty() { format!("Règles électriques ({})", self.erc.len()) } else { format!("Règles électriques ({}) · Contraintes ({})", self.erc.len(), self.stress_issues.len()) };
            ui.label(RichText::new(format!("{}  {t}", ph::WARNING)).strong());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button(ph::X).on_hover_text("Masquer (Affichage > Panneau Règles électriques)").clicked() {
                    self.bottom_on = false;
                }
            });
        });
        ui.separator();
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            for i in self.erc.iter().chain(&self.stress_issues) {
                let (icon, c) = if i.severity == Severity::Error { (ph::WARNING_OCTAGON, col.error) } else { (ph::WARNING, col.warning) };
                if ui.link(RichText::new(format!("{icon} {}", i.message_fr)).color(c)).clicked() {
                    pick = i.component;
                }
            }
        });
        if let Some(i) = pick {
            self.editor.select(i);
        }
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        let col = palette(ui.ctx());
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            let (sel, msg) = self.editor.status_line();
            let zoom = self.editor.view().map_or(100.0, |v| v.zoom / 20.0 * 100.0);
            ui.label(RichText::new(format!("{}  {zoom:.0} %", ph::MAGNIFYING_GLASS))).on_hover_text("Zoom du schéma (molette)");
            ui.separator();
            ui.label(RichText::new(self.cursor.map_or("x –  y –".to_string(), |(x, y)| format!("x {x}  y {y}"))).monospace()).on_hover_text("Position du curseur, en pas de grille");
            ui.separator();
            let (txt, c) = self.run_state(&col);
            ui.label(RichText::new(format!("{}  {txt}", ph::CIRCLE)).color(c));
            ui.label(RichText::new(format!("t = {}  ·  {}", fmt_si(self.sim.as_ref().map_or(0.0, |s| s.time()), "s"), fmt_si(self.speed, "s/s"))).monospace());
            ui.separator();
            let se = self.stress_issues.iter().filter(|i| i.severity == Severity::Error).count();
            let (e, w) = (self.erc_errors() + se, self.erc.len() + self.stress_issues.len() - self.erc_errors() - se);
            if ui.add(egui::Label::new(RichText::new(format!("{}  {e} erreur(s), {w} avert.", ph::WARNING)).color(if e > 0 { col.error } else if w > 0 { col.warning } else { col.ok })).sense(egui::Sense::click())).on_hover_text("Règles électriques : cliquer pour afficher le panneau").clicked() {
                self.bottom_on = true;
            }
            ui.separator();
            ui.label(sel);
            if let Some((m, err)) = msg {
                ui.separator();
                ui.add(egui::Label::new(RichText::new(m).color(if err { col.error } else { col.value_text })).truncate());
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let (g, tip) = if self.prefs.dark { (ph::SUN, "Passer au thème clair") } else { (ph::MOON, "Passer au thème sombre") };
                if ui.small_button(g).on_hover_text(tip).clicked() {
                    self.set_theme(&ctx, !self.prefs.dark);
                }
                if ui.small_button(ph::GEAR).on_hover_text("Préférences (Ctrl+,)").clicked() {
                    self.prefs_open = Some(PrefTab::General);
                }
            });
        });
    }
}

/// Live measures of the selected component: instantaneous values, last-second statistics, state.
#[allow(clippy::too_many_arguments)]
fn live_panel(ui: &mut egui::Ui, i: usize, comp: &circuit::Component, sim: Option<&Simulator>, running: bool, hist: &VecDeque<(f64, f64, f64)>, probed: &[Probe], want_probe: &mut Option<String>) {
    let col = palette(ui.ctx());
    egui::Frame::group(ui.style()).fill(col.card).corner_radius(8).inner_margin(egui::Margin::same(10)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.label(RichText::new("Mesures").heading());
        let has = probed.iter().any(|p| p.label == comp.label);
        let ok = !comp.label.is_empty() && !matches!(comp.kind, Kind::Ground | Kind::Oscilloscope | Kind::NetLabel { .. });
        let b = ui.add_enabled(ok && !has, egui::Button::new(format!("{}  Afficher dans l'oscilloscope", ph::CHART_LINE)));
        if b.clicked() {
            *want_probe = Some(comp.label.clone());
        }
        b.on_hover_text(if has { "Déjà affiché dans l'onglet Sondes du panneau de droite" } else if ok { "Ajoute V(…) et I(…) de ce composant à l'onglet Sondes du panneau de droite" } else { "Donnez d'abord une référence au composant" });
        ui.add_space(4.0);
        let Some(sim) = sim else {
            ui.label(RichText::new("Lancez la simulation pour voir les mesures.").weak());
            return;
        };
        let n = comp.pins().len();
        if n == 2 {
            let (v, cur) = (sim.pin_voltage(i, 0) - sim.pin_voltage(i, 1), sim.pin_current(i, 0));
            ui.columns(3, |c| {
                for (ui, (l, t, k)) in c.iter_mut().zip([("Tension", fmt_si(v, "V"), col.accent), ("Courant", fmt_si(cur, "A"), col.warning), ("Puissance", fmt_si(v * cur, "W"), col.text)]) {
                    ui.vertical(|ui| {
                        ui.label(RichText::new(l).small().weak());
                        ui.label(RichText::new(t).size(17.0).strong().monospace().color(k));
                    });
                }
            });
            ui.add_space(4.0);
        }
        let (v, cur): (Vec<f64>, Vec<f64>) = (0..n).map(|p| (sim.pin_voltage(i, p), sim.pin_current(i, p))).unzip();
        egui::Grid::new("live_pins").num_columns(3).striped(true).spacing([12.0, 4.0]).show(ui, |ui| {
            for h in ["Broche".to_string(), "V / masse".into(), format!("I ({} entre, {} sort)", ph::ARROW_DOWN, ph::ARROW_UP)] {
                ui.label(RichText::new(h).small().weak());
            }
            ui.end_row();
            for (p, name) in pin_names(&comp.kind).into_iter().enumerate() {
                ui.label(name);
                ui.monospace(fmt_si(v[p], "V"));
                ui.monospace(amps_in(cur[p]));
                ui.end_row();
            }
        });
        let mut rows = derived(&comp.kind, &v, &cur, sim.state(i));
        if n != 2 {
            // Σ V·I over the pins: power delivered to the part (implicit supplies return at 0 V).
            rows.push(("Puissance dissipée", fmt_si(v.iter().zip(&cur).map(|(v, i)| v * i).sum(), "W")));
        }
        if !rows.is_empty() {
            ui.add_space(4.0);
            egui::Grid::new("live_derived").num_columns(2).spacing([12.0, 4.0]).show(ui, |ui| {
                for (l, t) in rows {
                    ui.label(RichText::new(l).weak());
                    ui.label(RichText::new(t).monospace().strong());
                    ui.end_row();
                }
            });
        }
        if let Some(t) = state_text(&comp.kind, sim.state(i)) {
            ui.add_space(4.0);
            ui.label(RichText::new(t).strong().color(col.accent));
        }
        if hist.len() > 1 {
            let (vl, il) = if n == 2 { ("V", "I") } else { ("V(1−2)", "I(1)") };
            ui.add_space(6.0);
            ui.label(RichText::new(format!("Sur la dernière seconde{}", if running { "" } else { " (pause)" })).small().weak());
            egui::Grid::new("live_stats").num_columns(4).spacing([12.0, 4.0]).show(ui, |ui| {
                for h in ["", "Crête", "Moyenne", "Efficace"] {
                    ui.label(RichText::new(h).weak());
                }
                ui.end_row();
                for (name, unit, pick) in [(vl, "V", 1usize), (il, "A", 2)] {
                    let x = |s: &(f64, f64, f64)| if pick == 1 { s.1 } else { s.2 };
                    // shortcut: plain sample average (samples are ~uniform in time); upgrade to time-weighted if steps vary a lot.
                    let len = hist.len() as f64;
                    let peak = hist.iter().map(|s| x(s).abs()).fold(0.0, f64::max);
                    let mean = hist.iter().map(x).sum::<f64>() / len;
                    let rms = (hist.iter().map(|s| x(s) * x(s)).sum::<f64>() / len).sqrt();
                    ui.label(name);
                    for v in [peak, mean, rms] {
                        ui.monospace(fmt_si(v, unit));
                    }
                    ui.end_row();
                }
            });
            sparklines(ui, hist, &col);
        }
    });
}

/// Quantities that mean something for this kind, from the pin voltages `v` (to ground), the currents
/// `i` into the pins and `Simulator::state`. Pin order is `Kind::pin_offsets`.
fn derived(k: &Kind, v: &[f64], i: &[f64], state: f64) -> Vec<(&'static str, String)> {
    let d = |a: usize, b: usize| v[a] - v[b];
    let vv = |x: f64| fmt_si(x, "V");
    let aa = |x: f64| fmt_si(x, "A");
    // Ratio of two currents, "—" when the denominator is noise.
    let ratio = |a: f64, b: f64| if b.abs() < 1e-12 { "—".to_string() } else { format!("{:.1}", a / b) };
    let on = state > 0.5;
    match *k {
        Kind::Npn { .. } | Kind::Pnp { .. } => vec![("Vbe", vv(d(1, 2))), ("Vce", vv(d(0, 2))), ("Ic", aa(i[0])), ("Ib", aa(i[1])), ("β effectif (Ic/Ib)", ratio(i[0], i[1]))],
        Kind::NMos { .. } | Kind::PMos { .. } | Kind::NJfet { .. } | Kind::PJfet { .. } => vec![("Vgs", vv(d(1, 2))), ("Vds", vv(d(0, 2))), ("Id", aa(i[0])), ("Ig", aa(i[1]))],
        Kind::Igbt { .. } => vec![("Vge", vv(d(1, 2))), ("Vce", vv(d(0, 2))), ("Ic", aa(i[0]))],
        Kind::Transformer { .. } => vec![
            ("V primaire (P1+ − P1−)", vv(d(0, 1))),
            ("I primaire (entre par P1+)", aa(i[0])),
            ("V secondaire (P2+ − P2−)", vv(d(2, 3))),
            ("I secondaire (sort par P2+)", aa(-i[2])),
            ("P primaire", fmt_si(d(0, 1) * i[0], "W")),
            ("P secondaire (fournie)", fmt_si(-d(2, 3) * i[2], "W")),
        ],
        Kind::Relay { .. } | Kind::RelaySpdt { .. } => vec![
            ("V bobine", vv(d(0, 1))),
            ("I bobine", aa(i[0])),
            ("Contact", if matches!(k, Kind::Relay { .. }) { if on { "COM-NO fermé" } else { "COM-NO ouvert" } } else if on { "COM-NO" } else { "COM-NC" }.into()),
            ("I contact (entre par COM)", aa(i[2])),
        ],
        Kind::Bridge => vec![("V AC (AC1 − AC2)", vv(d(0, 1))), ("I AC (entre par AC1)", aa(i[0])), ("V DC (+ − −)", vv(d(2, 3))), ("I DC (sort par +)", aa(-i[2]))],
        Kind::Regulator { .. } => vec![("V entrée (IN − GND)", vv(d(0, 1))), ("I entrée", aa(i[0])), ("V sortie (OUT − GND)", vv(d(2, 1))), ("I sortie", aa(-i[2])), ("Chute IN − OUT", vv(d(0, 2)))],
        Kind::DcMotor { k: km, .. } => vec![("Vitesse", format!("{state:.1} rad/s")), ("Courant", aa(i[0])), ("FCEM (k·ω)", vv(km * state)), ("Couple moteur (k·I)", fmt_si(km * i[0], "N·m"))],
        Kind::Thyristor { .. } | Kind::Triac { .. } => vec![("V principale", vv(d(0, 1))), ("I principal", aa(i[0])), ("I gâchette", aa(i[2]))],
        Kind::OpAmp { .. } | Kind::Comparator { .. } => vec![("V différentielle (in+ − in−)", vv(d(0, 1))), ("V sortie", vv(v[2])), ("I sortie", aa(-i[2]))],
        Kind::OpAmp5 { .. } => vec![("V différentielle (in+ − in−)", vv(d(0, 1))), ("V sortie", vv(v[2])), ("I sortie", aa(-i[2])), ("Alimentation (V+ − V−)", vv(d(3, 4)))],
        Kind::Optocoupler { .. } => vec![("V LED", vv(d(0, 1))), ("I LED", aa(i[0])), ("Vce", vv(d(2, 3))), ("Ic", aa(i[2])), ("CTR effectif (Ic/I LED)", ratio(i[2], i[0]))],
        Kind::Timer555 => vec![("VCC − GND", vv(d(7, 0))), ("V sortie", vv(d(2, 0))), ("I sortie", aa(-i[2])), ("V seuil (THR)", vv(d(5, 0))), ("V déclenchement (TRIG)", vv(d(1, 0)))],
        Kind::Potentiometer { .. } => vec![("V A − B", vv(d(0, 1))), ("V curseur − B", vv(d(2, 1))), ("I curseur", aa(i[2]))],
        Kind::SwitchSpdt { to_b } => vec![("Position", if to_b { "COM-B" } else { "COM-A" }.into()), ("I COM", aa(i[0]))],
        Kind::SymSupply { .. } => vec![("+V − 0", vv(d(0, 1))), ("0 − (−V)", vv(d(1, 2))), ("I sortie +V", aa(-i[0])), ("I sortie −V", aa(-i[2]))],
        _ => vec![],
    }
}

/// V (accent) and I (warning) over the history window, each scaled to its own range.
fn sparklines(ui: &mut egui::Ui, hist: &VecDeque<(f64, f64, f64)>, col: &theme::Palette) {
    let (r, p) = ui.allocate_painter(vec2(ui.available_width(), 56.0), egui::Sense::hover());
    p.rect(r.rect, 4.0, col.canvas_bg, egui::Stroke::new(1.0, col.border), egui::StrokeKind::Inside);
    let inner = r.rect.shrink(4.0);
    let (t0, t1) = (hist.front().unwrap().0, hist.back().unwrap().0);
    for (pick, c) in [(1usize, col.accent), (2, col.warning)] {
        let x = |s: &(f64, f64, f64)| if pick == 1 { s.1 } else { s.2 };
        let (lo, hi) = hist.iter().map(x).fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)));
        let span = (hi - lo).max(1e-12);
        let pts: Vec<egui::Pos2> = hist.iter().map(|s| egui::pos2(inner.left() + inner.width() * ((s.0 - t0) / (t1 - t0).max(1e-12)) as f32, inner.bottom() - inner.height() * ((x(s) - lo) / span) as f32)).collect();
        p.add(egui::Shape::line(pts, egui::Stroke::new(1.4, c)));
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn derived_quantities() {
        // Every kind: pin indices in range, whatever the values.
        for k in Kind::catalog() {
            let n = k.pin_offsets().len();
            derived(&k, &vec![1.0; n], &vec![1e-3; n], 1.0);
        }
        let get = |rows: Vec<(&str, String)>, l: &str| rows.into_iter().find(|r| r.0.starts_with(l)).unwrap().1;
        // NPN in the active region: C 5 V, B 0.7 V, E 0 V, Ic 1 mA, Ib 10 µA.
        let bjt = || derived(&Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, &[5.0, 0.7, 0.0], &[1e-3, 1e-5, -1.01e-3], 0.0);
        assert_eq!(get(bjt(), "Vbe"), "700 mV");
        assert_eq!(get(bjt(), "Vce"), "5.00 V");
        assert_eq!(get(bjt(), "β"), "100.0");
        // Bridge: 12 V across + / −, 0.5 A leaving by +.
        let br = derived(&Kind::Bridge, &[10.0, -10.0, 12.0, 0.0], &[0.5, -0.5, -0.5, 0.5], 0.0);
        assert_eq!(get(br.clone(), "V DC"), "12.0 V");
        assert_eq!(get(br, "I DC"), "500 mA");
        let rel = derived(&Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, &[12.0, 0.0, 12.0, 12.0], &[0.03, -0.03, 0.1, -0.1], 1.0);
        assert_eq!(get(rel, "Contact"), "COM-NO fermé");
        assert_eq!(amps_in(-2e-3), format!("2.00 mA {}", ph::ARROW_UP));
        assert_eq!(amps_in(0.0), "0 A");
    }

    #[test]
    fn examples_pass_erc_and_simulate() {
        for (name, json) in EXAMPLES {
            let c: Circuit = serde_json::from_str(json).unwrap_or_else(|e| panic!("{name}: {e}"));
            let issues = erc::check(&c);
            assert!(issues.is_empty(), "{name}: {issues:?}");
            let mut sim = Simulator::new(&c).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            for _ in 0..1000 {
                sim.step(1e-5).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            }
            for (ci, k) in c.components.iter().enumerate() {
                for pi in 0..k.pins().len() {
                    assert!(sim.pin_voltage(ci, pi).is_finite() && sim.pin_current(ci, pi).is_finite(), "{name}: non-finite at {ci}.{pi}");
                }
            }
            assert!((sim.time() - 0.01).abs() < 1e-9, "{name}");
        }
    }

    #[test]
    fn examples_behave() {
        let load = |n: usize| serde_json::from_str::<Circuit>(EXAMPLES[n].1).unwrap();
        // Divider: 10 V * 2k / 3k read by the voltmeter.
        let c = load(0);
        let mut sim = Simulator::new(&c).unwrap();
        sim.step(1e-3).unwrap();
        assert!((sim.pin_voltage(2, 0) - sim.pin_voltage(2, 1) - 10.0 * 2.0 / 3.0).abs() < 1e-3);
        // D flip-flop: Q toggles at half the clock rate.
        let c = load(5);
        let mut sim = Simulator::new(&c).unwrap();
        let mut edges = 0;
        let mut last = sim.pin_voltage(1, 2) > 2.5;
        for _ in 0..4000 {
            sim.step(1e-6).unwrap();
            let q = sim.pin_voltage(1, 2) > 2.5;
            edges += (q != last) as u32;
            last = q;
        }
        assert!((3..=9).contains(&edges), "edges = {edges}"); // 4 ms at 1 kHz clock: ~4 Q edges
    }

    /// Runs `n` steps of `dt`, calling `f` after each.
    fn run(c: &Circuit, dt: f64, n: usize, f: &mut dyn FnMut(&Simulator)) -> Simulator {
        let mut s = Simulator::new(c).unwrap();
        for _ in 0..n {
            s.step(dt).unwrap();
            f(&s);
        }
        s
    }

    #[test]
    fn new_component_examples_behave() {
        let load = |n: usize| serde_json::from_str::<Circuit>(EXAMPLES[n].1).unwrap();
        // NE555 astable: f = 1.44 / ((R1 + 2 R2) C) = 686 Hz, within 10 %.
        let (mut edges, mut first, mut last, mut prev) = (0, 0.0, 0.0, false);
        run(&load(7), 1e-6, 20_000, &mut |s| {
            let hi = s.pin_voltage(1, 2) > 2.5;
            if hi && !prev && s.time() > 2e-3 {
                if edges == 0 {
                    first = s.time();
                }
                last = s.time();
                edges += 1;
            }
            prev = hi;
        });
        let f = (edges - 1) as f64 / (last - first);
        assert!(edges >= 8 && (f - 685.7).abs() < 68.6, "555: {edges} edges, {f} Hz");
        // Full-wave bridge + capacitor: 10 V peak minus two diode drops, small ripple.
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        run(&load(8), 1e-5, 10_000, &mut |s| {
            if s.time() > 0.06 {
                (lo, hi) = (lo.min(s.pin_voltage(2, 0)), hi.max(s.pin_voltage(2, 0)));
            }
        });
        assert!(lo > 7.0 && hi < 9.0 && hi - lo < 1.5, "rectifier: {lo}..{hi}");
        // 7805 behind transformer + bridge: 5 V output, unregulated input well above dropout.
        let (mut lo, mut hi, mut vin) = (f64::MAX, f64::MIN, f64::MAX);
        run(&load(9), 1e-5, 20_000, &mut |s| {
            if s.time() > 0.1 {
                (lo, hi, vin) = (lo.min(s.pin_voltage(4, 2)), hi.max(s.pin_voltage(4, 2)), vin.min(s.pin_voltage(4, 0)));
            }
        });
        assert!(lo > 4.95 && hi < 5.05 && vin > 7.0, "regulator: out {lo}..{hi}, in min {vin}");
        // Inverting amplifier on +-15 V: gain -3 on 4 V amplitude swings +-12 V (negative half needs the -15 V rail).
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        run(&load(10), 1e-5, 5000, &mut |s| {
            if s.time() > 0.01 {
                (lo, hi) = (lo.min(s.pin_voltage(2, 2)), hi.max(s.pin_voltage(2, 2)));
            }
        });
        assert!((hi - 12.0).abs() < 0.3 && (lo + 12.0).abs() < 0.3, "op-amp: {lo}..{hi}");
        // Relay follows the 5 V control signal; the lamp sees 12 V only while energized.
        let (mut on_max, mut off_max, mut seen) = (0.0f64, 0.0f64, [false; 2]);
        run(&load(11), 1e-4, 4000, &mut |s| {
            let vl = s.pin_voltage(6, 0) - s.pin_voltage(6, 1);
            if s.state(1) == 1.0 {
                (seen[1], on_max) = (true, on_max.max(vl));
            } else {
                (seen[0], off_max) = (true, off_max.max(vl));
            }
        });
        assert!(seen == [true; 2] && on_max > 11.5 && off_max < 0.5, "relay: {seen:?} {on_max} {off_max}");
        // PWM motor: spins, and a lower duty cycle gives a lower speed.
        let speed = |duty: f64| {
            let mut c = load(12);
            if let Kind::VoltageSource { duty: d, .. } = &mut c.components[4].kind {
                *d = duty;
            }
            run(&c, 1e-5, 30_000, &mut |_| {}).state(1)
        };
        let (slow, fast) = (speed(0.3), speed(0.9));
        assert!(slow > 100.0 && fast > slow && fast < 1200.0, "motor: {slow} {fast} rad/s");
        // Thyristor: off, latches on a button press, stays on after release (lamp current above holding).
        let c = load(13);
        let mut s = run(&c, 1e-5, 100, &mut |_| {});
        assert!(s.state(3) == 0.0 && s.pin_voltage(3, 0) > 11.0);
        let mut pressed = c.clone();
        pressed.components[1].kind = Kind::PushButton { pressed: true };
        for (circuit, name) in [(&pressed, "pressed"), (&c, "released")] {
            s.update_params(circuit);
            for _ in 0..1000 {
                s.step(1e-5).unwrap();
            }
            assert!(s.state(3) == 1.0 && s.pin_voltage(3, 0) < 2.0, "thyristor {name}");
        }
        // Comparator + LDR: LED driven in the light, off in the dark.
        let c = load(14);
        let mut s = run(&c, 1e-5, 200, &mut |_| {});
        assert!(s.pin_voltage(4, 2) > 4.0, "bright: {}", s.pin_voltage(4, 2));
        let mut dark = c.clone();
        if let Kind::Ldr { light, .. } = &mut dark.components[2].kind {
            *light = 0.0;
        }
        s.update_params(&dark);
        for _ in 0..200 {
            s.step(1e-5).unwrap();
        }
        assert!(s.pin_voltage(4, 2) < 0.5, "dark: {}", s.pin_voltage(4, 2));
    }

    #[test]
    fn round4_examples_behave() {
        let load = |n: usize| serde_json::from_str::<Circuit>(EXAMPLES[n].1).unwrap();
        // Loaded motor: spins up, steady armature current ≈ load torque / k = 0.3 A (a little more: internal friction).
        let s = run(&load(15), 1e-5, 100_000, &mut |_| {});
        assert!(s.state(2) > 100.0 && (s.pin_current(2, 0).abs() - 0.3).abs() < 0.06, "motor: {} rad/s, {} A", s.state(2), s.pin_current(2, 0));
        // SPDT relay: the NC lamp is lit at rest, the NO lamp once the coil switch closes.
        let c = load(16);
        let mut s = run(&c, 1e-4, 1000, &mut |_| {});
        let lamp = |s: &Simulator, i| s.pin_voltage(i, 0) - s.pin_voltage(i, 1);
        assert!(s.state(2) == 0.0 && lamp(&s, 4) > 11.0 && lamp(&s, 3).abs() < 0.5, "rest: {} {}", lamp(&s, 3), lamp(&s, 4));
        let mut on = c.clone();
        on.components[1].kind = Kind::Switch { closed: true };
        s.update_params(&on);
        for _ in 0..1000 {
            s.step(1e-4).unwrap();
        }
        assert!(s.state(2) == 1.0 && lamp(&s, 3) > 11.0 && lamp(&s, 4).abs() < 0.5, "energized: {} {}", lamp(&s, 3), lamp(&s, 4));
        // Optocoupler: the output node (R2 top) is pulled low while the LED side is driven high.
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        run(&load(17), 1e-5, 2000, &mut |s| (lo, hi) = (lo.min(s.pin_voltage(3, 0)), hi.max(s.pin_voltage(3, 0))));
        assert!(lo < 10.0 && hi > 11.5, "opto: {lo}..{hi}");
        // Ripple counter: Q1 toggles on every clock edge, Q2 at half that rate.
        let (mut t1, mut t2, mut q1, mut q2) = (0, 0, false, false);
        run(&load(18), 1e-4, 10_000, &mut |s| {
            let (a, b) = (s.pin_voltage(1, 2) > 2.5, s.pin_voltage(2, 2) > 2.5);
            (t1, t2, q1, q2) = (t1 + (a != q1) as u32, t2 + (b != q2) as u32, a, b);
        });
        assert!((7..=9).contains(&t1) && (3..=5).contains(&t2), "counter: {t1} {t2}");
        // Noise through RC: the filtered node swings much less than the raw one.
        let (mut raw, mut out) = ((0.0f64, 0.0f64), (0.0f64, 0.0f64));
        run(&load(19), 1e-5, 30_000, &mut |s| {
            if s.time() > 0.05 {
                (raw.0, raw.1) = (raw.0.min(s.pin_voltage(1, 0)), raw.1.max(s.pin_voltage(1, 0)));
                (out.0, out.1) = (out.0.min(s.pin_voltage(2, 0)), out.1.max(s.pin_voltage(2, 0)));
            }
        });
        assert!(raw.1 - raw.0 > 3.0 && out.1 - out.0 < (raw.1 - raw.0) / 3.0, "noise: raw {raw:?} filtered {out:?}");
    }

    #[test]
    fn round5_rails_and_labels_example_behaves() {
        let c: Circuit = serde_json::from_str(EXAMPLES[20].1).unwrap();
        assert!(c.components.iter().any(|k| matches!(k.kind, Kind::Rail { .. })));
        // 12 V rail -> 7805 -> output label "VCC5" -> input label in the other zone: R1 sees 5 V.
        // Sine port -> "SIG" labels -> RC low-pass (1 kΩ, 100 nF, fc = 1.6 kHz): 1 V amplitude * 0.85 at 1 kHz.
        let (mut vcc, mut lo, mut hi) = (0.0, f64::MAX, f64::MIN);
        run(&c, 1e-5, 800, &mut |s| {
            if s.time() > 4e-3 {
                vcc = s.pin_voltage(8, 0);
                (lo, hi) = (lo.min(s.pin_voltage(11, 1)), hi.max(s.pin_voltage(11, 1)));
            }
        });
        assert!((vcc - 5.0).abs() < 0.05, "VCC5 across the labels: {vcc}");
        assert!((hi - 0.85).abs() < 0.1 && (lo + 0.85).abs() < 0.1, "SIG after the RC filter: {lo}..{hi}");
    }

    #[test]
    fn shell_examples_behave() {
        let load = |n: usize| serde_json::from_str::<Circuit>(EXAMPLES[n].1).unwrap();
        // Every real reference of these examples carries the parameters of that part.
        for n in 21..25 {
            for c in load(n).components.iter().filter(|c| c.part.is_some()) {
                let p = circuit::parts().iter().find(|p| Some(p.name) == c.part.as_deref()).unwrap_or_else(|| panic!("{:?}", c.part));
                assert_eq!(p.kind, c.kind, "{}", p.name);
            }
        }
        // Centre-tapped rectifier: 230 V -> 2 x 11.5 V, each 1N4007 conducts on its half wave, ~15 V DC, small ripple.
        let (mut lo, mut hi, mut i1, mut i2) = (f64::MAX, f64::MIN, 0.0f64, 0.0f64);
        run(&load(21), 1e-5, 20_000, &mut |s| {
            if s.time() > 0.1 {
                (lo, hi) = (lo.min(s.pin_voltage(5, 0)), hi.max(s.pin_voltage(5, 0)));
                (i1, i2) = (i1.max(s.pin_current(2, 0)), i2.max(s.pin_current(3, 0)));
            }
        });
        assert!(lo > 12.5 && hi < 16.5 && hi - lo < 2.5 && i1 > 0.2 && i2 > 0.2, "centre tap: {lo}..{hi}, D1 {i1} A, D2 {i2} A");
        // DPDT reverser: switch open -> motor runs backwards; closed -> relay pulls in and it runs forwards.
        let c = load(22);
        let mut s = run(&c, 1e-4, 3000, &mut |_| {});
        assert!(s.state(0) == 0.0 && s.state(4) < -100.0, "rest: relay {} motor {} rad/s", s.state(0), s.state(4));
        let mut on = c.clone();
        on.components[1].kind = Kind::Switch { closed: true };
        s.update_params(&on);
        for _ in 0..6000 {
            s.step(1e-4).unwrap();
        }
        assert!(s.state(0) == 1.0 && s.state(4) > 100.0, "energized: relay {} motor {} rad/s", s.state(0), s.state(4));
        // Dimmer: the lamp is fed by phase-cut half-waves of both signs; more pot resistance, later firing, less conduction.
        let conduction = |pos: f64| {
            let mut c = load(23);
            if let Kind::Potentiometer { pos: p, .. } = &mut c.components[3].kind {
                *p = pos;
            }
            let (mut on, mut n, mut imax, mut imin) = (0, 0, 0.0f64, 0.0f64);
            run(&c, 2e-5, 10_000, &mut |s| {
                if s.time() > 0.1 {
                    let i = s.pin_current(1, 0);
                    (n, on, imax, imin) = (n + 1, on + (i.abs() > 0.05) as u32, imax.max(i), imin.min(i));
                }
            });
            (on as f64 / n as f64, imax, imin)
        };
        let (low, imax, imin) = conduction(0.2);
        let (high, ..) = conduction(0.8);
        assert!(low > 0.2 && low < 0.98 && imax > 0.3 && imin < -0.3, "dimmer at 20 %: {low} of the time, {imin}..{imax} A");
        assert!(high < low - 0.05, "dimmer: {high} (80 %) vs {low} (20 %)");
        // LM7805 supply: 5 V out, input stays above dropout, red LED at ~9 mA.
        let (mut lo, mut hi, mut vin, mut led) = (f64::MAX, f64::MIN, f64::MAX, 0.0);
        run(&load(24), 1e-5, 25_000, &mut |s| {
            if s.time() > 0.15 {
                (lo, hi, vin, led) = (lo.min(s.pin_voltage(7, 2)), hi.max(s.pin_voltage(7, 2)), vin.min(s.pin_voltage(7, 0)), s.pin_current(10, 0));
            }
        });
        assert!(lo > 4.9 && hi < 5.1 && vin > 8.0 && (0.005..0.012).contains(&led), "7805: out {lo}..{hi}, in min {vin}, LED {led} A");
    }
}
