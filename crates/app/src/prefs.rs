//! User preferences, saved as JSON in %APPDATA%/StormSheet/prefs.json (replaces the old
//! theme-only `stormsheet-theme.txt`, migrated on first load). Also the app data folder.
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// Newton relative tolerance presets (`reltol`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Precision {
    Rapide,
    #[default]
    Normal,
    Precis,
}

impl Precision {
    pub fn reltol(self) -> f64 {
        match self {
            Precision::Rapide => 1e-3,
            Precision::Normal => 1e-4, // the simulator's default
            Precision::Precis => 1e-5,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Prefs {
    pub dark: bool,
    /// egui zoom factor of the whole interface.
    pub ui_scale: f32,
    /// Current dots and voltage colours on the schematic.
    pub current_view: bool,
    pub grid: bool,
    /// Wire width factor on the schematic (1.0 = default).
    pub wire_width: f32,
    /// Seconds between autosaves; 0 = off.
    pub autosave_secs: u32,
    pub recent_max: usize,
    pub recent: Vec<PathBuf>,
    /// Default simulation speed (simulated s per real s).
    pub speed: f64,
    /// Upper bound of one simulation chunk (s); 0 = automatic.
    pub max_step: f64,
    pub precision: Precision,
    /// Ambient temperature of the stress evaluation, °C.
    pub ambient: f64,
    /// Right dock: height of the scope area, and whether the dock is shown.
    pub dock_scope_h: f32,
    pub dock_open: bool,
}

impl Default for Prefs {
    fn default() -> Self {
        Self {
            dark: true,
            ui_scale: 1.0,
            current_view: true,
            grid: true,
            wire_width: 1.0,
            autosave_secs: 60,
            recent_max: 10,
            recent: vec![],
            speed: 1e-3,
            max_step: 0.0,
            precision: Precision::Normal,
            ambient: 25.0,
            dock_scope_h: 480.0,
            dock_open: true,
        }
    }
}

/// %APPDATA%/StormSheet (or XDG_CONFIG_HOME / HOME elsewhere). Overridable for tests.
pub fn data_dir() -> Option<PathBuf> {
    if let Some(d) = std::env::var_os("STORMSHEET_DATA_DIR") {
        return Some(PathBuf::from(d));
    }
    let d = std::env::var_os("APPDATA").or_else(|| std::env::var_os("XDG_CONFIG_HOME")).or_else(|| std::env::var_os("HOME"))?;
    Some(PathBuf::from(d).join("StormSheet"))
}

/// Writes `text` to `dir/name` (creating `dir`), through a temp file so a crash never leaves half a file.
pub fn write_file(path: &Path, text: &str) -> std::io::Result<()> {
    if let Some(d) = path.parent() {
        std::fs::create_dir_all(d)?;
    }
    let tmp = path.with_extension("tmp");
    std::fs::write(&tmp, text)?;
    std::fs::rename(&tmp, path)
}

impl Prefs {
    pub fn load() -> Self {
        let Some(dir) = data_dir() else { return Self::default() };
        Self::load_from(&dir)
    }

    fn load_from(dir: &Path) -> Self {
        if let Some(p) = std::fs::read_to_string(dir.join("prefs.json")).ok().and_then(|s| serde_json::from_str::<Prefs>(&s).ok()) {
            return p.clamped();
        }
        // Migration: the theme file of earlier versions sat next to the StormSheet folder.
        let mut p = Self::default();
        if let Some(old) = dir.parent().map(|d| d.join("stormsheet-theme.txt")) {
            if let Ok(s) = std::fs::read_to_string(&old) {
                p.dark = s.trim() != "light";
                if p.save_to(dir).is_ok() {
                    let _ = std::fs::remove_file(old); // migrated; leftovers are harmless
                }
            }
        }
        p
    }

    /// Values a hand-edited file may have broken.
    fn clamped(mut self) -> Self {
        self.ui_scale = if self.ui_scale.is_finite() { self.ui_scale.clamp(0.7, 2.0) } else { 1.0 };
        self.wire_width = if self.wire_width.is_finite() { self.wire_width.clamp(0.5, 3.0) } else { 1.0 };
        self.recent_max = self.recent_max.clamp(1, 20);
        self.recent.truncate(self.recent_max);
        if !(self.speed.is_finite() && self.speed > 0.0) {
            self.speed = 1e-3;
        }
        if !(self.max_step.is_finite() && self.max_step >= 0.0) {
            self.max_step = 0.0;
        }
        self.ambient = if self.ambient.is_finite() { self.ambient.clamp(-40.0, 125.0) } else { 25.0 };
        self.dock_scope_h = if self.dock_scope_h.is_finite() { self.dock_scope_h.clamp(120.0, 2000.0) } else { 360.0 };
        self
    }

    pub fn save(&self) -> Result<(), String> {
        let dir = data_dir().ok_or("dossier de données introuvable")?;
        self.save_to(&dir)
    }

    fn save_to(&self, dir: &Path) -> Result<(), String> {
        let s = serde_json::to_string_pretty(self).map_err(|e| e.to_string())?;
        write_file(&dir.join("prefs.json"), &s).map_err(|e| format!("Préférences non enregistrées : {e}"))
    }

    /// Put `p` at the top of the recent files.
    pub fn push_recent(&mut self, p: &Path) {
        self.recent.retain(|x| x != p);
        self.recent.insert(0, p.to_path_buf());
        self.recent.truncate(self.recent_max);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("stormsheet_prefs_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d.join("StormSheet")
    }

    #[test]
    fn migrates_theme_file_and_roundtrips() {
        let dir = tmp("migrate");
        std::fs::create_dir_all(dir.parent().unwrap()).unwrap();
        std::fs::write(dir.parent().unwrap().join("stormsheet-theme.txt"), "light").unwrap();
        let p = Prefs::load_from(&dir);
        assert!(!p.dark);
        assert!(dir.join("prefs.json").exists() && !dir.parent().unwrap().join("stormsheet-theme.txt").exists());
        let mut q = p.clone();
        q.push_recent(Path::new("a.storm"));
        q.push_recent(Path::new("b.storm"));
        q.push_recent(Path::new("a.storm"));
        assert_eq!(q.recent, [PathBuf::from("a.storm"), PathBuf::from("b.storm")]);
        q.save_to(&dir).unwrap();
        assert_eq!(Prefs::load_from(&dir), q);
        // Garbage or partial files: defaults, never a panic.
        std::fs::write(dir.join("prefs.json"), "{\"ui_scale\": 99, \"speed\": -1, \"ambient\": 900}").unwrap();
        let r = Prefs::load_from(&dir);
        assert!(r.ui_scale == 2.0 && r.speed == 1e-3 && r.dark && r.ambient == 125.0);
        std::fs::write(dir.join("prefs.json"), "not json").unwrap();
        assert_eq!(Prefs::load_from(&dir), Prefs::default());
    }
}
