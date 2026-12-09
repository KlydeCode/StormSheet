//! Where StormSheet keeps its data (preferences, autosave, imported models) and how it writes them.
use std::path::{Path, PathBuf};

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
