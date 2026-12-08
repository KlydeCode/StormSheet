//! StormSheet installer for Windows, per user (no administrator rights):
//! copies the app to %LOCALAPPDATA%\Programs\StormSheet, adds Start menu and desktop shortcuts,
//! associates .storm files and registers an uninstaller in "Applications installées".
//! `stormsheet-setup.exe --uninstall` (the copy left as uninstall.exe) removes all of it; `--silent` skips the dialogs.
#![windows_subsystem = "windows"]

use rfd::{MessageButtons, MessageDialog, MessageDialogResult, MessageLevel};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::{env, fs};

const APP: &[u8] = include_bytes!("../../target/release/stormsheet.exe");
const VERSION: &str = env!("CARGO_PKG_VERSION");
const UNINSTALL_KEY: &str = r"HKCU\Software\Microsoft\Windows\CurrentVersion\Uninstall\StormSheet";
const NO_WINDOW: u32 = 0x0800_0000; // CREATE_NO_WINDOW

/// `--silent`: no dialog, every question answered yes except "launch now" (scripted installs).
fn silent() -> bool {
    env::args().any(|a| a == "--silent")
}

fn ask(text: &str) -> bool {
    if silent() {
        return !text.contains("Le lancer");
    }
    MessageDialog::new().set_title("StormSheet").set_description(text).set_level(MessageLevel::Info).set_buttons(MessageButtons::YesNo).show()
        == MessageDialogResult::Yes
}

fn tell(text: &str, level: MessageLevel) {
    if silent() {
        if matches!(level, MessageLevel::Error) {
            std::process::exit(1);
        }
        return;
    }
    MessageDialog::new().set_title("StormSheet").set_description(text).set_level(level).set_buttons(MessageButtons::Ok).show();
}

fn env_dir(var: &str) -> Result<PathBuf, String> {
    env::var_os(var).map(PathBuf::from).ok_or_else(|| format!("variable {var} absente"))
}

fn install_dir() -> Result<PathBuf, String> {
    Ok(env_dir("LOCALAPPDATA")?.join("Programs").join("StormSheet"))
}

fn shortcuts() -> Result<[PathBuf; 2], String> {
    let start = env_dir("APPDATA")?.join(r"Microsoft\Windows\Start Menu\Programs\StormSheet.lnk");
    let desktop = env_dir("USERPROFILE")?.join(r"Desktop\StormSheet.lnk");
    Ok([start, desktop])
}

fn run(cmd: &str, args: &[&str]) -> Result<(), String> {
    use std::os::windows::process::CommandExt;
    let st = Command::new(cmd).args(args).stdout(std::process::Stdio::null()).stderr(std::process::Stdio::null()).creation_flags(NO_WINDOW).status().map_err(|e| format!("{cmd} : {e}"))?;
    if st.success() { Ok(()) } else { Err(format!("{cmd} {} a échoué ({st})", args.first().unwrap_or(&""))) }
}

fn reg_set(key: &str, name: Option<&str>, value: &str) -> Result<(), String> {
    let mut a = vec!["add", key];
    match name {
        Some(n) => a.extend(["/v", n]),
        None => a.push("/ve"),
    }
    a.extend(["/d", value, "/f"]);
    run("reg", &a)
}

fn make_shortcut(lnk: &Path, target: &Path) -> Result<(), String> {
    // Paths go through environment variables, not the script text: no quoting issues.
    let script = "$s=(New-Object -ComObject WScript.Shell).CreateShortcut($env:SS_LNK);$s.TargetPath=$env:SS_TARGET;$s.WorkingDirectory=$env:SS_DIR;$s.Save()";
    use std::os::windows::process::CommandExt;
    let st = Command::new("powershell")
        .args(["-NoProfile", "-NonInteractive", "-Command", script])
        .env("SS_LNK", lnk)
        .env("SS_TARGET", target)
        .env("SS_DIR", target.parent().unwrap_or(target))
        .creation_flags(NO_WINDOW)
        .status()
        .map_err(|e| format!("powershell : {e}"))?;
    if st.success() { Ok(()) } else { Err(format!("raccourci {} non créé", lnk.display())) }
}

fn install() -> Result<PathBuf, String> {
    let dir = install_dir()?;
    fs::create_dir_all(&dir).map_err(|e| format!("création de {} : {e}", dir.display()))?;
    let exe = dir.join("StormSheet.exe");
    fs::write(&exe, APP).map_err(|e| format!("écriture de {} : {e}.\nFerme StormSheet s'il est ouvert, puis relance l'installation.", exe.display()))?;
    let me = env::current_exe().map_err(|e| e.to_string())?;
    let uninst = dir.join("uninstall.exe");
    if me != uninst {
        fs::copy(&me, &uninst).map_err(|e| format!("copie du désinstalleur : {e}"))?;
    }
    for lnk in shortcuts()? {
        make_shortcut(&lnk, &exe)?;
    }
    let (exe_s, uninst_s, dir_s) = (exe.to_string_lossy(), uninst.to_string_lossy(), dir.to_string_lossy());
    // .storm files open in StormSheet.
    reg_set(r"HKCU\Software\Classes\.storm", None, "StormSheet.Schema")?;
    reg_set(r"HKCU\Software\Classes\StormSheet.Schema", None, "Schéma StormSheet")?;
    reg_set(r"HKCU\Software\Classes\StormSheet.Schema\DefaultIcon", None, &format!("\"{exe_s}\",0"))?;
    reg_set(r"HKCU\Software\Classes\StormSheet.Schema\shell\open\command", None, &format!("\"{exe_s}\" \"%1\""))?;
    // "Applications installées" entry.
    let size_kb = ((APP.len() as u64 + fs::metadata(&uninst).map(|m| m.len()).unwrap_or(0)) / 1024).to_string();
    for (n, v) in [
        ("DisplayName", "StormSheet"),
        ("DisplayVersion", VERSION),
        ("Publisher", "KlydeCode"),
        ("DisplayIcon", &exe_s),
        ("InstallLocation", &dir_s),
        ("UninstallString", &format!("\"{uninst_s}\" --uninstall")),
    ] {
        reg_set(UNINSTALL_KEY, Some(n), v)?;
    }
    run("reg", &["add", UNINSTALL_KEY, "/v", "EstimatedSize", "/t", "REG_DWORD", "/d", &size_kb, "/f"])?;
    for n in ["NoModify", "NoRepair"] {
        run("reg", &["add", UNINSTALL_KEY, "/v", n, "/t", "REG_DWORD", "/d", "1", "/f"])?;
    }
    Ok(exe)
}

fn uninstall() -> Result<(), String> {
    let dir = install_dir()?;
    for lnk in shortcuts()? {
        let _ = fs::remove_file(lnk);
    }
    for key in [UNINSTALL_KEY, r"HKCU\Software\Classes\.storm", r"HKCU\Software\Classes\StormSheet.Schema"] {
        let _ = run("reg", &["delete", key, "/f"]);
    }
    fs::remove_file(dir.join("StormSheet.exe")).map_err(|e| format!("suppression de StormSheet.exe : {e}.\nFerme StormSheet puis recommence."))?;
    // uninstall.exe is running: a detached cmd deletes the folder once it has exited.
    // The user's preferences and schematics (%APPDATA%\StormSheet, documents) are kept.
    use std::os::windows::process::CommandExt;
    let _ = Command::new("cmd").args(["/C", "ping -n 3 127.0.0.1 >nul & rmdir /s /q"]).arg(&dir).creation_flags(NO_WINDOW).spawn();
    Ok(())
}

fn main() {
    if env::args().any(|a| a == "--uninstall") {
        if !ask("Désinstaller StormSheet ?\n\nTes schémas et tes préférences sont conservés.") {
            return;
        }
        match uninstall() {
            Ok(()) => tell("StormSheet a été désinstallé.", MessageLevel::Info),
            Err(e) => tell(&format!("La désinstallation a échoué : {e}"), MessageLevel::Error),
        }
        return;
    }
    let dir = install_dir().map(|d| d.display().to_string()).unwrap_or_default();
    if !ask(&format!("Installer StormSheet {VERSION} ?\n\nDossier : {dir}\nRaccourcis : menu Démarrer et Bureau\nLes fichiers .storm s'ouvriront avec StormSheet.")) {
        return;
    }
    match install() {
        Ok(exe) => {
            if ask(&format!("StormSheet {VERSION} est installé.\n\nLe lancer maintenant ?")) {
                let _ = Command::new(exe).spawn();
            }
        }
        Err(e) => tell(&format!("L'installation a échoué : {e}"), MessageLevel::Error),
    }
}
