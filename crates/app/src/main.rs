#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")] // no console window in release
mod app;
mod file;
mod prefs;
mod editor;
mod icons;
mod erc;
mod overlay;
mod scope;
mod shots;
mod theme;

fn main() -> eframe::Result<()> {
    eframe::run_native(
        "StormSheet",
        eframe::NativeOptions::default(),
        Box::new(|_cc| {
            let mut app = app::App::new();
            // `stormsheet.exe file.storm` (double-click on a .storm file once associated).
            if let Some(path) = std::env::args_os().nth(1) {
                app.open_path(std::path::Path::new(&path));
            }
            Ok(Box::new(app))
        }),
    )
}
