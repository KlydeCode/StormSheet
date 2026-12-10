#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")] // no console window in release
mod app;
mod file;
mod prefs;
#[cfg(test)]
mod icon_assets;
mod shots;

// The UI lives in its own crates; these names keep `crate::editor::…` etc. working in the shell.
use schematic::{editor, erc, overlay};
use ui_common::{icons, theme};

fn main() -> eframe::Result<()> {
    eframe::run_native(
        "StormSheet",
        eframe::NativeOptions {
            viewport: egui::ViewportBuilder::default().with_app_id("stormsheet").with_icon(eframe::icon_data::from_png_bytes(include_bytes!("../../../assets/icon.png")).expect("assets/icon.png")),
            ..Default::default()
        },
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
