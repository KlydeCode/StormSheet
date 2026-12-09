//! Schematic editor: canvas, symbols, part chooser and inspector (`editor`), live current/voltage
//! overlay (`overlay`), electrical rules check (`erc`), and the built-in examples.
pub mod editor;
pub mod erc;
pub mod examples;
pub mod overlay;

use ui_common::{icons, theme};
