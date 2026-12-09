// Embeds assets/icon.ico (and the version info) in stormsheet.exe; a no-op off Windows.
fn main() {
    println!("cargo:rerun-if-changed=app.rc");
    println!("cargo:rerun-if-changed=../../assets/icon.ico");
    embed_resource::compile("app.rc", embed_resource::NONE).manifest_required().unwrap();
}
