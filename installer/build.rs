// Embeds assets/icon.ico in stormsheet-setup.exe; a no-op off Windows.
fn main() {
    println!("cargo:rerun-if-changed=setup.rc");
    println!("cargo:rerun-if-changed=../assets/icon.ico");
    embed_resource::compile("setup.rc", embed_resource::NONE).manifest_required().unwrap();
}
