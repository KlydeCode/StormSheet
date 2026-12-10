#!/bin/sh
# Builds StormSheet for Linux and packages it in dist/:
#   StormSheet-<version>-linux-<arch>.tar.gz   binary + install.sh (per-user install, no root)
#   StormSheet-<version>-<arch>.AppImage       single portable file (with --appimage)
# Usage: installer/linux/build.sh [--arch x86_64|aarch64|all] [--appimage]
# aarch64 is cross-compiled from x86_64: needs `rustup target add aarch64-unknown-linux-gnu` and a linker,
# either cargo-zigbuild (with zig) or aarch64-linux-gnu-gcc (Arch: pacman -S aarch64-linux-gnu-gcc).
set -eu

root="$(cd "$(dirname "$0")/../.." && pwd)"
here="$root/installer/linux"
cd "$root"

archs="$(uname -m)"
appimage=0
while [ $# -gt 0 ]; do
    case "$1" in
        --arch) archs="$2"; shift ;;
        --appimage) appimage=1 ;;
        -h|--help) sed -n '2,7p' "$0"; exit 0 ;;
        *) echo "option inconnue : $1" >&2; exit 2 ;;
    esac
    shift
done
[ "$archs" = all ] && archs="x86_64 aarch64"

version="$(sed -n 's/^version = "\(.*\)"/\1/p' crates/app/Cargo.toml | head -n1)"
mkdir -p dist

build() { # arch -> path of the release binary
    arch="$1"
    target="$arch-unknown-linux-gnu"
    if [ "$arch" = "$(uname -m)" ]; then
        cargo build --release --locked -p stormsheet --target "$target" >&2
    else
        rustup target list --installed 2>/dev/null | grep -qx "$target" || rustup target add "$target" >&2
        if command -v cargo-zigbuild >/dev/null 2>&1; then
            cargo zigbuild --release --locked -p stormsheet --target "$target" >&2
        elif command -v "$arch-linux-gnu-gcc" >/dev/null 2>&1; then
            var="CARGO_TARGET_$(echo "$target" | tr 'a-z-' 'A-Z_')_LINKER"
            env "$var=$arch-linux-gnu-gcc" "CC_$(echo "$target" | tr '-' '_')=$arch-linux-gnu-gcc" \
                cargo build --release --locked -p stormsheet --target "$target" >&2
        else
            echo "Pas d'éditeur de liens pour $arch : installer cargo-zigbuild + zig, ou $arch-linux-gnu-gcc." >&2
            exit 1
        fi
    fi
    echo "target/$target/release/stormsheet"
}

appimagetool() { # path to appimagetool, downloaded once into target/tools
    tool="$root/target/tools/appimagetool-$(uname -m).AppImage"
    if [ ! -x "$tool" ]; then
        mkdir -p "$(dirname "$tool")"
        curl -fL -o "$tool.part" "https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-$(uname -m).AppImage" >&2
        chmod +x "$tool.part" && mv "$tool.part" "$tool"
    fi
    echo "$tool"
}

for arch in $archs; do
    case "$arch" in x86_64|aarch64) ;; *) echo "architecture non prise en charge : $arch" >&2; exit 2 ;; esac
    bin="$(build "$arch")"

    # Archive + installer
    name="StormSheet-$version-linux-$arch"
    stage="$root/target/linux-pkg/$name"
    rm -rf "$stage" && mkdir -p "$stage"
    install -m755 "$bin" "$stage/stormsheet"
    install -m644 assets/icon.png "$stage/stormsheet.png"
    install -m644 "$here/stormsheet.desktop" "$here/stormsheet-mime.xml" "$stage/"
    install -m755 "$here/install.sh" "$stage/install.sh"
    tar -C "$(dirname "$stage")" -czf "dist/$name.tar.gz" "$name"
    echo "dist/$name.tar.gz"

    # AppImage
    if [ "$appimage" = 1 ]; then
        appdir="$root/target/linux-pkg/StormSheet-$arch.AppDir"
        rm -rf "$appdir" && mkdir -p "$appdir/usr/bin"
        install -m755 "$bin" "$appdir/usr/bin/stormsheet"
        install -m644 "$here/stormsheet.desktop" "$appdir/stormsheet.desktop"
        install -m644 assets/icon.png "$appdir/stormsheet.png"
        install -Dm644 assets/icon.png "$appdir/usr/share/icons/hicolor/256x256/apps/stormsheet.png"
        install -Dm644 "$here/stormsheet-mime.xml" "$appdir/usr/share/mime/packages/stormsheet.xml"
        printf '#!/bin/sh\nexec "$(dirname "$(readlink -f "$0")")/usr/bin/stormsheet" "$@"\n' > "$appdir/AppRun"
        chmod 755 "$appdir/AppRun"
        out="dist/StormSheet-$version-$arch.AppImage"
        ARCH="$arch" APPIMAGE_EXTRACT_AND_RUN=1 "$(appimagetool)" --no-appstream "$appdir" "$out" >&2
        echo "$out"
    fi
done
