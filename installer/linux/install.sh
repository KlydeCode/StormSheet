#!/bin/sh
# StormSheet installer for Linux, per user (no root): copies the app to ~/.local/bin, adds the
# menu entry and icon, and associates .storm files. Run from the extracted archive.
#   ./install.sh               install (or update)
#   ./install.sh --uninstall   remove everything it installed (preferences are kept)
# PREFIX=/usr/local sudo -E ./install.sh   installs system-wide instead.
set -eu

PREFIX="${PREFIX:-$HOME/.local}"
DATA="${XDG_DATA_HOME:-$HOME/.local/share}"
[ "$PREFIX" = "$HOME/.local" ] || DATA="$PREFIX/share"
BIN="$PREFIX/bin/stormsheet"
DESKTOP="$DATA/applications/stormsheet.desktop"
ICON="$DATA/icons/hicolor/256x256/apps/stormsheet.png"
MIME="$DATA/mime/packages/stormsheet.xml"

refresh() {
    command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database -q "$DATA/applications" 2>/dev/null || true
    command -v update-mime-database >/dev/null 2>&1 && update-mime-database "$DATA/mime" 2>/dev/null || true
    command -v gtk-update-icon-cache >/dev/null 2>&1 && gtk-update-icon-cache -q -t "$DATA/icons/hicolor" 2>/dev/null || true
}

if [ "${1:-}" = "--uninstall" ]; then
    rm -f "$BIN" "$DESKTOP" "$ICON" "$MIME"
    refresh
    echo "StormSheet désinstallé."
    exit 0
fi

here="$(cd "$(dirname "$0")" && pwd)"
for f in stormsheet stormsheet.png stormsheet.desktop stormsheet-mime.xml; do
    [ -f "$here/$f" ] || { echo "Fichier manquant : $f (lancer install.sh depuis l'archive extraite)" >&2; exit 1; }
done

install -Dm755 "$here/stormsheet" "$BIN"
install -Dm644 "$here/stormsheet.png" "$ICON"
install -Dm644 "$here/stormsheet-mime.xml" "$MIME"
# Absolute Exec path: works even when ~/.local/bin is not in PATH.
mkdir -p "$(dirname "$DESKTOP")"
sed "s|^Exec=stormsheet|Exec=\"$BIN\"|" "$here/stormsheet.desktop" > "$DESKTOP"
chmod 644 "$DESKTOP"
command -v xdg-mime >/dev/null 2>&1 && [ "$PREFIX" = "$HOME/.local" ] && xdg-mime default stormsheet.desktop application/x-stormsheet 2>/dev/null || true
refresh

echo "StormSheet installé dans $BIN"
case ":$PATH:" in *":$PREFIX/bin:"*) ;; *) echo "Note : $PREFIX/bin n'est pas dans le PATH ; l'application reste accessible depuis le menu." ;; esac
echo "Désinstaller : ./install.sh --uninstall"
