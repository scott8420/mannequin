#!/usr/bin/env bash
# Mannequin uninstall.
#
#   ./uninstall.sh                 remove from ~/.local
#   ./uninstall.sh --system        remove from /usr/local (sudo)
#   ./uninstall.sh --prefix DIR    remove from DIR
#
# Removes exactly the paths in share/mannequin/install-manifest.txt, and only those
# inside the prefix. The ./build folder is left alone.
set -euo pipefail

APP=mannequin
PREFIX="$HOME/.local"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --system) PREFIX=/usr/local ;;
        --prefix) shift; PREFIX="${1:?--prefix needs a directory}" ;;
        -h|--help) sed -n '2,9p' "$0"; exit 0 ;;
        *) echo "uninstall.sh: unknown option: $1" >&2; exit 2 ;;
    esac
    shift
done

PREFIX="$(realpath -m "$PREFIX")"
MANIFEST="$PREFIX/share/$APP/install-manifest.txt"
if [[ ! -f "$MANIFEST" ]]; then
    echo "uninstall.sh: no manifest at $MANIFEST -- nothing installed there?" >&2
    exit 1
fi

SUDO=()
[[ -w "$PREFIX" ]] || SUDO=(sudo)

removed=0
while IFS= read -r p; do
    [[ -z "$p" ]] && continue
    real="$(realpath -m "$p")"
    case "$real" in
        "$PREFIX"/*) ;;
        *) echo "  skip (outside prefix): $p"; continue ;;
    esac
    if [[ -e "$real" || -L "$real" ]]; then
        "${SUDO[@]}" rm -f -- "$real"
        echo "  removed $real"
        removed=$((removed + 1))
    fi
done < "$MANIFEST"
"${SUDO[@]}" rmdir --ignore-fail-on-non-empty "$PREFIX/share/$APP" 2>/dev/null || true

ICONDIR="$PREFIX/share/icons/hicolor"
APPDIR="$PREFIX/share/applications"
if [[ -d "$ICONDIR" ]]; then
    if command -v gtk4-update-icon-cache >/dev/null; then
        "${SUDO[@]}" gtk4-update-icon-cache -q -t -f "$ICONDIR" || true
    elif command -v gtk-update-icon-cache >/dev/null; then
        "${SUDO[@]}" gtk-update-icon-cache -q -t -f "$ICONDIR" || true
    fi
fi
command -v update-desktop-database >/dev/null && [[ -d "$APPDIR" ]] && "${SUDO[@]}" update-desktop-database -q "$APPDIR" || true

echo "Uninstalled Mannequin from $PREFIX ($removed files)."
