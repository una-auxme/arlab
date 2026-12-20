#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

NOVNC_SOURCE="${ZIRBI_NOVNC_SOURCE:-/usr/share/novnc}"
EXPECTED_VERSION="1.6.0"

RUNTIME_DIR="$SCRIPT_DIR/.runtime"
NOVNC_DIR="$RUNTIME_DIR/novnc"
PATCH_DIR="$SCRIPT_DIR/novnc_patches"

echo "=== Preparing ZIRBI noVNC runtime ==="

if [ ! -f "$NOVNC_SOURCE/package.json" ]; then
    echo "ERROR: noVNC installation not found."
    echo "Expected location: $NOVNC_SOURCE"
    exit 1
fi

VERSION=$(python3 -c \
    'import json, sys; print(json.load(open(sys.argv[1]))["version"])' \
    "$NOVNC_SOURCE/package.json")

echo "Installed noVNC version: $VERSION"

if [ "$VERSION" != "$EXPECTED_VERSION" ]; then
    echo "ERROR: Unsupported noVNC version."
    echo "Expected version: $EXPECTED_VERSION"
    exit 1
fi

mkdir -p "$RUNTIME_DIR"

BUILD_DIR=$(mktemp -d "$RUNTIME_DIR/novnc-build.XXXXXX")

trap 'rm -rf -- "$BUILD_DIR"' EXIT

echo "=== Copying upstream noVNC files ==="

cp -a "$NOVNC_SOURCE/." "$BUILD_DIR/"

echo "=== Applying ZIRBI patches ==="

patch --batch --forward --fuzz=0 \
    -d "$BUILD_DIR" -p1 \
    < "$PATCH_DIR/ui.js.patch"

patch --batch --forward --fuzz=0 \
    -d "$BUILD_DIR" -p1 \
    < "$PATCH_DIR/vnc.html.patch"

cp "$PATCH_DIR/zirbi_connection_manager.js" \
    "$BUILD_DIR/app/"

if [ -f /usr/share/doc/novnc/copyright ]; then
    cp /usr/share/doc/novnc/copyright \
        "$BUILD_DIR/UPSTREAM-COPYRIGHT"
fi

if [ -e "$NOVNC_DIR" ] || [ -L "$NOVNC_DIR" ]; then
    PREVIOUS_DIR=$(mktemp -d "$RUNTIME_DIR/previous.XXXXXX")
    mv "$NOVNC_DIR" "$PREVIOUS_DIR/novnc"
    echo "Previous runtime preserved at: $PREVIOUS_DIR"
fi

mv "$BUILD_DIR" "$NOVNC_DIR"

echo "=== ZIRBI noVNC runtime successfully prepared ==="
echo "$NOVNC_DIR"
