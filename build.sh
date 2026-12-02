#!/usr/bin/env bash
# Build the Sheet Metal Tools plugin package: the Wasm component, the package folder, and the
# distributable .zip (without its tests/).
set -euo pipefail

cd "$(dirname "$0")"

RUSTUP_TOOLCHAIN=${RUSTUP_TOOLCHAIN:-1.99.1}
WASM_TOOLS=${WASM_TOOLS:-/tmp/opencode-w/wasm-tools-1.263.0-aarch64-linux/wasm-tools}
TARGET=sheet-metal-tools-src/target/wasm32-unknown-unknown/release/sheet_metal_tools_src.wasm

echo "building the component..."
(cd sheet-metal-tools-src && cargo +${RUSTUP_TOOLCHAIN} build --release --target wasm32-unknown-unknown)
"$WASM_TOOLS" component new "$TARGET" -o sheet-metal-tools/sheet-metal-tools.wasm

echo "zipping the package (tests left out)..."
rm -f sheet-metal-tools.zip
python3 - "$PWD/sheet-metal-tools.zip" <<'PY'
import os, sys, zipfile
out = sys.argv[1]
pkg = "sheet-metal-tools"
with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
    z.write(os.path.join(pkg, "plugin.json"), "plugin.json")
    z.write(os.path.join(pkg, "sheet-metal-tools.wasm"), "sheet-metal-tools.wasm")
    for root, _, files in os.walk(os.path.join(pkg, "icons")):
        for f in files:
            full = os.path.join(root, f)
            z.write(full, os.path.relpath(full, pkg))
PY

echo "done: sheet-metal-tools.zip"
