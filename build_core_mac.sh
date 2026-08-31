#!/usr/bin/env bash
# Builds the two macOS (Apple Silicon) core packages - the bash sibling of
# build_core_packages.ps1 (core-ci arc, spec
# docs/superpowers/specs/2026-08-14-core-ci-design.md):
#
#   dist/core/mac/EdgyCore-<version>-cp311-macos-arm64.zip
#   dist/core/mac/EdgyCore-<version>-cp313-macos-arm64.zip
#
# Same pinned manifold tag, same zip layout, same re-expand-and-verify
# contract as the Windows script. Runs on the CI mac runner; nothing here
# needs (or may reference) the C4D SDK.
#
# Usage: build_core_mac.sh <python3.11> <python3.13>
set -euo pipefail

PY311="${1:?usage: build_core_mac.sh <python3.11> <python3.13>}"
PY313="${2:?usage: build_core_mac.sh <python3.11> <python3.13>}"
CPP_ROOT="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(dirname "$CPP_ROOT")"
DEPLOY_TARGET="11.0"   # first Apple Silicon macOS

VERSION=$(sed -n 's/^__version__ = "\([^"]*\)"/\1/p' "$CPP_ROOT/edgy_manual_host.py" | head -1)
[ -n "$VERSION" ] || { echo "could not read __version__ from edgy_manual_host.py"; exit 1; }

LICENSES="$CPP_ROOT/THIRD-PARTY-LICENSES.txt"
[ -f "$LICENSES" ] || { echo "missing $LICENSES"; exit 1; }

# GPL-3, the core's own licence since 2026-08-31 (the commercial EULA covers
# Cinema 4D only now). One copy in the repo, shared with the addon.
CORE_LICENSE="$CPP_ROOT/../blender/LICENSE"
[ -f "$CORE_LICENSE" ] || { echo "missing $CORE_LICENSE"; exit 1; }

# --- deps: shared mac dep block (c4d-mac arc) ------------------------------
source "$CPP_ROOT/build_mac_deps.sh"
ensure_mac_deps

OUT_DIR="$REPO_ROOT/dist/core/mac"
mkdir -p "$OUT_DIR"

build_one() {
    PYEXE="$1"
    TAG="cp$("$PYEXE" -c 'import sys; print("%d%d" % sys.version_info[:2])')"
    BUILD_DIR="$CPP_ROOT/build/core_standalone_mac_$TAG"
    cmake -S "$CPP_ROOT/core_standalone" -B "$BUILD_DIR" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_OSX_DEPLOYMENT_TARGET="$DEPLOY_TARGET" \
        -DPython_EXECUTABLE="$PYEXE" \
        -DEDGY_CORE_VERSION="$VERSION"
    cmake --build "$BUILD_DIR" --parallel
    SO=$(find "$BUILD_DIR" -name 'edgy_core_py*.so' -print -quit)
    [ -n "$SO" ] || { echo "no edgy_core_py .so under $BUILD_DIR"; exit 1; }

    STAGE=$(mktemp -d)
    cp "$SO" "$LICENSES" "$STAGE/"
    cp "$CORE_LICENSE" "$STAGE/LICENSE.txt"
    printf '%s' "$VERSION" > "$STAGE/VERSION.txt"
    ZIP="$OUT_DIR/EdgyCore-$VERSION-$TAG-macos-arm64.zip"
    rm -f "$ZIP"
    (cd "$STAGE" && zip -qj "$ZIP" ./*)

    # Trust nothing: re-expand and import the SHIPPED module.
    VERIFY=$(mktemp -d)
    unzip -q "$ZIP" -d "$VERIFY"
    GOT=$("$PYEXE" -c "import sys; sys.path.insert(0, '$VERIFY'); import edgy_core_py as m; print(m.__version__)")
    [ "$GOT" = "$VERSION" ] || { echo "$TAG package verification FAILED: shipped __version__ '$GOT' != '$VERSION'"; exit 1; }
    for f in THIRD-PARTY-LICENSES.txt VERSION.txt LICENSE.txt; do
        [ -f "$VERIFY/$f" ] || { echo "$TAG package missing $f"; exit 1; }
    done
    rm -rf "$STAGE" "$VERIFY"
    echo "packaged + verified: $ZIP"
}

build_one "$PY311"
build_one "$PY313"
echo "core packages (mac): OK ($VERSION)"
