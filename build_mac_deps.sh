#!/usr/bin/env bash
# Shared macOS dependency block (c4d-mac arc): builds the Manifold/Clipper2/TBB
# static archives into cpp/manifold/build_mac. Sourced by build_core_mac.sh and
# build_edgy_mac.sh - the pin stays in ONE mac-side place.
# Requires: CPP_ROOT and DEPLOY_TARGET set by the sourcing script.
MANIFOLD_DIR="$CPP_ROOT/manifold"
# The float-determinism flag has ONE source (cpp/edgy_float_flags.txt; the
# CMake target reads the same file): clang contracts fp expressions by default
# on arm64, research/07's one known float landmine, so every TU of this stack -
# the dependency tree, the C4D plugin, the module, the RNG self-test - passes
# it. Exported for the sourcing scripts.
EDGY_FP_FLAGS="$(tr -d '\r\n' < "$CPP_ROOT/edgy_float_flags.txt")"
BUILD_MAC="$MANIFOLD_DIR/build_mac"
manifold_lib() { find "$BUILD_MAC" -name 'libmanifold.a' -print -quit 2>/dev/null; }
ensure_mac_deps() {
    local pinned_tag
    pinned_tag=$(tr -d '[:space:]' < "$MANIFOLD_DIR/PINNED_TAG.txt" 2>/dev/null || true)
    if [ ! -d "$MANIFOLD_DIR/.git" ]; then
        [ -n "$pinned_tag" ] || pinned_tag="v3.5.2"
        git clone --depth 1 --branch "$pinned_tag" https://github.com/elalish/manifold "$MANIFOLD_DIR"
    fi
    if [ -z "$(manifold_lib)" ]; then
        cmake -S "$MANIFOLD_DIR" -B "$BUILD_MAC" \
            -DCMAKE_BUILD_TYPE=Release \
            -DCMAKE_OSX_DEPLOYMENT_TARGET="$DEPLOY_TARGET" \
            -DCMAKE_CXX_FLAGS="$EDGY_FP_FLAGS" \
            -DMANIFOLD_TEST=OFF -DMANIFOLD_PYBIND=OFF -DMANIFOLD_PAR=ON \
            -DMANIFOLD_USE_BUILTIN_TBB=ON \
            -DMANIFOLD_CROSS_SECTION=ON -DBUILD_SHARED_LIBS=OFF
        cmake --build "$BUILD_MAC" --parallel
    fi
    [ -n "$(manifold_lib)" ] || { echo "manifold build produced no libmanifold.a anywhere under $BUILD_MAC"; find "$BUILD_MAC" -name 'lib*.a' -maxdepth 4; exit 1; }
    echo "manifold: $(manifold_lib)"
}
