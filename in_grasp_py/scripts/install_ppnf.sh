#!/usr/bin/env bash
# Build and install pagmo_plugins_nonfree (the SNOPT7 plugin for pagmo) into the
# active conda env. It isn't on conda-forge. SNOPT itself is not needed here:
# the plugin loads libsnopt7_c at runtime from a path given by the caller.
#
#   conda activate ihm && bash scripts/install_ppnf.sh
set -euo pipefail

PPNF_REPO=https://github.com/esa/pagmo_plugins_nonfree
PPNF_REF=687a4536418ffb66e212f08dbaadeb06934846cf   # v0.27 + 7 (build-system and C++ fixes)

: "${CONDA_PREFIX:?activate the ihm env first}"
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

git clone -q "$PPNF_REPO" "$WORK/src"
git -C "$WORK/src" checkout -q "$PPNF_REF"
cmake -S "$WORK/src" -B "$WORK/build" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$CONDA_PREFIX" \
    -DCMAKE_PREFIX_PATH="$CONDA_PREFIX" \
    -DPPNF_BUILD_TESTS=OFF
cmake --build "$WORK/build"
cmake --install "$WORK/build"
