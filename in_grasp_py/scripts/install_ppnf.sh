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
# Boost >= 1.89 has no Boost::system target any more (Boost.System is header-only since 1.69, and the
# Boost::boost the plugin also links covers it). Drop it from the plugin's link interface.
sed -i -E 's/(^|[[:space:]])Boost::system([[:space:]]|\))/\1\2/g' "$WORK/src/CMakeLists.txt"
if grep -q "Boost::system" "$WORK/src/CMakeLists.txt"; then
  echo "install_ppnf.sh: could not remove Boost::system from the plugin's CMakeLists.txt" >&2
  exit 1
fi
cmake -S "$WORK/src" -B "$WORK/build" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$CONDA_PREFIX" \
    -DCMAKE_PREFIX_PATH="$CONDA_PREFIX" \
    -DPPNF_BUILD_TESTS=OFF
cmake --build "$WORK/build"
cmake --install "$WORK/build"
