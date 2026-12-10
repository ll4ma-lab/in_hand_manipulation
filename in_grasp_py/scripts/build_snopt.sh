#!/usr/bin/env bash
# Builds SNOPT 7.5 from its (licensed) source distribution into a local prefix, outside this repo,
# with the system compilers (gcc/gfortran), so it links against the same libgfortran as Ubuntu's IPOPT/MUMPS.
# SNOPT sources and binaries must never be committed here (MIGRATION.md M5).
#
#   bash in_grasp_py/scripts/build_snopt.sh [snopt7.zip] [prefix]
#
# Defaults: ~/Downloads/snopt7.zip, prefix ~/.local/opt/snopt7, source tree ~/pkgs/snopt7
# (SNOPT_SRC). The C interface (libsnopt7_c) is relinked against libsnopt7: as built by
# SNOPT's own makefiles it records no dependency on it and can't be loaded on its own.
#
# pagmo_plugins_nonfree needs a different C API (snProblem_76 + solveA) than SNOPT 7.5's own
# interface. When the plugin has been built (by `uv sync`, into in_grasp_py/_skbuild/*/deps), the script
# also builds cpp/snopt_shim/snopt7_c_ppnf.c
# into libsnopt7_c_ppnf.so: that is the library to give the planner (IN_GRASP_SNOPT_LIB).
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)

ZIP=${1:-$HOME/Downloads/snopt7.zip}
PREFIX=${2:-$HOME/.local/opt/snopt7}
SRC=${SNOPT_SRC:-$HOME/pkgs/snopt7}
# pagmo_plugins_nonfree's headers: from the deps `uv sync` built, unless PPNF_PREFIX says otherwise.
PPNF_PREFIX=${PPNF_PREFIX:-$(ls -d "$HERE"/../_skbuild/*/deps 2>/dev/null | head -1)}

export FC=${FC:-gfortran}
export F77=$FC
export CC=${CC:-gcc}
export CXX=${CXX:-g++}
# GCC >= 10 rejects SNOPT's Fortran 77 argument passing without these.
export FFLAGS="-O2 -fallow-argument-mismatch -std=legacy"
export FCFLAGS="-O2 -fallow-argument-mismatch"
export CFLAGS="-O2"

if [ ! -d "$SRC" ]; then
  tmp=$(mktemp -d)
  unzip -q "$ZIP" -d "$tmp"
  mkdir -p "$(dirname "$SRC")"
  mv "$tmp/snopt7" "$SRC"
  rmdir "$tmp"
fi

cd "$SRC"
# Never reuse objects from an earlier build (e.g. one made with conda's compilers).
make distclean > /dev/null 2>&1 || true
./configure --prefix="$PREFIX" --with-c
make -j"$(nproc)"
make c
make install

"$FC" -shared -o "$PREFIX/lib/libsnopt7_c.so.0.0.0" -Wl,-soname,libsnopt7_c.so.0 \
  interfaces/src/.libs/snopt_wrapper.o interfaces/src/.libs/snopt_cwrap.o \
  -L"$PREFIX/lib" -lsnopt7 -Wl,-rpath,"$PREFIX/lib"

if [ -z "$PPNF_PREFIX" ] || [ ! -f "$PPNF_PREFIX/include/pagmo_plugins_nonfree/bogus_libs/snopt7_c_lib/snopt7_c.h" ]; then
  echo "pagmo_plugins_nonfree not built yet (run uv sync first, or set PPNF_PREFIX): skipped libsnopt7_c_ppnf.so"
  exit 0
fi
"$CC" -O2 -fPIC -shared -o "$PREFIX/lib/libsnopt7_c_ppnf.so" "$HERE/../cpp/snopt_shim/snopt7_c_ppnf.c" \
  interfaces/src/.libs/snopt_wrapper.o -I"$PPNF_PREFIX/include" \
  -L"$PREFIX/lib" -lsnopt7 -lgfortran -Wl,-rpath,"$PREFIX/lib"

python3 - "$PREFIX/lib/libsnopt7_c_ppnf.so" <<'EOF'
import ctypes, os, sys
lib = ctypes.CDLL(sys.argv[1], mode=os.RTLD_NOW)
missing = [f for f in ("snInit", "setIntParameter", "setRealParameter", "solveA", "deleteSNOPT") if not hasattr(lib, f)]
print(f"{sys.argv[1]} loads; missing: {missing or 'none'}")
EOF
echo "Set IN_GRASP_SNOPT_LIB=$PREFIX/lib/libsnopt7_c_ppnf.so"
