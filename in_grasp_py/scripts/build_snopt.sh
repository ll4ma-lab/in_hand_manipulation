#!/usr/bin/env bash
# Builds SNOPT 7.5 from its (licensed) source distribution into a local prefix, outside this repo,
# with the conda env's compilers, so it links against the same libgfortran as IPOPT/MUMPS.
# SNOPT sources and binaries must never be committed here (MIGRATION.md M5).
#
#   conda activate ihm && bash in_grasp_py/scripts/build_snopt.sh [snopt7.zip] [prefix]
#
# Defaults: ~/Downloads/snopt7.zip, prefix ~/.local/opt/snopt7, source tree ~/pkgs/snopt7
# (SNOPT_SRC). The C interface (libsnopt7_c) is relinked against libsnopt7: as built by
# SNOPT's own makefiles it records no dependency on it and can't be loaded on its own.
set -euo pipefail

ZIP=${1:-$HOME/Downloads/snopt7.zip}
PREFIX=${2:-$HOME/.local/opt/snopt7}
SRC=${SNOPT_SRC:-$HOME/pkgs/snopt7}
: "${CONDA_PREFIX:?activate the ihm env first}"

export FC=$CONDA_PREFIX/bin/x86_64-conda-linux-gnu-gfortran
export F77=$FC
export CC=$CONDA_PREFIX/bin/x86_64-conda-linux-gnu-gcc
export CXX=$CONDA_PREFIX/bin/x86_64-conda-linux-gnu-g++
# GCC >= 10 rejects SNOPT's Fortran 77 argument passing without these.
export FFLAGS="-O2 -fallow-argument-mismatch -std=legacy"
export FCFLAGS="-O2 -fallow-argument-mismatch"
export CFLAGS="-O2"
export LDFLAGS="-Wl,-rpath,$CONDA_PREFIX/lib -L$CONDA_PREFIX/lib"

if [ ! -d "$SRC" ]; then
  tmp=$(mktemp -d)
  unzip -q "$ZIP" -d "$tmp"
  mkdir -p "$(dirname "$SRC")"
  mv "$tmp/snopt7" "$SRC"
  rmdir "$tmp"
fi

cd "$SRC"
./configure --prefix="$PREFIX" --with-c
make -j"$(nproc)"
make c
make install

"$FC" -shared -o "$PREFIX/lib/libsnopt7_c.so.0.0.0" -Wl,-soname,libsnopt7_c.so.0 \
  interfaces/src/.libs/snopt_wrapper.o interfaces/src/.libs/snopt_cwrap.o \
  -L"$PREFIX/lib" -lsnopt7 -Wl,-rpath,"$PREFIX/lib" -Wl,-rpath,"$CONDA_PREFIX/lib"

python - "$PREFIX/lib/libsnopt7_c.so" <<'EOF'
import ctypes, os, sys
lib = ctypes.CDLL(sys.argv[1], mode=os.RTLD_NOW)
print(f"{sys.argv[1]} loads;", "solveA:", hasattr(lib, "solveA"), " solveB:", hasattr(lib, "solveB"))
EOF
echo "Set IN_GRASP_SNOPT_LIB=$PREFIX/lib/libsnopt7_c.so"
