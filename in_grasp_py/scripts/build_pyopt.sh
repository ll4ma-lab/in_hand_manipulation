#!/usr/bin/env bash
# Builds pyOpt, the optimizer Bala's Python gait servers use, with its SNOPT interface compiled from
# the SNOPT 7.5-1.4 source, his SNOPT build (grasp_gaits/python/SNOPT_summary.out), and installs it
# into the repo's uv env (.venv, or the interpreter in PYTHON). pyOpt comes from the madebr fork, whose
# changes since pyOpt 1.2.0 (eee7d9a) are Python 3 / NumPy / build only (MIGRATION.md M9 F3). Neither pyOpt's build nor any SNOPT
# source or binary is kept in this repo.
#
#   uv sync && bash in_grasp_py/scripts/build_pyopt.sh [pyOpt clone] [SNOPT source]
#
# Defaults: ~/pkgs/bala_deps/pyOpt, ~/pkgs/snopt7 (unpacked by build_snopt.sh). The build tree is
# ~/.cache/in_grasp/pyopt-build. As pyOpt's install instructions say, SNOPT's Fortran sources go
# into pyOpt/pySNOPT/source/: the files SNOPT's own makefile compiles.
set -euo pipefail

PYOPT=${1:-$HOME/pkgs/bala_deps/pyOpt}
SNOPT_SRC=${2:-$HOME/pkgs/snopt7}
BUILD=${PYOPT_BUILD:-$HOME/.cache/in_grasp/pyopt-build}
HERE=$(cd "$(dirname "$0")" && pwd)
PYTHON=${PYTHON:-$HERE/../../.venv/bin/python}
[ -x "$PYTHON" ] || { echo "no uv env at $PYTHON: run uv sync first (or set PYTHON)" >&2; exit 1; }

export FC=${FC:-gfortran}
export F77=$FC
export F90=$FC
export CC=${CC:-gcc}
# GCC >= 10 rejects Fortran 77 argument passing (SNOPT, pyOpt's other optimizers) without these;
# appended to numpy.distutils' own flags.
export FFLAGS="-fallow-argument-mismatch -std=legacy"
export NPY_DISTUTILS_APPEND_FLAGS=1
# numpy.distutils (pyOpt's build) doesn't work with setuptools' own distutils; Python 3.11 still has
# the stdlib one.
export SETUPTOOLS_USE_DISTUTILS=stdlib

rm -rf "$BUILD"
git clone -q "$PYOPT" "$BUILD"
git -C "$BUILD" log -1 --format="pyOpt %h %ad %s" --date=short

dest="$BUILD/pyOpt/pySNOPT/source"
n=0
for f in "$SNOPT_SRC"/src/*.f; do
  [ -e "${f%.f}.lo" ] || continue  # not part of SNOPT's own build (alternative LU variants, ...)
  cp "$f" "$dest/"
  n=$((n + 1))
done
grep -h "S N O P T" "$SNOPT_SRC"/src/sn03prnt.f | head -1 || true
echo "copied $n SNOPT sources into pyOpt/pySNOPT/source"

# Only pySNOPT is compiled (his code uses SNOPT only; others need swig etc.). The other optimizers
# are installed as Python packages without their extensions, which their __init__ files tolerate.
for d in "$BUILD"/pyOpt/py*/; do
  name=$(basename "$d")
  if [ "$name" = pySNOPT ] || [ ! -f "$d/setup.py" ]; then continue; fi
  cat > "$d/setup.py" <<EOF
def configuration(parent_package='', top_path=None):
    from numpy.distutils.misc_util import Configuration
    return Configuration('$name', parent_package, top_path)
EOF
done

# pyOpt 1.2.0's __init__ imported every optimizer subpackage it found (so pyOpt.SNOPT existed, which
# his code uses); the fork lists only the freely distributable ones. Restore SNOPT's import.
cat >> "$BUILD/pyOpt/__init__.py" <<'EOF'

# build_pyopt.sh: as pyOpt 1.2.0, which imported every optimizer subpackage it found.
from .pySNOPT import *
from .pySNOPT import __all__ as _snopt_all
__all__.extend(_snopt_all)
EOF

# NumPy >= 1.24's f2py maps Fortran character*8 arrays to dtype S8 arrays of shape (n,); pySNOPT
# builds them in the old layout (S1, shape (n, 8)), which now reaches SNOPT with wrong lengths
# ("Argument out of range: nNames = 8") and character scalars arrive truncated. Same contents, the
# layout NumPy 2 expects.
"$PYTHON" - "$BUILD/pyOpt/pySNOPT/pySNOPT.py" <<'EOF'
import sys
path = sys.argv[1]
s = open(path).read()
fixes = [
    ("cw = numpy.array(string,'c')", "cw = numpy.array([c.encode() for c in string], 'S8')"),
    ("cw = numpy.transpose(numpy.reshape(numpy.array(string),(lencw,8)))", "cw = numpy.array([b'        '] * lencw, 'S8')"),
    ("cu = numpy.array([\"        \"],'c')", "cu = numpy.array([b\"        \"], 'S8')"),
    ("Names = numpy.array([\"        \"],'c')", "Names = numpy.array([b\"        \"], 'S8')"),
    # character scalars: a str array reaches Fortran as its first character only, bytes whole
    ("start = numpy.array(self.options['Start'][1])", "start = numpy.array(self.options['Start'][1].encode())"),
    ("ProbNm = numpy.array(self.name)", "ProbNm = numpy.array(self.name.encode())"),
]
for old, new in fixes:
    assert s.count(old) == 1, old
    s = s.replace(old, new)
open(path, "w").write(s)
EOF

cd "$BUILD"
# numpy.distutils (pyOpt's build) needs setuptools in the env; a uv env has no pip of its own.
uv pip install --python "$PYTHON" -q setuptools
uv pip install --python "$PYTHON" --no-build-isolation --no-deps -v . 2>&1 | grep -E "WARNING: Building of optimizer|error|Successfully installed" || true
cd /
"$PYTHON" - <<'EOF'
import pyOpt
from pyOpt.pySNOPT import pySNOPT
print("pyOpt", getattr(pyOpt, "__version__", "?"), "from", pyOpt.__file__)
print("SNOPT extension:", pySNOPT.snopt.__file__)
EOF
