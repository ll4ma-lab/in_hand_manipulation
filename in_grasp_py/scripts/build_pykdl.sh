#!/usr/bin/env bash
# Builds PyKDL (orocos python_orocos_kdl), which Bala's 2017 Python gait code (in_grasp.bala) uses, into
# the repo's uv env. It isn't on PyPI, and Ubuntu's python3-pykdl is built for the system Python only.
# The version matches Ubuntu's liborocos-kdl-dev (1.5.1), which it links against; python_orocos_kdl
# insists on an exact match. Its bundled pybind11 predates Python 3.11, so a current one is used.
#
#   uv sync && bash in_grasp_py/scripts/build_pykdl.sh
#
# The build tree is ~/.cache/in_grasp/pykdl-build (PYKDL_BUILD). Override the KDL version with KDL_REF,
# the target interpreter with PYTHON.
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
PYTHON=${PYTHON:-$HERE/../../.venv/bin/python}
[ -x "$PYTHON" ] || { echo "no uv env at $PYTHON: run uv sync first (or set PYTHON)" >&2; exit 1; }
KDL_REF=${KDL_REF:-v1.5.1}
PYBIND11_REF=${PYBIND11_REF:-v2.13.6}
BUILD=${PYKDL_BUILD:-$HOME/.cache/in_grasp/pykdl-build}

rm -rf "$BUILD"
git clone -q --depth 1 --branch "$KDL_REF" https://github.com/orocos/orocos_kinematics_dynamics "$BUILD/src" 2>/dev/null
SRC=$BUILD/src/python_orocos_kdl
rm -rf "$SRC/pybind11"
git clone -q --depth 1 --branch "$PYBIND11_REF" https://github.com/pybind/pybind11 "$SRC/pybind11" 2>/dev/null

# Same rule as the planner's build: never pick up a ROS install or an active conda env.
ignore=$(ls -d /opt/ros/* 2>/dev/null | paste -sd';' || true)
[ -n "${CONDA_PREFIX:-}" ] && ignore="${ignore:+$ignore;}$CONDA_PREFIX"
# A known CMake rather than whatever is on PATH (an old conda one, say); < 4 because this 2021
# CMakeLists asks for CMake 3.0 compatibility, which CMake 4 refuses.
CMAKE=(uvx --from "cmake>=3.24,<4" cmake)
# Its FindPythonLibs can't locate a uv-managed Python on its own: give it the interpreter's own paths.
PY_INC=$("$PYTHON" -c 'import sysconfig; print(sysconfig.get_paths()["include"])')
PY_LIB=$("$PYTHON" -c 'import sysconfig, os; print(os.path.join(sysconfig.get_config_var("LIBDIR"), sysconfig.get_config_var("LDLIBRARY")))')
"${CMAKE[@]}" -S "$SRC" -B "$BUILD/build" -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE="$PYTHON" -DPYTHON_INCLUDE_DIR="$PY_INC" -DPYTHON_LIBRARY="$PY_LIB" \
  -DCMAKE_IGNORE_PREFIX_PATH="$ignore" -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF \
  > "$BUILD/configure.log" 2>&1 || { tail -20 "$BUILD/configure.log"; exit 1; }
"${CMAKE[@]}" --build "$BUILD/build" -j"$(nproc)" > "$BUILD/build.log" 2>&1 || { grep -m5 -A5 error "$BUILD/build.log"; exit 1; }

SITE=$("$PYTHON" -c 'import sysconfig; print(sysconfig.get_paths()["platlib"])')
cp "$BUILD"/build/PyKDL*.so "$SITE/"
"$PYTHON" -c 'import PyKDL; print("PyKDL", PyKDL.__version__, "from", PyKDL.__file__)'
