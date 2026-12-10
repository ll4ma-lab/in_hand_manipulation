# in_grasp_py

A ROS-free Python 3 interface to Balakumar Sundaralingam's relaxed-rigidity in-grasp manipulation planner (`../in_grasp_manipulation`), with a live viser demo and a rerun of his benchmark. His C++ method sources are compiled unmodified; with SNOPT, the benchmark reproduces his published results.

It also runs his ICRA 2018 finger-gaiting code as it was (Python 2 → 3, no ROS): his gait loop with his 2017 C++ servers, see [Bala's gait loop](#balas-gait-loop).

[../MIGRATION.md](../MIGRATION.md) has the roadmap, the architecture, the findings and the decision log.

## Quickstart

The repo is a [uv](https://docs.astral.sh/uv/) project (`../pyproject.toml`); the C++ libraries come from the system. On Ubuntu 22.04, from the `in_hand_manipulation` checkout:

```bash
sudo apt install build-essential gfortran libeigen3-dev libboost-all-dev libtbb-dev \
  liborocos-kdl-dev liburdfdom-dev libmumps-seq-dev liblapack-dev \
  libfcl-dev liboctomap-dev libpcl-dev libopenmpi-dev   # last line: finger gaiting, Bala's 2017 servers
uv sync                  # builds the C++ planner; the first run also builds IPOPT, pagmo2 and the SNOPT plugin (~2 min)
uv run in-grasp-demo     # http://localhost:8090
uv run pytest            # 157 tests
```

The first `uv sync` downloads three pinned dependencies Ubuntu doesn't package (or packages too old) and builds them into the CMake build directory (`_skbuild/`), see `cmake/deps.cmake`: IPOPT 3.14.19 (Ubuntu has 3.11; pagmo and the planner's time limit need 3.14), pagmo2 2.20.0 and `pagmo_plugins_nonfree` (the SNOPT plugin). Their shared libraries are installed next to the extension modules. Later `uv sync` runs reuse them, and rebuild the planner when its C++ sources change. The build ignores an active conda env and `/opt/ros`, so neither can mix other copies of these libraries in.

The planner runs with SNOPT, the solver Bala used, when SNOPT is built ([SNOPT](#snopt)), and with IPOPT otherwise. Tests that need SNOPT, pyOpt, PyKDL or the YCB meshes skip without them.

`uv sync` removes packages it didn't install, which includes pyOpt and its build's setuptools ([SNOPT](#snopt), step 3). Use `uv sync --inexact` once they are installed; `uv run` never removes them.

If a broken pytest plugin elsewhere on the machine gets in the way (a `dash` one in `~/.local` did), `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run pytest` skips plugin autoloading.

## Live planner demo

```bash
uv run in-grasp-demo            # same as: uv run python -m in_grasp.viz
```

- Drag the gizmo to move the desired object pose (in the palm frame). The planner runs when you let go, and the hand and object animate along the plan. Tick **Live** to also replan during the drag.
- **Goal** picks one of the 100 benchmark goals (grasp, contact fingers, initial and desired pose). **Reset goal pose** puts the gizmo back on the benchmark goal.
- **Planner** sets the method variant, the weight preset, which fingers are planned (the thumb always is), T and warm start. **Weights** and **Solver** (SNOPT when built with it and its library is found, else IPOPT; time limit) are collapsed below the status line.
- **Result** shows the object's error to the goal before → after, the constraint violation, the solve time and the solver status.
- Replans take 0.04–0.15 s with IPOPT and about 0.01 s with SNOPT. When the goal and T are unchanged, the previous plan seeds the next solve; otherwise the benchmark's two-stage solve runs.

Options: `--variant {rr_const,rr_cost,ik_rigid,point_contact}`, `--goal ROW`, `--host`, `--port`, `--replay` for the [replay viewer](#replay-viewer) and `--gait` for the [finger-gaiting viewer](#finger-gaiting-viewer).

## Planning from Python

```python
from in_grasp import PRESETS, Planner, Request, SolverOptions, plan_two_stage
from in_grasp.data import load_goal_poses
from in_grasp.kinematics import pose_error

planner = Planner()                     # variant="rr_const" (the server's method), "rr_cost", ...
goal = load_goal_poses()[0]             # benchmark goal: grasp, fingers, initial + desired object pose
req = Request.from_goal(goal, weights=PRESETS["rr"], T=10)
first, res = plan_two_stage(planner, req)   # the benchmark's T=1 solve, then T=10 seeded from it

res.joint_traj          # (11, 16) joint angles, row 0 = the grasp
res.obj_traj            # (11, 4, 4) object poses in palm_link
res.feasible, res.converged, res.status_text, res.solve_time
pose_error(res.final_object_pose, req.desired_object_pose)   # (m, rad)

planner.plan(req, SolverOptions(solver="snopt"))             # one solve, with SNOPT
```

- Poses are 4×4 transforms in `palm_link`. Joints are ordered index, middle, ring, thumb × joints 0..3.
- `Request` mirrors the original ROS service. `weights` is `[wo, wr, wd, wi, vel_limit]` (presets `rr`, `rpo`, `rp`, `pc`, `ik`), and `fingers` must include the thumb (3), the only supported rigid finger. Seed with `final_joints` (linear interpolation) or `initial_jtraj` (a previous `(T+1, 16)` plan). Bad requests raise `ValueError`.
- `SolverOptions` selects `snopt` (the default when its library is found) or `ipopt`, a `time_limit`, and extra solver options (`integer_options` / `numeric_options`). `shift_inequalities` (MIGRATION.md M2, M5) defaults to what each solver and variant needs.
- Solves are serialized process-wide (one lock) and release the GIL, so a GUI thread keeps running while a plan is computed.
- With IPOPT, `rr_cost` often ends with a non-success `solver_status` while still returning a feasible, accurate plan. Judge it by `feasible` and the pose error.

## Benchmark

`in_grasp.bench` reruns Bala's benchmark (`in_grasp_manipulation/scripts/generate_in_grasp.py`): the 100 goals of `relaxed-rigidity.csv`, with the two-stage solve, for each method. It writes the columns of his results file `in_grasp_manipulation/scripts/in_grasp_bih` and compares against it.

```bash
uv run in-grasp-bench --solver snopt --out snopt.csv    # all 5 methods (~2.5 min)
uv run in-grasp-bench --solver ipopt --out ipopt.csv    # IPOPT (~15 min)
uv run in-grasp-bench --methods relaxed-rigidity --rows 0 1 2
uv run in-grasp-bench --compare snopt.csv               # markdown table vs in_grasp_bih
```

| Method | Variant | Weights preset |
|---|---|---|
| relaxed-rigidity | `rr_cost` | `rr` |
| relaxed-position-orientation | `rr_cost` | `rpo` |
| relaxed-position | `rr_cost` | `rp` |
| ik-rigid | `ik_rigid` | `ik` |
| point-contact | `point_contact` | `pc` |

`P_err` is the final object position error (m). `O_err` is the benchmark's quaternion distance (`metrics.py`), not an angle.

The results from 2026-11-03 are in `results/`. With SNOPT, all five methods match Bala's within the agreed tolerance, and the relaxed-rigidity method matches goal for goal. With IPOPT, the three relaxed methods match on the medians, and the two baselines come out worse.

## SNOPT

SNOPT is licensed: its source and binaries stay outside this repo. The pieces:

1. **The pagmo plugin**, `pagmo_plugins_nonfree`. `uv sync` builds it (`cmake/deps.cmake`); it loads SNOPT at run time, so building it needs no license. `-DIN_GRASP_WITH_SNOPT_PLUGIN=OFF` leaves it out.
2. **SNOPT itself.** `scripts/build_snopt.sh` builds the distribution zip (SNOPT 7.5-1.4, `~/Downloads/snopt7.zip`) into `~/.local/opt/snopt7` with the system's gcc/gfortran. It also builds `libsnopt7_c_ppnf.so` from `cpp/snopt_shim/`, with the plugin's header from `_skbuild/` (so run `uv sync` first). SNOPT 7.5's own C interface doesn't match the one the plugin loads, so this small shim provides it.
   ```bash
   uv sync && bash in_grasp_py/scripts/build_snopt.sh   # [snopt7.zip] [prefix]
   ```

3. **pyOpt and PyKDL, for Bala's Python gait code** (MIGRATION.md M9). Neither is on PyPI. `scripts/build_pyopt.sh` builds pyOpt (the Python 3 port of pyOpt 1.2.0, cloned to `~/pkgs/bala_deps/pyOpt`) with its SNOPT interface compiled from the same SNOPT source; `scripts/build_pykdl.sh` builds orocos' PyKDL 1.5.1 against Ubuntu's KDL. Both install into the repo's `.venv`:
   ```bash
   bash in_grasp_py/scripts/build_pyopt.sh   # [pyOpt clone] [SNOPT source]
   bash in_grasp_py/scripts/build_pykdl.sh
   ```

CMake prints `SNOPT support ON` when the plugin is built. `SolverOptions(solver="snopt")`, the demo's Solver folder and `in-grasp-bench --solver snopt` find the library at `~/.local/opt/snopt7/lib/libsnopt7_c_ppnf.so`, or wherever `IN_GRASP_SNOPT_LIB` points. Without the plugin, everything runs with IPOPT, and the SNOPT tests are skipped.

## Replay viewer

```bash
uv run in-grasp-demo --replay   # options: --method {relaxed-rigidity,relaxed-position,relaxed-position-orientation,trinkle}
```

This steps through Bala's stored benchmark trajectories, which came from his older offline Python planner. It shows the Allegro hand, the object following the thumb, a translucent ghost at the desired pose, and the object's path. It's pure Python and doesn't use the C++ planner. Object meshes are placed with fitted per-grasp poses (`object_placements.json`, from `python -m in_grasp.fit_objects`: contacting fingertips on the surface, no hand penetration). The "Object alignment" folder shows and adjusts the placement.

Object meshes come from YCB `google_16k`. The default location is a `gepetto_solvers` checkout next to this repo (`../gepetto_solvers`); set `IN_GRASP_YCB_ROOT` to point elsewhere. If a mesh is missing, only the object's axes are shown.

## Finger-gaiting viewer

```bash
uv run in-grasp-demo --gait     # option: --run banana_0
```

This plays Bala's recorded regrasp runs (ICRA 2018; `grasp_gaits/python/svd_r_*.p`, the 20 whose YCB meshes are available). Each finger relocates in turn toward its target contact (green markers, fixed on the object), then the object makes an in-grasp move, until every fingertip (orange) is within 1 cm of its target. The Result folder lists his per-iteration errors.

The Plan folder's **Plan this run** runs his gait loop from the same start with the chosen servers. The default is his final C++ relocation and gait_traj servers. The plan runs in a separate process and plays like a recorded run; **Show** switches between his run and the plan. His Python servers and his C++ sd/dpt servers fail as committed; **Shell fixes** turns on the documented toggles that get them further.

## Bala's gait loop

`in_grasp.bala` holds his Python gait code on Python 3, as committed plus marked patches (`src/in_grasp/bala/PROVENANCE.md`). `in_grasp.bala.ros` is an in-process stand-in for ROS. `in_grasp.gait2017` holds his 2017 C++ gait servers: his problem files compiled unmodified against his vendored 2017 stack (`cpp/third_party/bala2017/README.md`), with their ROS shells ported. `in_grasp.bala_gait` runs his loop (`get_gait_plan`) with any of his servers:

```python
from in_grasp.bala_gait import plan_his_run
run = plan_his_run("banana", 0, relocation="cpp", in_grasp="cpp_gait_traj",
                   relocation_options={"seed": 0}, in_grasp_options={"seed": 0})
run.converged, run.iterations, run.final_errors
```

His C++ servers need PCL (`libpcl-dev`) and SNOPT ([SNOPT](#snopt)). His Python code needs PyKDL, and his Python servers pyOpt (`scripts/build_pykdl.sh`, `scripts/build_pyopt.sh`). Two runners compare the port with his recorded runs:

```bash
uv run python -m in_grasp.bala_gait_bench --seeds 0 1 2 3 4 --out results/gait.csv   # his loop on his 20 starts
uv run python -m in_grasp.bala_provenance --seeds 20 --out results/relocation.csv   # step by step
```

MIGRATION.md M9 has the findings. His recorded relocations came from his final C++ relocation server. With his C++ relocation and gait_traj servers, his loop converges on as many starts as his runs did.

## C++ core

Bala's method sources (`../in_grasp_manipulation/src/problems/*.cpp`) are compiled unmodified, without ROS:
- `cpp/third_party/ll4ma/` holds ROS-stripped copies of the few lab files they need (see its README).
- `cpp/planner.{hpp,cpp}` is a port of the ROS service handler.
- `cpp/bindings.cpp` is the pybind11 module.

Each method variant (`rr_const`, `rr_cost`, and the benchmark baselines `ik_rigid`, `point_contact`) gets its own library and extension module. `uv sync` is the normal way to build; the CMake build in `_skbuild/` is reused, so after editing C++ only changed files recompile on the next `uv sync` (or `uv run`). A standalone CMake build also runs the C++ smoke tests. It needs CMake ≥ 3.24 (Ubuntu 22.04 has 3.22, so this takes one from PyPI) and builds its own copy of the dependencies on the first configure:

```bash
cd in_grasp_py
cm() { uvx --from "cmake>=3.24" --with ninja "$@"; }   # CMake and Ninja from PyPI
cm cmake -S . -B build -G Ninja
cm cmake --build build
cm ctest --test-dir build --output-on-failure    # smoke tests, "no ROS headers" check
build/in_grasp_smoke_rr_const [urdf] [ipopt|snopt] [libsnopt7_c_ppnf.so]
```

With `IN_GRASP_SNOPT_LIB` set when CMake configures, ctest also runs the smoke tests with SNOPT.

## Layout

| Path | Contents |
|---|---|
| `src/in_grasp/planner.py` | the planner API: `Planner`, `Request`, `SolverOptions`, `Result`, `PRESETS`, `plan_two_stage` |
| `src/in_grasp/viz/` | `live.py` (the demo), `replay.py` (the replay viewer), `gait.py` (the finger-gaiting viewer), `common.py` (shared scene and playback) |
| `src/in_grasp/bench.py`, `metrics.py` | the benchmark runner and its error metrics (port of `error_api.py`) |
| `src/in_grasp/kinematics.py` | `HandModel` FK in `palm_link`, pose conventions, the planner's object-follows-thumb rule |
| `src/in_grasp/data.py`, `objects.py`, `assets.py`, `paths.py` | benchmark CSVs and trajectories, YCB meshes, the URDF with vendored meshes, file locations |
| `src/in_grasp/gait_data.py`, `collision.py`, `binvox.py`, `relocation.py` | finger gaiting: Bala's recorded gait runs (targets de-aliased) and input files; his 2018 FCL collision layer and finger relocation (`_finger_gait`), object voxelisation |
| `src/in_grasp/bala/`, `bala_gait.py` | Bala's Python 2 gait code on Python 3 (M9): his files as `2to3` + committed patches (`bala/PROVENANCE.md`), an in-process ROS stand-in (`bala/ros.py`), and a shell that runs his gait loop with his servers |
| `src/in_grasp/gait2017.py`, `_gait2017_*` | his 2017 C++ gait servers (relocation; in-grasp sd, dpt, gait_traj) as his ROS services, and the reconstruction of their lost reachable-workspace hulls |
| `src/in_grasp/bala_gait_bench.py`, `bala_provenance.py` | his loop over his 20 starts, and his recorded steps against each candidate server (M9 P3) |
| `src/in_grasp/fit_objects.py`, `sdf.py`, `object_placements.json` | per-grasp fit of each YCB mesh's pose in Bala's object frame, signed-distance grids, the fitted poses |
| `src/in_grasp/_<variant>` | extension modules (built from `cpp/`), with the bundled `libipopt`, `libpagmo`, `libpagmo_plugins_nonfree` |
| `CMakeLists.txt`, `cmake/deps.cmake` | the C++ build; the pinned dependencies it builds on the first configure |
| `cpp/` | planner shell, bindings, smoke test, vendored ll4ma pieces, SNOPT shim; `gait2017_*` (his 2017 gait servers' shells) and `third_party/bala2017/` (his 2017 C++ stack, ROS-free) |
| `scripts/` | `build_snopt.sh` (SNOPT, outside the repo), `build_pyopt.sh` (pyOpt with SNOPT, for Bala's Python servers), `build_pykdl.sh` (PyKDL, for Bala's Python gait code) |
| `results/` | benchmark results; his gait loop's outcomes and step provenance (M9 P3) |
| `tests/` | pytest suite (157 tests; SNOPT, pyOpt, PyKDL, YCB-mesh and C++ gait-server ones skip without them) |

## Known issues

See [MIGRATION.md §9](../MIGRATION.md#9-known-limitations): the method's own limits (thumb-only rigid finger, no collision avoidance) and the port's (IPOPT vs SNOPT, object meshes, the demo listening on all interfaces).
