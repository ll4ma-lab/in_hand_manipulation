# in_grasp_py

A ROS-free Python 3 interface to the relaxed-rigidity in-grasp manipulation planner (`../in_grasp_manipulation`), plus viser demos.

**Status:** M1 done (replay viewer); M2 done (ROS-free C++ planner, IPOPT); M3 done (Python API, `from in_grasp import Planner`); M4 done (live viser demo); M5 done (SNOPT reproduces Bala's benchmark). See [../MIGRATION.md](../MIGRATION.md) for the roadmap, the architecture and what each milestone adds.

## Live planner demo (M4)

After the install below (`pip install --no-build-isolation -e in_grasp_py`):

```bash
conda run -n ihm python -m in_grasp.viz        # http://localhost:8080
```

- Drag the gizmo to move the desired object pose (in the palm frame). The planner runs when you let go and the hand and object animate along the plan; tick **Live** to also replan during the drag.
- **Goal** picks one of the 100 benchmark goals (grasp, contact fingers, initial and desired pose); **Reset goal pose** puts the gizmo back on the benchmark goal.
- **Planner**: method variant, weight preset, which fingers are planned (the thumb always is), T, warm start. **Weights** and **Solver** (IPOPT, or SNOPT when built with it; time limit) are collapsed below the status line.
- **Result**: object error to the goal before → after, constraint violation, solve time, solver status.
- Replans take 0.04–0.15 s with IPOPT: the previous plan seeds the next solve when the goal and T are unchanged; otherwise the benchmark's two-stage solve runs.

Options: `--variant {rr_const,rr_cost}`, `--goal ROW`, `--host`, `--port`.

## Replay viewer

The replay viewer steps through Bala's stored benchmark trajectories. For each step it shows:
- the Allegro hand;
- the object following the thumb;
- a translucent ghost at the desired pose;
- the object's path.

It's pure Python (viser, yourdfpy, trimesh, scipy) and runs in the `ihm` env (see below), even without the C++ build:

```bash
cd in_grasp_py
PYTHONPATH=src conda run -n ihm python -m in_grasp.viz --replay   # http://localhost:8080
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 conda run -n ihm python -m pytest -q
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` works around a broken `dash` pytest plugin in `~/.local`. Don't use `conda run -n gepetto_py10`: that env sets `PYTHONNOUSERSITE=1`, which hides the `~/.local` copy of yourdfpy it relies on.

Options: `--method {relaxed-rigidity,relaxed-position,relaxed-position-orientation,trinkle}`, `--host`, `--port`.

Object meshes come from YCB `google_16k`. The default location is this workspace's `gepetto_solvers` checkout; set `IN_GRASP_YCB_ROOT` to point elsewhere. If a mesh is missing, only the object's axes are shown.

## Layout

| Module | Contents |
|---|---|
| `paths.py` | repo, data, URDF and YCB locations (`IN_GRASP_REPO_ROOT`, `IN_GRASP_YCB_ROOT`) |
| `assets.py` | loads `in_grasp_manipulation/urdf/allegro.urdf` with the vendored meshes in `assets/` |
| `kinematics.py` | `HandModel` FK in `palm_link`, pose conventions, the planner's object-follows-thumb rule |
| `data.py` | benchmark goal CSVs and stored trajectories |
| `objects.py` | benchmark object → YCB mesh, plus per-object corrections |
| `viz/live.py` | the live planner demo |
| `viz/replay.py` | the replay viewer |
| `viz/common.py` | scene (hand, object, goal ghost, fingertips, path, status line) and playback shared by both |
| `planner.py` | the planner API: `Planner`, `Request`, `SolverOptions`, `Result`, `PRESETS`, `plan_two_stage` |
| `metrics.py` | the benchmark's error metrics (port of `error_api.py`) |
| `bench.py` | the benchmark runner and comparison with Bala's results |
| `_rr_const`, `_rr_cost`, `_ik_rigid`, `_point_contact` | extension modules, one per method variant (built from `cpp/`) |

## Planning from Python (M3)

Install the package into the `ihm` env. This builds the C++ planner and one extension module per method variant, in about 15 s:

```bash
conda run -n ihm pip install --no-build-isolation -e in_grasp_py
```

`--no-build-isolation` uses the env's build tools (scikit-build-core, pybind11, the conda C++ libraries) instead of downloading them. Python edits take effect immediately; after editing C++, run the install again (the CMake build in `_skbuild/` is reused, so only changed files recompile).

```python
from in_grasp import PRESETS, Planner, Request, plan_two_stage
from in_grasp.data import load_goal_poses
from in_grasp.kinematics import pose_error

planner = Planner()                     # variant="rr_const" (the server's method) or "rr_cost"
goal = load_goal_poses()[0]             # benchmark goal: grasp, fingers, initial + desired object pose
req = Request.from_goal(goal, weights=PRESETS["rr"], T=10)
first, res = plan_two_stage(planner, req)   # the benchmark's T=1 solve, then T=10 seeded from it

res.joint_traj          # (11, 16) joint angles, row 0 = the grasp
res.obj_traj            # (11, 4, 4) object poses in palm_link
res.feasible, res.solve_time, res.solver_status
pose_error(res.final_object_pose, req.desired_object_pose)   # (m, rad)
```

- Poses are 4×4 transforms in `palm_link`. Joints are ordered index, middle, ring, thumb × joints 0..3.
- `Request` mirrors the original ROS service: `weights` is `[wo, wr, wd, wi, vel_limit]`; `fingers` must include the thumb (3), the only supported rigid finger. Seed with `final_joints` (linear interpolation) or `initial_jtraj` (a previous `(T+1, 16)` plan). Bad requests raise `ValueError`.
- The solver is IPOPT by default. `SolverOptions(solver="snopt")` needs the SNOPT plugin at build time and `snopt_library` (or `$IN_GRASP_SNOPT_LIB`) pointing at `libsnopt7_c.so`; see MIGRATION.md M5. `time_limit` caps a solve.
- Solves are serialized process-wide (one lock) and release the GIL, so a GUI thread keeps running while a plan is computed.
- With IPOPT, `rr_cost` often ends with a non-zero `solver_status` while still returning a feasible, accurate plan. Judge it by `feasible` and the pose error.

## C++ planner (M2)

Bala's method sources (`../in_grasp_manipulation/src/problems/*.cpp`) are compiled unmodified, without ROS:
- `cpp/third_party/ll4ma/` holds ROS-stripped copies of the few lab files they need; see its README.
- `cpp/planner.{hpp,cpp}` is a port of the ROS service handler.
- `cpp/bindings.cpp` is the pybind11 module, compiled once per variant.

Each method variant (`rr_const`, `rr_cost`, and the benchmark baselines `ik_rigid`, `point_contact`) is built into its own library and extension module. `pip install` (above) is the normal way to build; the standalone CMake build below also runs the C++ smoke tests.

```bash
conda env create -f environment.yml          # env "ihm" (conda-forge: pagmo+IPOPT, KDL, urdfdom, GCC)
conda run -n ihm cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=$HOME/miniconda3/envs/ihm
conda run -n ihm cmake --build build
conda run -n ihm ctest --test-dir build --output-on-failure    # smoke tests + "no ROS headers" check
conda run -n ihm build/in_grasp_smoke_rr_const                 # plans benchmark goal #0 with IPOPT
```

### SNOPT

SNOPT, the solver Bala used, is licensed: its source and binaries stay outside this repo. Two pieces are needed:

1. **The pagmo plugin**, `pagmo_plugins_nonfree`, which isn't on conda-forge. Build it into the env:
   ```bash
   conda activate ihm && bash scripts/install_ppnf.sh
   ```
2. **SNOPT itself.** `scripts/build_snopt.sh` builds the distribution zip (SNOPT 7.5-1.4, `~/Downloads/snopt7.zip`) into `~/.local/opt/snopt7` with the env's compilers. With the plugin installed, it also builds `libsnopt7_c_ppnf.so` from `cpp/snopt_shim/`: SNOPT 7.5's own C interface doesn't match the one the plugin loads, so this small shim provides it.
   ```bash
   conda activate ihm && bash scripts/build_snopt.sh            # [snopt7.zip] [prefix]
   ```

Then reinstall the package (CMake prints `SNOPT support ON`). `SolverOptions(solver="snopt")`, the demo's Solver folder and `python -m in_grasp.bench --solver snopt` find the library at `~/.local/opt/snopt7/lib/libsnopt7_c_ppnf.so`, or wherever `IN_GRASP_SNOPT_LIB` points. Without the plugin, everything runs with IPOPT.

With SNOPT, the benchmark reproduces Bala's results (MIGRATION.md M5), and plans take about 0.01 s. `rr_const` needs its inequalities shifted under SNOPT; `SolverOptions.shift_inequalities` does that by default. Extra SNOPT or IPOPT options go in `SolverOptions.integer_options` / `numeric_options`.

## Benchmark (M5)

`in_grasp.bench` reruns Bala's benchmark (`in_grasp_manipulation/scripts/generate_in_grasp.py`): the 100 goals of `relaxed-rigidity.csv`, two-stage solve, for each method. It writes the columns of his results file `in_grasp_manipulation/scripts/in_grasp_bih` and compares against it:

```bash
conda run -n ihm python -m in_grasp.bench --solver snopt --out snopt.csv   # all 5 methods (~2.5 min)
conda run -n ihm python -m in_grasp.bench --out ipopt.csv          # IPOPT (~15 min)
conda run -n ihm python -m in_grasp.bench --methods relaxed-rigidity --rows 0 1 2
conda run -n ihm python -m in_grasp.bench --compare snopt.csv      # markdown table vs in_grasp_bih
```

| Method | Variant | Weights preset |
|---|---|---|
| relaxed-rigidity | `rr_cost` | `rr` |
| relaxed-position-orientation | `rr_cost` | `rpo` |
| relaxed-position | `rr_cost` | `rp` |
| ik-rigid | `ik_rigid` | `ik` |
| point-contact | `point_contact` | `pc` |

`P_err` is the final object position error (m); `O_err` is the benchmark's quaternion distance (`metrics.py`), not an angle.

Results from 2026-11-03 are in `results/`: with SNOPT, all five methods match Bala's within the agreed tolerance, and the relaxed-rigidity ones match goal for goal.
