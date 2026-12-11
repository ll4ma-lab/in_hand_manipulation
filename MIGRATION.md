# In-Grasp Planner Migration: Python 3 + viser

This is the living plan for moving the relaxed-rigidity in-grasp planner off ROS Kinetic / Python 2. The goal
is to run it from Python 3 and drive interactive [viser](https://viser.studio) demos. Update it as work lands:
- tick checkboxes;
- update the status table;
- record decisions;
- add a changelog line.

- **Branch:** `main` is the integration branch (`dev/gepetto` until 2026-12-10, when it was renamed). Use one feature branch per milestone (`dev/gepetto-m1-replay`, ...).
- **Owner:** joe liechty
- **Last updated:** 2026-12-10
- **Since 2026-12-10** the repo is a uv project built against the system's (apt) C++ libraries, with no conda env ([§5](#5-dependencies-new-stack)); `in_grasp_py/README.md` has the current install. The milestone notes below record the conda-forge `ihm` env they were done in.

---

## Status at a glance

| Milestone | Status | Estimate | Notes |
|---|---|---|---|
| M0 Bookkeeping | **done** | ½–1 d | Docs, `.gitignore`, repo-audit README, `in_grasp_py/` skeleton |
| M1 Replay viewer (pure Python) | **done** | 1–2 d | `python -m in_grasp.viz --replay`; FK reproduces Bala's reached poses to < 1 µm |
| M2 ROS-free C++ core | **done** | 3–5 d | ROS-free build, `rr_const`/`rr_cost`; IPOPT plans goal #0 to 3.0 mm / 1.5° in 0.26 s; ctest 3/3 |
| M3 Python 3 bindings | **done** | 2–3 d | `from in_grasp import Planner`; IPOPT plans all 100 benchmark goals (`rr_const`, median 0.14 s); 59 tests pass |
| M4 Live viser demo | **done** | 3–4 d | `python -m in_grasp.viz`: drag the goal, replan in 0.04–0.15 s (warm start / two-stage), animate; 71 tests pass |
| M5 SNOPT + fidelity check | **done** | 2–4 d | SNOPT 7.5 via ppnf + our C-API shim reproduces all five benchmark methods within tolerance (relaxed-rigidity goal for goal, bit for bit); 0.01 s median solves |
| M6 Polish | **done** | 1–2 d | Quickstart README, `in-grasp-demo` / `in-grasp-bench`, known limitations, tag `in-grasp-py-v0.1` |
| M7 Object placement in the viewers | **done** | ~1 d | Per-grasp fit of each YCB mesh in Bala's object frame: contacts on the surface (≤ 0.25 mm), no hand penetration |
| M8 Finger gaiting | **superseded by M9** (audit 2026-11-04) | ~2–3 wk | G1/G2 (his 2018 relocation + collision) kept; G3/G4 removed: they changed his methods and were validated against misread data |
| M9 Faithful gait port | **done** (2026-11-05) | ~2–3 wk | Port his 2017 gait code as is: Python 3 copies of his Python (on pyOpt + his SNOPT build), his C++ servers compiled unmodified; establish which produced his recorded runs |

| M10 His older Python in-grasp planner | later (not scheduled) | ? | The planner that produced the stored benchmark trajectories, ported as is like M9 |
| M11 Lightning Grasp grasp demo on the Allegro V5 | **done** (2026-12-10) | ~2 d | The main demo: Lightning Grasp grasps → his planner, in viser; one hand model (the lab's Allegro V5) for grasping, planning and display |

Rough total: 2.5–4 weeks for one developer.

---

## 1. Goal and scope

**Goal:** interactive, near-real-time viser demos of the in-grasp planner **as it exists today**:
1. Drag a goal object pose.
2. The planner solves.
3. The hand and object trajectory animate.

The method is purely kinematic: there's no physics engine anywhere in this repo, so a simulator isn't needed.

**In scope**
- The live relaxed-rigidity formulation:
  - [`in_grasp_manipulation/src/problems/in_grasp_rr_const.cpp`](in_grasp_manipulation/src/problems/in_grasp_rr_const.cpp)
  - its server logic in [`in_grasp_manipulation/src/in_grasp_server.cpp`](in_grasp_manipulation/src/in_grasp_server.cpp)
- The 2019 benchmark variants in `in_grasp_manipulation/src/problems/methods/` (`in_grasp_rr_cost.cpp`, `in_grasp_ik_rigid.cpp`, `in_grasp_point_contact.cpp`). These are needed to reproduce the benchmark numbers.
- A minimal Python 3 port of the data/metrics/benchmark scripts these need.

**Out of scope for now** (tracked under [Future work](#future-work)):
- ROS of any kind. Deferred; see [docs/ROS_MIGRATION_TODO.md](docs/ROS_MIGRATION_TODO.md).
- `finger_relocation`: doesn't compile at HEAD.
- `in_hand_controllers`: needs Allegro + BioTac hardware.
- `grasp_gaits/`, `old/`, and all other legacy Python 2 code.

---

## 2. Background (why this shape)

- **Repo state.** The repo is ROS Kinetic + Python 2 + C++11, with hardcoded `$HOME/local` / `$HOME/pkgs` paths and Bitbucket lab dependencies. It doesn't build on Ubuntu 22.04, which this box runs (ROS 2 Humble only).
- **The live planner is C++.** `in_grasp_server` builds an `opt_problems::optProblem` (relaxed rigidity) and solves it with **pagmo2 + SNOPT7** (via pagmo_plugins_nonfree).
  - Decision variables: 16 joints × T steps.
  - Cost: final pose error of the rigid finger (thumb) plus KOMO-style joint acceleration.
  - Inequality constraints: joint-velocity limits, and per-finger relaxed-rigidity position/orientation offsets.
- **ROS is only in the shell.** The method sources include just the problem header, which pulls in `ll4ma_opt_utils` (base class), `ll4ma_kdl` (KDL FK/Jacobians) and, optionally, `ll4ma_collision_wrapper`. ROS appears only in the server: param server, `.srv`, `tf`, and `*_msgs` types.
- **Speed is fine for interactive use.** In Bala's benchmark (`in_grasp_manipulation/scripts/in_grasp_bih`, which is a CSV), relaxed-rigidity solves had a median of ≈0.25 s. About 15% of runs stalled at ≈13 s (probably the iteration limit), so a solver time limit is needed for demos.

---

## 3. Target architecture

```
viser app (py3.11, in-process) ── import in_grasp ──► pybind11 extension (one per method variant)
                                                        ├─ planner shell  (ROS-free port of in_grasp_server.cpp)
                                                        ├─ method source, compiled UNMODIFIED from
                                                        │    in_grasp_manipulation/src/problems/in_grasp_rr_const.cpp
                                                        │    (+ methods/in_grasp_rr_cost.cpp, ik_rigid, point_contact)
                                                        ├─ vendored, ROS-stripped ll4ma pieces (same include paths)
                                                        └─ pagmo2 ──► SNOPT7 (loaded at runtime from a .so path)
                                                                  └─► IPOPT  (fallback, `solver="ipopt"`)
```

Key properties:
- **The method code is not edited.** The original `.cpp` files compile against vendored headers that keep their original include paths, so the math stays identical to Bala's.
- **One extension module per variant.** Every variant defines the same class `opt_problems::optProblem`, so they can't share one module. Planned modules: `_rr_const` (the live method), `_rr_cost` (used for the benchmark), and optionally `_ik_rigid` and `_point_contact`.
- **SNOPT loads at runtime.** pagmo_plugins_nonfree loads the SNOPT library when the program runs, so building never needs the license; you pass a library path when you want SNOPT. IPOPT lets everything run end-to-end before SNOPT is installed.
- **viser runs in-process.** No middleware is needed. Solves are serialized behind a lock, because SNOPT is not thread-safe.

### Planned layout

```
in_grasp_py/
  pyproject.toml          # scikit-build-core + pybind11; dist name "in-grasp", import name "in_grasp"
  environment.yml         # conda-forge env (see §5)
  CMakeLists.txt          # add_variant(<name> <method .cpp>) → one library + extension per variant  [M2, M3]
  scripts/install_ppnf.sh # builds pagmo_plugins_nonfree into the env (SNOPT plugin)                      [M2]
  scripts/build_snopt.sh  # builds licensed SNOPT from its zip into ~/.local/opt/snopt7 (outside the repo)  [M5]
  results/                # benchmark result CSVs (bench.py)                                              [M5]
  cpp/
    third_party/ll4ma/    # vendored minimal copies, ROS removed; provenance + changes in its README      [M2]
      include/ll4ma_kdl/{debug.h,manipulator_kdl/robot_kdl.h}       # ll4ma_kdl main@78fa833
      include/ll4ma_opt_utils/problems/opt_problem_base.hpp         # ll4ma_opt_utils main@4ea5bfa
      include/ll4ma_opt_wrapper/{debug.h,pagmo_opt/wrapper.hpp}     # ll4ma_opt_utils main@4ea5bfa
      include/kdl_parser/kdl_parser.hpp                             # ROS kdl_parser (BSD), on urdfdom
      include/ll4ma_compat/{tf_matrix,urdf_model}.hpp               # tf math + urdf::Model stand-ins
      src/{robot_kdl,opt_problem_base,kdl_parser}.cpp
    planner.{hpp,cpp}     # Config / Request / SolverOptions / Result; port of in_grasp_call()        [M2]
    smoke_main.cpp        # C++ smoke test (in_grasp_smoke_<variant>)                                 [M2]
    snopt_shim/           # pagmo_plugins_nonfree's SNOPT C API on SNOPT 7.5 (built by build_snopt.sh)  [M5]
    tests/check_no_ros_headers.cmake                                                                  [M2]
    bindings.cpp          # pybind11 module in_grasp._<variant> (compiled once per variant)           [M3]
  src/in_grasp/
    assets/               # the 12 Allegro meshes allegro.urdf needs (copied, see §6)       [M1]
    paths.py              # repo / data / URDF / YCB locations (env overrides)              [M1]
    assets.py             # URDF loading: package:// → assets/, <klampt> strip              [M1]
    kinematics.py         # HandModel FK, pose conventions, object-follows-thumb rule       [M1]
    data.py               # goal-pose CSVs, stored reachable_poses trajectories             [M1]
    objects.py            # benchmark object name → YCB mesh (+ per-object corrections)     [M1]
    viz/                  # viser apps: common.py (shared scene + playback) [M4], replay.py [M1], live.py [M4]
    planner.py            # Python API: dataclasses, presets, two-stage plan helper, solve lock  [M3]
    metrics.py            # port of in_hand_manipulation_data/scripts/error_api.py  [M5]
    bench.py              # port of in_grasp_manipulation/scripts/generate_in_grasp.py loop  [M5]
  tests/
```

The hand model is a single shared file: [`in_grasp_manipulation/urdf/allegro.urdf`](in_grasp_manipulation/urdf/allegro.urdf). The planner (KDL via urdfdom) and the viewer (yourdfpy) both load it.

---

## 4. Roadmap and milestones

Each milestone lists its tasks and the acceptance criteria that mark it done.

### M0 Bookkeeping (½–1 d)
- [x] Write this plan and [docs/ROS_MIGRATION_TODO.md](docs/ROS_MIGRATION_TODO.md).
- [x] Narrow the root `.gitignore`. The `*data` rule silently ignored every new file under `in_hand_manipulation_data/` and any `data/` directory; it has been removed. `*.p` and `*.eps` are kept, and Python tooling ignores were added.
- [x] Write the repo-audit README (now [LEGACY.md](LEGACY.md)): what every package is, what builds, and what's legacy. `readme.org` is marked superseded.
- [x] Create `in_grasp_py/` skeleton: `pyproject.toml` (scikit-build-core), placeholder `CMakeLists.txt`, `environment.yml` (unresolved; env creation moved to M2), empty `in_grasp` package, one import test.

**Done when:** docs merged on `dev/gepetto`, `.gitignore` fixed, and the skeleton `pytest` passes. It passes under `gepetto_py10` with `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`, because a broken `dash` plugin in `~/.local` crashes pytest's plugin autoload. The `ihm` env is created in M2.

### M1 Replay viewer, pure Python, no C++ (1–2 d; parallel with M2)
- [x] `assets.py` loads `allegro.urdf` with yourdfpy:
  - maps `package://ll4ma_robots_description/` → `src/in_grasp/assets/ll4ma_robots_description/` (12 meshes, ~1 MB, copied from fpte with `link_0.0.STL` renamed to `.stl`);
  - strips the `<klampt>` block.
- [x] `data.py`:
  - `load_goal_poses()` reads `initial_data/goal_poses/<method>.csv`;
  - `load_replay_goals()` reads `trajectories/reachable_poses/<method>.csv`, the index of stored trajectories, whose rows match the goal CSV one-to-one (tested for all 4 methods);
  - `load_joint_trajectory()` reads the trajectory files (100 steps × 16 joints, from the old offline Python planner).
- [x] `objects.py` maps the 10 benchmark objects to YCB `google_16k` meshes (root: `IN_GRASP_YCB_ROOT`), centred on their bounding box, with a per-object `OBJECT_CORRECTIONS` table (empty for now).
- [x] `kinematics.py`: `HandModel` (FK in `palm_link`), pose helpers, and `object_trajectory()` using the planner's rule `obj(t) = thumb_tip(t) · thumb_tip(0)⁻¹ · obj(0)`.
- [x] `viz/replay.py`, a viser app:
  - hand in the palm frame;
  - textured object following the thumb;
  - translucent goal ghost;
  - object path;
  - contact-fingertip markers;
  - method and goal dropdowns;
  - step slider, play/stop, FPS;
  - display toggles;
  - an "Object alignment" folder (sliders that print an `OBJECT_CORRECTIONS` line);
  - status line.

  It reuses fpte's playback, slider-guard and status patterns.

**Accept: done.**
- `python -m in_grasp.viz --replay` serves and renders. Checked with a headless-Chrome screenshot: hand, apple in grasp, goal ghost, path; goal 00 final error 2.3 mm / 1.6°.
- 26 tests pass, including a headless viewer smoke test that switches goal and method and steps the slider.
- The key test is stronger than planned: forward kinematics reproduces the **recorded "reached" poses of all 100 relaxed-rigidity goals to < 1 µm**. That validates the URDF, joint order, palm frame, Euler convention and the object rule.

**Run (until the `ihm` env exists):**
```bash
cd in_grasp_py
PYTHONPATH=src conda run -n ihm python -m in_grasp.viz --replay   # http://localhost:8090
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 conda run -n ihm python -m pytest -q
```

**Findings:**
- **Object meshes vs Bala's object frame:**
  - With bounding-box centring, the contacting fingertips sit 7–14 mm from the surface for Apple, Banana, Lego, Orange, Plane and Screwdriver (≈ fingertip radius), which looks right.
  - Fork, Spatula, and to a lesser degree Jello and Tuna, need a rotation correction. Each object has only one recorded grasp, so it can't be fitted automatically. *(Corrected in M7: each object has two grasps; M7 fits the placement per grasp.)*
  - Tune it with the alignment sliders and paste the result into `OBJECT_CORRECTIONS`.
- **Data quirks:**
  - In `relaxed-position`, `Fork_5..9` trajectories start 0.1 rad off the recorded grasp; the viewer flags this.
  - In `trinkle`, a few "reached" poses differ from FK by up to 4.5 mm.
- **Environment:**
  - pandas in `gepetto_py10` is broken (missing `pytz`), so M1 uses only `csv`/numpy/scipy, and pandas was dropped from the package deps.
  - yourdfpy emits NumPy deprecation warnings (its code, harmless).
  - Correction (M2): M1 was verified with `gepetto_py10`'s python called directly. `conda run -n gepetto_py10` does not work, because that env sets `PYTHONNOUSERSITE=1` and yourdfpy is only in `~/.local`. The commands above now use `ihm`, where all 26 tests pass and the viewer serves.

### M2 ROS-free C++ core (3–5 d)
- [x] Create a conda env from `environment.yml` (§5) and confirm every package resolves. Everything resolves from conda-forge except `pagmo_plugins_nonfree` and `kdl_parser`. ppnf is built by `in_grasp_py/scripts/install_ppnf.sh`; `kdl_parser` is vendored.
- [x] Vendor and strip the ll4ma pieces into `in_grasp_py/cpp/third_party/ll4ma/` (provenance and per-file changes in its README):
  - ROS includes are replaced by two small compat headers: `ll4ma_compat/tf_matrix.hpp` (ROS tf's own `Matrix3x3`/`Quaternion` algorithms, so RPY extraction matches bit for bit) and `ll4ma_compat/urdf_model.hpp` (`urdf::Model` on urdfdom).
  - The file-based `robotKDL(file_name, base_names, EE_names, link_names, grav)` constructor is kept; the `ros::NodeHandle` ones are removed.
  - `kdl_parser` is vendored (BSD) on urdfdom.
  - `LL4MA_COLLISION_MODEL=false`.
- [x] Port the planner shell (`in_grasp_py/cpp/planner.{hpp,cpp}`) from `in_grasp_call()`:
  - `Config` defaults to `in_grasp_manipulation/config/robot/allegro.yaml`;
  - `Request` mirrors the srv; poses are 4×4 matrices in `palm_link`;
  - `SolverOptions{solver, snopt_library, snopt_minor_version, time_limit, max_iterations, seed, verbosity}`;
  - `Result{joint_traj, obj_traj, final_object_pose, solve_time, initial_cost, final_cost, max_constraint_violation, feasible, solver_status}`.
- [x] CMake `add_variant()`: `planner.cpp` plus one unmodified method `.cpp` per static library. `rr_const` and `rr_cost` are built. SNOPT support is switched on automatically when ppnf is found; otherwise the build is IPOPT-only.
- [x] IPOPT path: `pagmo::ipopt` with `hessian_approximation=limited-memory` and `tol=1e-4`. The inequalities are shifted by 0.99·c_tol for IPOPT only (see findings).
- [x] Shell fixes:
  - [x] The finger offset matrices are stored by finger id (`data_mat[f]`). The server pushed them in `fingers` order (`in_grasp_server.cpp:394-403`), but the methods read `data_mats_[f]` (`in_grasp_rr_const.cpp:368`).
  - [x] `Planner::validate()` throws `std::invalid_argument` on:
    - 16 init joints missing;
    - `rigid_finger != 3`;
    - `fingers` not unique, not in 0..3, or missing 3;
    - `weights.size() < 5`;
    - `T < 1`;
    - bad `final_joints` / `initial_jtraj` shapes;
    - an unknown solver, or SNOPT requested without support or a library path.
  - [x] The SNOPT library path is a parameter: the full path of `libsnopt7_c.so`, plus `snopt_minor_version`, which defaulted to 4 (5 since M5, when the source turned out to be SNOPT 7.5).
  - [x] Time limit: SNOPT `Time limit`, IPOPT `max_wall_time`. It's off by default (`time_limit <= 0`).
  - [x] Metrics are in `Result`. `time_from_start` was dropped: the original never set it (timing came from `trajectory_smoothing`), so playback timing is left to the viewer.
  - [x] New fix: the start point is clamped to the joint limits (see findings).
- [x] `smoke_main` (`in_grasp_smoke_<variant>`) plans goal #0 the way `generate_in_grasp.py` does: T=1, then T=10 seeded with the stage-1 final joints.
- [x] CTest: `smoke_rr_const`, `smoke_rr_cost`, `no_ros_headers` (reads Ninja's dependency log, about 8.6k header entries).

**Accept:** `smoke_main` returns T+1 joint points with max constraint violation ≤ 1e-4, and a test greps the build's include closure and finds no ROS headers. **Met (2026-11-02):** `ctest` 3/3 passed.

**Run:**
```bash
cd in_grasp_py
conda run -n ihm cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=$HOME/miniconda3/envs/ihm
conda run -n ihm cmake --build build
conda run -n ihm ctest --test-dir build --output-on-failure
conda run -n ihm build/in_grasp_smoke_rr_const      # [urdf] [ipopt|snopt] [libsnopt7_c.so]
```

**Findings:**
- **Goal #0 (Apple, fingers 0,1,3) with IPOPT:**

  | Variant | Object pose vs goal | Solve time (T=1 + T=10) | Status |
  |---|---|---|---|
  | `rr_const` | 58.3 mm / 21.9° → **3.0 mm / 1.5°** | 0.03 s + 0.23 s | both feasible |
  | `rr_cost` | → 3.6 mm / 1.8° | 0.10 s + 0.19 s | both feasible |

  Bala's stored SNOPT result for the same goal, replayed in M1, is 2.3 mm / 1.6°.
- **Why the inequalities are shifted for IPOPT:** every inequality in the methods is a squared term, `g(x) = w·‖e‖² ≤ 0` (velocity hinge², rigidity error²). It is never negative, so the feasible set has no interior. SNOPT handles this within its "Major feasibility tolerance", which ppnf sets to `min(c_tol)` = 1e-4, so under SNOPT the effective constraint is `g ≤ 1e-4`. That tolerance is what makes the rigidity "relaxed". An interior-point method instead fails the constraint qualification: unshifted, IPOPT reported `Infeasible_Problem_Detected` and never moved off the seed. The IPOPT path therefore solves `g(x) − 0.99e-4 ≤ 0`, via a UDP wrapper in `planner.cpp`. Feasibility and violation are still reported against the original problem with c_tol = 1e-4.
- IPOPT's default `tol` (1e-8) hit the 500-iteration cap at T=10 (6.3 s). `tol=1e-4`, matching the server's SNOPT "Major optimality tolerance", converges in about 0.2 s with the same result.
- **Seed clamping:** when the stage-1 solution sits exactly on a joint limit, the server's seed interpolation `j0 + (final − j0)·1.0` overshoots it by one ulp. SNOPT projects the start point onto the bounds itself; pagmo's IPOPT throws. The shell clamps, which leaves SNOPT unaffected.
- **Toolchain:** conda-forge gave pagmo 2.20 (with IPOPT and NLopt), IPOPT 3.14.19, orocos-kdl 1.5, urdfdom 6, Eigen 5.0.1, Boost 1.90 and GCC 15. Bala's C++11 sources compiled unmodified as C++17. The only warnings are the empty virtual stubs, which are never called.
- urdfdom warns `link 'allegro_mount' material 'color_j7' undefined` when loading `allegro.urdf`. It's harmless (silenced since M3).
- The timings above were measured with MUMPS on all cores; M3 runs it on one thread, which is about 2× faster (M3 findings).

### M3 Python 3 bindings (2–3 d)
- [x] pybind11 bindings (`in_grasp_py/cpp/bindings.cpp`), compiled once per variant into `in_grasp._rr_const` and `in_grasp._rr_cost`:
  - the C++ `Config` / `Request` / `SolverOptions` / `Result` / `Planner` are bound `py::module_local()`, because both modules bind the same C++ types;
  - `plan()` releases the GIL while solving;
  - built with hidden symbol visibility, so the two variants' identically named classes stay inside their own module (only `PyInit_*` is exported).
- [x] Python API in `src/in_grasp/planner.py`, exported from `in_grasp`:
  - dataclasses `Config`, `Request` (with `Request.from_goal(goal)` for benchmark rows), `SolverOptions` (`snopt_library` defaults to `$IN_GRASP_SNOPT_LIB`) and a frozen `Result` (NumPy arrays: `joint_traj` (T+1, 16), `obj_traj` (T+1, 4, 4));
  - `Planner(config=None, variant="rr_const")` with `plan()`, `validate()`, `fingertip_pose()`, joint limits and `has_snopt`;
  - weight presets `PRESETS` from `generate_in_grasp.py:182-186` (`rr`, `rpo`, `rp`, `pc`, `ik`; order `[wo, wr, wd, wi, vel_lim]`; on `rr_cost`, `wi` means waypoint tracking);
  - `plan_two_stage()` mirrors the benchmark (`generate_in_grasp.py:110-116`): a T=1 solve with `wi=0` and velocity limit 10.5, then the request seeded with its final joints. It returns `(first, second)`;
  - a process-wide solve lock (`_SOLVE_LOCK`), which also guards `fingertip_pose` because the KDL solvers are shared.
- [x] `Request.legacy_finger_offsets` (C++ and Python) restores the original server's offset layout, so the finger-index fix can be regression-tested.
- [x] Tests (`tests/test_planner.py`, 33 tests; skipped if the extensions aren't built):
  - request validation: 12 bad requests raise `ValueError` from both `validate()` and `plan()`, plus solver/SNOPT checks;
  - C++ FK == Python FK within 1e-6, for 20 random configurations and 10 benchmark grasps, all 4 fingers; C++ joint limits == URDF limits;
  - `obj_traj` == the thumb-FK rule (`HandModel.object_trajectory`) within 1e-6, `obj_traj[0]` == the initial pose, and the finger not in `fingers` stays still;
  - the finger-index fix gives bit-identical trajectories for `[0,1,3]` and `[0,1,2,3]` on both variants, and changes the result for `[0,2,3]`;
  - IPOPT solves 5 benchmark goals (rows 0, 20, 40, 60, 80) with `rr_const`: status `Solve_Succeeded`, feasible, final error < 5 mm and < 25% of the initial error;
  - `rr_cost` solves goal #0 (feasible, error < 25% of the initial);
  - plans from 3 threads match the sequential result.

**Accept:** `pip install -e in_grasp_py && pytest` passes in the conda env, and `from in_grasp import Planner` works in Python 3.11. **Met (2026-11-02):** 59 passed in ~10 s (26 M1 + 33 M3); ctest still 3/3.

**Run:**
```bash
conda run -n ihm pip install --no-build-isolation -e in_grasp_py    # builds both extensions (~15 s)
cd in_grasp_py && conda run -n ihm env PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q
```
`--no-build-isolation` uses the env's scikit-build-core and pybind11 instead of downloading them. The CMake build directory is kept in `in_grasp_py/_skbuild/`, so reinstalling after a C++ change only recompiles what changed. With scikit-build-core's editable "redirect" mode, Python code edits apply immediately; C++ edits need the `pip install` again.

**Findings:**
- **All 100 `relaxed-rigidity` goals with IPOPT** (`rr` preset, `plan_two_stage`, T=10):

  | Variant | IPOPT status | Feasible | Final error < ½ initial | Median final error | Time, median / max |
  |---|---|---|---|---|---|
  | `rr_const` | 100 × `Solve_Succeeded` | 100 | 100 | 0.8 mm / 0.3° | 0.14 s / 1.0 s |
  | `rr_cost` | 46 × succeeded, 41 × `Error_In_Step_Computation` (-3), 12 × `Maximum_Iterations_Exceeded` (-1), 1 × `Restoration_Failed` (-2) | 100 | 100 | 1.3 mm / 0.8° | 0.31 s / 3.9 s |

  On `rr_cost`, IPOPT often stops with a non-success status even though the returned plan is feasible and close to the goal. `Result.feasible` and the pose error are the useful success signals there, not `solver_status`. SNOPT is the reference for this variant (M5).
- **MUMPS threading:** conda-forge's `mumps-seq` (IPOPT's linear solver) uses OpenMP, and by default it ran every solve on all cores. On these small KKT systems that is about 2× slower in wall time (20 goals: 6.3 s vs 3.1 s), costs 25× the CPU, and makes results differ run to run by ~1e-13. `Planner::plan` now sets one OpenMP thread for the solve and restores the caller's setting afterwards (`one_omp_thread` in `planner.cpp`). Results are bitwise reproducible. Only `libgomp` is linked: `-fopenmp` would also switch on Eigen's own OpenMP paths in the method sources. The env's BLAS (BLIS, pthreads) was not the cause; `BLIS_NUM_THREADS=1` changed nothing.
- urdfdom's `material 'color_j7' undefined` warning (8 times per planner) is silenced by setting console_bridge's log level to errors when a `Planner` is built.
- `find_package(Boost CONFIG)` replaces CMake's removed FindBoost module (policy CMP0167 warning).
- The first solve in a fresh process can take ~1 s longer (library loading, cold caches).

### M4 Live viser demo (3–4 d)
- [x] Transform gizmo for the desired object pose, in the palm frame. The goal ghost hangs under the gizmo, so it follows a drag without a server round trip. Plans on drag-end; the "Live" checkbox also replans during the drag.
- [x] Latest-wins planning: GUI callbacks only build a job; one worker thread (`LatestWins`) solves the newest job and drops jobs that were superseded while it was busy. Gizmo events arrive from a thread pool and can be out of order, so a job always reads the gizmo's current pose, and late "update" events after the drag has ended are ignored.
- [x] Warm start: with the same goal and T, the solve is seeded with the previous plan (`initial_jtraj`, one solve); otherwise, or if the warm-started plan is infeasible, the benchmark's two-stage solve runs.
- [x] The hand and object animate along the plan (8 frames per planned step, linear joint interpolation, object by the thumb rule via the planner's KDL FK; deadline-based playback so the duration is kept). Goal ghost, object path and contact-fingertip markers as in the replay viewer.
- [x] GUI controls: goal (100 benchmark rows) and "Reset goal pose"; variant, preset, finger set (index/middle/ring; the thumb always), T, warm start, live; collapsed "Weights" (the 5 weights; editing one switches the preset to "custom") and "Solver" (solver, SNOPT library, time limit, default 2 s) folders.
- [x] Result panel: object error to goal before → after, max constraint violation and feasibility, solve time and seeding, readable solver status (`Result.status_text`, IPOPT and SNOPT codes), variant/solver/T/fingers.
- [x] The Plan button is disabled while solving. Status line under it: green (converged), amber (feasible but a non-success status, or infeasible), red (exception). Failures never block the GUI.
- [x] `viz/common.py`: `HandScene` (hand, object, ghost, tips, path, status) and `Player` (frame slider, play/stop) are shared with the replay viewer, which now uses them.
- [x] Tests (`tests/test_viz_live.py`, 12): the latest-wins worker (drops superseded jobs, survives a failing job), frame interpolation, and the headless app: initial plan, moved goal (warm start + animation within its duration), a burst of live requests (plans the last pose), T change (two-stage), presets, `rr_cost`, an injected planner exception (red status, button re-enabled, previous plan kept), goal switch.

**Accept:** typical replan plus animation in ~1–2 s with IPOPT, and the demo runs from one command, `python -m in_grasp.viz`. **Met (2026-11-03):** replans take 0.04–0.15 s (warm start / two-stage) and the default animation 1.5 s; `python -m in_grasp.viz` serves the demo (checked with a headless-Chrome screenshot: hand, gizmo, apple, goal ghost, green status, result panel). 71 tests pass.

**Run:**
```bash
conda run -n ihm python -m in_grasp.viz                  # http://localhost:8090 ; --variant rr_cost, --goal 40, --port
conda run -n ihm python -m in_grasp.viz --replay         # the M1 replay viewer
```

**Findings:**
- **Seeding while dragging** (goal #0, #40, #80; 15 random 2 mm / 1° goal moves each, `rr_const`, IPOPT): warm start from the previous plan takes 0.04–0.06 s median against 0.12–0.16 s for the two-stage solve, with the same accuracy (all feasible). Seeding a single solve with the grasp alone is slowest (0.37 s). Hence warm start when possible, two-stage otherwise.
- viser 1.1 reports a whole gizmo drag through one `on_update` callback with `event.phase` (`start` / `update` / `end`); `on_drag_start` / `on_drag_end` are deprecated.

### M5 SNOPT + fidelity check (2–4 d)
SNOPT source: `/home/joe/Downloads/snopt7.zip`. The built library's banner reads **SNOPT 7.5-1.4 (Dec 2015)**; until M5 this doc called it 7.4-1.1, read from older file headers. It is a source distribution only (Fortran + `interfaces/` C/C++ API), with no prebuilt libraries and no license file. Bala's `ll4ma_opt_wrapper/install_snopt.sh` used the same flow:
1. build `snopt7` with `./configure --prefix=/usr/local && make install`;
2. build his `snopt-interface` fork (branch `ll4ma_pkgs`) for `libsnopt7_c`;
3. build his `pagmo_plugins_nonfree` fork.

**Never commit SNOPT sources or binaries to this repo** (licensed). Build into a local prefix outside the repo and point to it via config or an env var (`IN_GRASP_SNOPT_LIB`).

- [x] Unpack outside the repo: `~/pkgs/snopt7`.
- [x] Build the Fortran library and the C interface with the env's gfortran 15 into `~/.local/opt/snopt7`: `in_grasp_py/scripts/build_snopt.sh` (`./configure --with-c`, `make`, `make c`, `make install`; Fortran flags `-fallow-argument-mismatch -std=legacy` for GCC ≥ 10).
  - SNOPT's makefiles link `libsnopt7_c.so` without a dependency on `libsnopt7.so`, so it can't be loaded on its own; the script relinks it against `libsnopt7` (RPATH to the prefix and the env).
  - SNOPT 7.5's bundled C interface (`interfaces/src/snopt_cwrap.c`) exports `snInit`, `setIntParameter`/`setRealParameter`, `solveB`, `solveC`, `deleteSNOPT` …, but **no `solveA`** (the SNOPTA entry point; only the Fortran-bound `f_snopta`). `solveA` comes from the separate `snopt-interface` project, which is what Bala built (`balakumar-s/snopt-interface@ll4ma_pkgs`).
- [x] Install ppnf into the env: `conda activate ihm && bash in_grasp_py/scripts/install_ppnf.sh` (clones and builds `esa/pagmo_plugins_nonfree@687a453`, v0.27 plus build fixes; auto mode can't fetch it, so the user ran it). The first run failed: ppnf links `Boost::system`, which Boost ≥ 1.89 no longer provides (Boost.System is header-only), so the script now removes it from ppnf's `CMakeLists.txt`; ppnf's exported targets also expect the consumer to have found `Boost::filesystem` / `Boost::serialization`, which `in_grasp_py/CMakeLists.txt` now does. Then `pip install --no-build-isolation -e in_grasp_py`; CMake prints `SNOPT support ON`.
- [x] Check which C API ppnf loads for `minor_version` ≤ 6: it dlopens `snInit(prob, name, prtfile, summOn)`, `setIntParameter`, `setRealParameter`, `solveA(prob, start, nF, n, ObjAdd, ObjRow, usrfun, neA, iAfun, jAvar, A, neG, iGfun, jGvar, …)` and `deleteSNOPT`, on its own `snProblem_76` struct (the snopt-interface layout; ppnf allocates it and passes a pointer), with 0-based sparsity indices and `ObjRow = 0`. SNOPT 7.5's `snProblem` is a different struct, so its C interface can't be used.
  - **Shim** `in_grasp_py/cpp/snopt_shim/snopt7_c_ppnf.c` (ours, no SNOPT code): those five functions on SNOPT 7.5's C-bound kernels (`f_sninit`, `f_snseti`, `f_snsetr`, `f_snmema`, `f_snkera`, `f_snend` from `interfaces/src/snopt_wrapper.f90`); workspace grown to `snMemA`'s estimate, indices and `ObjRow` shifted to 1-based around the call, callbacks passed through (7.5's `snLog`/`snSTOP` types match ppnf's `_76` ones). `build_snopt.sh` builds it into `~/.local/opt/snopt7/lib/libsnopt7_c_ppnf.so` once ppnf is installed; that is the library to use (`IN_GRASP_SNOPT_LIB`, which now defaults to it).
  - ppnf's class is `ppnf::snopt7` (not `pagmo::snopt7`, as in Bala's fork); `planner.cpp` updated. `SolverOptions.snopt_minor_version` defaults to 5.
- [x] Toy check: SNOPT's `interfaces/cexamples/toyB` and `toyC`, built against `~/.local/opt/snopt7`, end with `EXIT 0 -- finished successfully`, `INFO 1 -- optimality conditions satisfied`. Through pagmo + ppnf + the shim: Hock–Schittkowski 71 → f* = 17.01401729 (known 17.0140173), Lukšan–Vlček 1 (sparse, equalities) → 0, both INFO 1.
- [x] `solver="snopt"` end-to-end: `in_grasp_smoke_<variant> <urdf> snopt $IN_GRASP_SNOPT_LIB` passes for all four variants (ctest adds `smoke_snopt_<variant>` when `IN_GRASP_SNOPT_LIB` is set at configure time). Goal #0: `rr_cost` 3.4 mm / 1.8° in 0.009 s.
  - **`rr_const` under SNOPT stalls** with Bala's options: INFO 1 at (almost) the start point, 56 mm from the goal. SNOPT's derivative check (Verify level 3) finds nothing; tighter optimality tolerances only reach ≈19 mm ("current point cannot be improved"). Its rigidity inequalities are squared errors, zero with zero gradient at the start. The IPOPT shift (`g ≤ 0.99·c_tol`) fixes it: 2.8 mm / 1.6° in 0.017 s. `SolverOptions.shift_inequalities` (default: always with IPOPT, with SNOPT only for `rr_const`) makes this explicit; the benchmark's SNOPT runs are unshifted and reproduce Bala's results.
  - `SolverOptions.integer_options` / `numeric_options` pass extra options to the solver.
- [x] `metrics.py` ports `error_api.py` (`P_err` position error; `O_err` = `min(‖q_d + q_r‖, ‖q_d − q_r‖)/√2`, a quaternion distance). It reproduces the `p_dist`/`o_dist` columns of all 500 `in_grasp_bih` rows to 1e-16.
- [x] The benchmark baselines are built as variants `ik_rigid` and `point_contact` (unmodified `methods/in_grasp_ik_rigid.cpp`, `methods/in_grasp_point_contact.cpp`); ctest runs a smoke test for each, with its own weight preset.
- [x] `bench.py` (`python -m in_grasp.bench`): 100 goals × the five benchmark methods (method → variant + preset in its `METHODS`), records Bala's columns, `--compare` prints a markdown table against `in_grasp_bih`.
- [x] IPOPT and SNOPT results recorded below (`in_grasp_py/results/`).
- [x] Tests: `tests/test_snopt.py` (skipped without SNOPT): Bala's rows reproduced goal for goal (relaxed-rigidity to 1e-6, ik-rigid to 0.5 mm), `rr_const` with and without the shift, extra options reach SNOPT.

**Accept:** success rate and median P_err/O_err per method fall within the agreed tolerance of `in_grasp_bih`. **Met (2026-11-03)** with SNOPT for all five methods (table below). Tolerance (implemented in `bench.py`, accepted 2026-11-03): medians within ±10% or ≤2 mm / ≤0.02 (O_err units) absolute, whichever is looser; success rate (P_err < 1 cm) within 10 points. With the demo time limit, the `_rr_const` median solve is ≤0.5 s (IPOPT: 0.14 s, M3).

**Run:**
```bash
conda activate ihm && bash in_grasp_py/scripts/build_snopt.sh     # SNOPT into ~/.local/opt/snopt7
conda activate ihm && bash in_grasp_py/scripts/install_ppnf.sh   # the pagmo plugin, then pip install -e again
conda run -n ihm python -m in_grasp.bench --solver snopt --out snopt.csv   # ~2.5 min
conda run -n ihm python -m in_grasp.bench --out ipopt.csv          # IPOPT, ~15 min
conda run -n ihm python -m in_grasp.bench --compare snopt.csv
```

**Findings:**
- **SNOPT vs Bala's SNOPT results** (`in_grasp_py/results/bench_snopt_2026-11-03.csv`; ours / `in_grasp_bih`): all within tolerance.

  | Method | n | Success (P_err < 1 cm) | Median P_err (mm) | Median O_err | Median time (s) |
  |---|---|---|---|---|---|
  | relaxed-rigidity | 100 | 100% / 100% ✓ | 1.5 / 1.5 ✓ | 0.0051 / 0.0051 ✓ | 0.01 / 0.25 |
  | relaxed-position-orientation | 100 | 100% / 100% ✓ | 1.4 / 1.4 ✓ | 0.0050 / 0.0050 ✓ | 0.01 / 0.26 |
  | relaxed-position | 100 | 100% / 100% ✓ | 1.6 / 1.6 ✓ | 0.0042 / 0.0042 ✓ | 0.02 / 0.43 |
  | ik-rigid | 100 | 48% / 49% ✓ | 10.2 / 10.2 ✓ | 0.0478 / 0.0475 ✓ | 0.29 / 4.27 |
  | point-contact | 100 | 2% / 2% ✓ | 28.3 / 27.1 ✓ | 0.1381 / 0.1394 ✓ | 0.75 / 14.53 |

  **Goal for goal**, P_err agrees with Bala's within 0.5 mm on 100% / 100% / 99% of goals for relaxed-rigidity / -position / -position-orientation (correlation 1.000; on the tested rows to ~1e-17, i.e. bit for bit), 91% for ik-rigid (0.998), and 11% for point-contact (0.85; most of its solves end at SNOPT's iteration limits, INFO 31/32, so the end point depends on the path). This also confirms the method → variant mapping (`rr_cost` for the relaxed methods) and the shell port.
- **Speed:** SNOPT plans a relaxed-rigidity goal in 0.01 s median (p90 0.7 s, max 0.74 s) against Bala's 0.25 s (p90 13 s); the ≈13 s tail is gone.
- **IPOPT vs Bala's SNOPT results** (`in_grasp_py/results/bench_ipopt_2026-11-03.csv`; ours / `in_grasp_bih`; ✓ = within the proposed tolerance):

  | Method | n | Success (P_err < 1 cm) | Median P_err (mm) | Median O_err | Median time (s) |
  |---|---|---|---|---|---|
  | relaxed-rigidity | 100 | 100% / 100% ✓ | 1.3 / 1.5 ✓ | 0.0050 / 0.0051 ✓ | 0.32 / 0.25 |
  | relaxed-position-orientation | 100 | 100% / 100% ✓ | 1.4 / 1.4 ✓ | 0.0049 / 0.0050 ✓ | 0.32 / 0.26 |
  | relaxed-position | 100 | 100% / 100% ✓ | 1.8 / 1.6 ✓ | 0.0047 / 0.0042 ✓ | 0.60 / 0.43 |
  | ik-rigid | 100 | 42% / 49% ✓ | 12.6 / 10.2 ✗ | 0.0462 / 0.0475 ✓ | 3.84 / 4.27 |
  | point-contact | 100 | 2% / 2% ✓ | 38.2 / 27.1 ✗ | 0.1593 / 0.1394 ✓ | 2.60 / 14.53 |

  The three relaxed-rigidity methods already reproduce the published numbers with IPOPT. The two baselines come out worse than Bala's: IPOPT ends most of their solves with `Maximum_Iterations_Exceeded` or `Error_In_Step_Computation` (ik-rigid: 55 × -1, 36 × -3; point-contact: 46 × -1, 40 × -3), and more iterations don't help (3000 instead of 500 on 5 goals: same errors, 6× the time). They are the main thing the SNOPT run has to settle.
- **Timing tails:** Bala's p90 planning time is ≈13 s for every method (the "≈15% of solves hit ≈13 s" risk); ours is ≤3.2 s for the relaxed methods and ≤4.0 s for the baselines (max 4.6 s). The medians are close (his include ROS service overhead).
- **IPOPT statuses on `rr_cost`:** as in M3, many solves end with -3 / -1 yet all 300 relaxed-method plans are feasible and accurate; `solver_status` is not a success signal for IPOPT on these problems.

### M6 Polish (1–2 d)
- [x] README quickstart: create the env, build, and run the demo. `in_grasp_py/README.md` is reorganised around use (quickstart, demo, Python API, benchmark, SNOPT, replay, C++ core, layout).
- [x] One-command launch: console scripts `in-grasp-demo` (the live demo; `--replay` for the replay viewer) and `in-grasp-bench`. A clean `pip install` takes ~20 s on 16 cores.
- [x] All tests green: pytest 85 passed (with SNOPT), ctest 9/9 (with `IN_GRASP_SNOPT_LIB`). This doc's [Known limitations](#9-known-limitations) is current.
- [x] Version 0.1.0; tag `in-grasp-py-v0.1` (local, not pushed).

### M7 Object placement in the viewers (~1 d)
Bala's object frame has no geometry behind it: `T_obj(0) = FK_thumb_tip(q0) · [R_thumb_tip(q0)ᵀ | D]`, i.e. the thumb tip plus D, with the palm's orientation (the initial-pose RPY is ≈0 in every row; checked to 0.0 mm). The object's real orientation in the hand was never stored, and `object_centroids.csv` is a marker → centroid table (`in_grasp_pipeline.py:411-420`). Centring the YCB mesh on that frame (M1) is wrong for long objects: for the spatula the contact fingertips were 80–122 mm from its surface.
- [x] `sdf.py`: cached signed-distance grids of meshes (distance from dense surface samples, sign from a filled 2 mm voxelisation, so the holed Jello and Tuna scans work; median error 0.01–0.04 mm vs trimesh).
- [x] `fit_objects.py` (`python -m in_grasp.fit_objects`): per grasp (21: two per object, plus a Fork variant in `relaxed-position.csv` whose middle joint 1 differs by 0.1 rad), least-squares fit of the mesh pose in the object frame: contacting tip spheres (12 mm, `allegro.urdf`) touch the surface, no hand collision primitive penetrates, the mesh centroid weakly near the frame origin; 48 random starts. Results in `src/in_grasp/object_placements.json`.
- [x] `objects.mesh_placement(name, grasp)` replaces `OBJECT_CORRECTIONS`; both viewers use it, and the replay "Object alignment" sliders edit it (they print a `mesh_pose` for the JSON).
- [x] Residuals, close-up screenshots of every grasp, tests (`tests/test_objects.py`: every goal of the four sets has a placement; contact ≤ 3 mm, penetration ≤ 2 mm).

**Findings:**
- All 21 fits: contacting fingertips on the surface within 0.25 mm, no hand collision primitive inside the mesh (0.0 mm). The mesh centroid lands 0–2 mm from Bala's frame origin for Banana, Fork, Screwdriver and Spatula, but 11–45 mm away for Apple, Orange, Jello, Tuna, Lego and Plane: their recorded grasp joints put a fingertip within about a centimetre of D, so the "centroid" can't be there (the joints look like rounded commanded values).
- Close-ups: the spatula and fork are now pinched at the neck by the fingertips with the blade / handle pointing away (before, the spatula ran through the palm); the plane is YCB's assembled toy airplane (26 cm), held at the fuselage.
- The placement is a plausible fit, not ground truth: the real object orientation in the hand was never recorded, so rotations that keep the three contacts and avoid the hand are equally valid; the weak centroid prior picks one.

### M8 Finger gaiting (~2–3 wk)
> **Superseded by M9 (2026-11-04).** The port fidelity audit (M9) found that this milestone changed his methods (G3, G4) and compared against misread recordings (every recorded state holds the final targets) and the wrong servers (his recorded runs most likely came from his C++ servers). Findings below that compare with his runs (G2 first-iteration reach, G3, G4) are invalid. G0's loader (now de-aliasing the targets), G1 and G2 stay as the port of his 2018 relocation.

Port of Bala's regrasp planner (ICRA 2018, *Geometric In-Hand Regrasp Planning: Alternating Optimization of Finger Gaits and In-Grasp Manipulation*), keeping his formulations and collision method (decision log, 2026-11-03):
- the gait loop `grasp_gaits/python/automated_gait_planner.py` (relocate fingers [0,1,2,3] toward target contacts, contacts = nearest mesh vertex, stop below 1 cm, SVD rigid fit with 0.08 translation scale, in-grasp move, ≤10 iterations);
- finger relocation as his hardware-tested 2018 trajectory problem (`git show 15c9c78:finger_relocation/src/problem/finger_gait.cpp`, shell `fg_server.cpp`) with its FCL collision (`fcl_ccheck::handEnv` from `in_hand_collision_lib@15c9c78`: URDF link primitives vs an octree of the object);
- the contact-target in-grasp step (`in_grasp_manipulation/python/in_grasp_sd_server.py` + `cost_relaxed_rigid_gait.py`: target contacts pulled into the fingers' reachable workspaces, relaxed rigidity).

Checkpoints: G0 ground truth (his 20 usable recorded runs `grasp_gaits/python/svd_r_*.p`, frames, collision-wrapper sources), G1 FCL collision layer, G2 finger relocation, G3 contact-target in-grasp, G4 gait loop, G5 viewer (`in-grasp-demo --gait`), G6 validation against his runs.

**G0 Ground truth: done (2026-11-03).**
- [x] `gait_data.py` reads his recorded runs without ROS (`load_gait_run`, `available_gait_runs`): Python 2 genpy pickles, read with small message stand-ins. 20 of the 25 `svd_r_*` runs are usable (banana, mustard_bottle, soft_scrub = YCB bleach cleanser, sugar_box; the pringles chips can mesh isn't in the workspace).
- [x] Frames match ours: FK of the recorded joints with `allegro.urdf` puts the fingertip frames on the recorded contacts (median < 0.5 mm, max 5.2 mm on a few thumbs), and the contacts lie on the YCB `google_16k` mesh at the recorded object pose (< 0.5 mm). His "contact" is the fingertip frame origin (our tip-sphere centre) on a mesh vertex; there is no tip radius in the gait code.
- [x] Every run alternates relocation steps that move one finger's joints with an in-grasp step that moves the object and all joints, as `automated_gait_planner.py` does. The finger order is per run: [0,1,2,3], but [3,2,1,0] for sugar_box (the script at HEAD hard-codes [0,1,2,3]), so the port takes the order as a parameter.
- [x] His baseline on the 20: 12 stopped below 1 cm (banana 5/5, soft_scrub 4/5, sugar_box 2/5, mustard_bottle 1/5); 8 hit the 10-iteration cap.
- [x] `ll4ma_collision_wrapper` at its 2018-04-12 commit `391e5e6` (the version his 2018 relocation used) fetched from Bitbucket for the port: `libs/fcl/collision_checker` (FCL + octomap; ROS only in its header), `pcl_add/pcl_eigen_conversion` (binvox → octree via PCL). Its `package.xml` declares no license (`TODO`).
- Tests: `tests/test_gait_data.py`.
- **Recorded contacts are as his loop last read them** (found in G5): the contacts stored with each state are the start's, then from each in-grasp state on the ones read just before that in-grasp move (not moved with the object). They match a state's joints only at the start; the final errors are for the final joints (recomputing the nearest vertices reproduces them exactly). The G3 test fixture used the stale ones until G4/G5.

**G1 Collision layer: done (2026-11-03).**
- [x] Vendored Bala's 2018 FCL collision layer without ROS (provenance and every change in `cpp/third_party/ll4ma/README.md`): `fcl_ccheck::handEnv` (`in_hand_collision_lib@15c9c78`) on `ll4ma_collision_wrapper@391e5e6`'s `collisionChecker` (URDF collision primitives → FCL shapes; object binvox → octomap octree → FCL boxes; libccd signed distance, negative when penetrating). Static library `ll4ma_collision`; Python access through the new module `in_grasp._finger_gait` (`HandEnv`) and `in_grasp.collision.HandCollision`.
- [x] conda-forge `fcl` 0.7 and `octomap` 1.10 added to the env and `environment.yml` (the install only added fcl, libccd-double and octomap).
- [x] `binvox.py` replaces Patrick Min's `binvox` tool: cells on the octree's 2 mm lattice (his `handEnv(0.002)`), occupied when the cell centre is inside the mesh, in the layout his loader reads. Cached under `~/.cache/in_grasp/binvox/`.
- [x] The collision links are his 2018 server's 12 (`BALA_LINKS`), including `thumb_link_2` listed twice (so `thumb_link_3` is never checked), as he had it.
- Tests (`tests/test_collision.py`): sphere-to-cube distances to 1 mm, penetration negative, and on his banana run the fingertip spheres penetrate by their 12 mm radius (his contact model puts the tip frame on the surface).

**Findings:**
- **FCL version semantics:** the 2018 FCL returned nearest points in each object's frame and his code transformed them to the world frame; FCL ≥ 0.6 already returns world-frame points, so the transform is removed (otherwise the points are off by one object transform, which would corrupt his collision gradients `sign(d)·J·(p2 − p1)`).
- **Two octomaps:** the first pip build found ROS 2 Humble's octomap 1.9 (`/opt/ros/humble/share/octomap`) through CMake's package registry while FCL links the env's 1.10; the module loaded both and aborted with a double free at exit. CMake now prefers `$CONDA_PREFIX` and ignores the package registry; an existing `_skbuild/` cache needs `CMakeCache.txt` deleted once.

**G2 Finger relocation: done (2026-11-03).**
- [x] His 2018 problem vendored verbatim (`finger_relocation/src/problem/finger_gait.cpp`, `point_jacobian.cpp`, header @15c9c78) with his pagmo adapter `trajectory_optimization.hpp`, `SPARSE_GRADIENT=true` as his server.
- [x] `cpp/finger_relocation.{hpp,cpp}`: port of his 2018 `fgPlanner` (`fg_server.cpp@15c9c78`): `robotKDL` on the 12 collision links + `urdfParser()`, `handEnv(0.002)`; per request: speed limit 0.2 rad/step (100.2 for T < 3), collision state at the start, `c_tol` 1e-4, his seeding (start repeated, a previous trajectory, or interpolation toward its point 1), output with the other fingers at their start. SNOPT with the plugin's defaults as he had (plus a time limit / explicit extra options); IPOPT with the inequality shift. Shell fixes: request validation, start clamped to the bounds, missing binvox reported instead of `exit()`.
- [x] `in_grasp._finger_gait.FingerRelocator`, Python `relocation.FingerRelocation` (shared solve lock, `SolverOptions`, `RelocationResult` with `converged` / `status_text`).
- Tests (`tests/test_relocation.py`): on the start of his banana run, SNOPT relocates fingers 0 and 3 feasibly toward their targets, the finger's links stay clear of the object in the middle of the motion, the tip ends in contact, the other fingers don't move; validation; IPOPT returns.

**Findings:**
- **FCL 0.7 EPA crash:** with signed distance enabled, libccd's EPA segfaults (`ComputeVisiblePatchRecursive`) when a 2 mm octree box lies entirely inside the fingertip sphere, which his contact constraint produces on purpose (the tip frame on the surface). The pairwise signed distance is now the distance when separated and minus FCL's analytic / SAT penetration depth when colliding.
- **Speed:** a banana is ~9,600 octree boxes; checking every box per link made each SNOPT evaluation take seconds (60 s time limits hit). Visiting boxes in order of their AABB lower bound gives the same minimum; relocations now take 0.4–23 s with SNOPT.
- **Representation:** his signed distance is a minimum over individual voxel boxes, so penetration saturates near the tip radius (≈ −12 mm however deep the tip centre is), and distances outside curved surfaces are 1–2 mm short (the nearest part of a voxelised surface is a protruding corner). Both are properties of his method, kept.
- **First-iteration reach** (banana run 0, T = 10, SNOPT): tips end 15.5 / 38.5 / 73.9 (infeasible) / 23.5 mm from their targets, from 27.5 / 37.8 / 39.9 / 91.1 mm; his recorded single-configuration relocations (no collision) reached 13.8 / 18.1 / 26.8 / 26.2 mm. The targets are the final regrasp contacts, so partial reach per iteration is expected; the comparison over whole gaits is G6.
- **IPOPT** doesn't converge on his relocation (wall-time limit on every finger): his constraints accumulate absolute violations, which suits SNOPT's SQP but not an interior-point method.

**G3 Contact-target in-grasp: done (2026-11-03).**
His gait-time in-grasp solver (`in_grasp_manipulation/python/in_grasp_sd_server.py` + `cost_relaxed_rigid_gait.py`, pyOpt SNOPT via `traj_opt.py` / `pyOpt_wrapper_manipulator.py`): variables = the joint trajectory within joint limits, ±10.1 rad/step speed constraints; per-step cost = squared relaxed-rigidity terms (`wr`, `wo` from hard-coded weights `[100, 10, 0.1, 0, 50]`, divided by T); final cost = L1 rigidity + `wp` × the L1 distance from each target contact (carried by the object) to the nearest point of finger k's reachable-workspace mesh, counted only where trimesh's `signed_distance > 0` (trimesh: positive *inside*) and only if more than 2 targets qualify. The "gradients" given to SNOPT are pseudo-inverse-Jacobian steering directions (including an SVD pose correction), not derivatives of that cost.
- **Workspace meshes:** his server loads `cvx_index`, `poisson_middle`, `poisson_ring`, `poisson_thumb`. The first three have inverted normals (negative volume); today's trimesh then reports their interiors as outside, the 2017 trimesh's ray-parity test did not. As written, with the 2017 sign, the term penalises targets *inside* a workspace by their distance to its boundary.
- **What his recorded runs did:** over his 143 recorded in-grasp steps (20 runs), with the targets carried by the object, the targets inside their finger's workspace went 144 → 146 (of 572) and the summed distance of outside targets went from a median 39.2 to 49.8 mm, decreasing in only 49% of steps. So in his runs the in-grasp step did not systematically bring targets into reach; the gaits converged through the relocations.
- Porting it as written would reproduce that. **User's decision: port it with the intent fixed.**
- [x] `cpp/contact_in_grasp.{hpp,cpp}` (pagmo problem in `in_grasp._finger_gait`), Python `contact_in_grasp.ContactInGrasp`: his variables, bounds, ±10.1 rad/step constraints, per-step and final relaxed-rigidity terms (finger position in the thumb frame, the y orientation component), weights `[100, 10, 0.1, 0, 50]` with `wr`, `wo` divided by T, the object rigid with the thumb, his seed (start repeated) and his SNOPT option (`Iterations limit` = 50). **Changed:** the workspace term is `wp` × the L1 distance from each target *outside* its finger's workspace to that workspace's surface (no "more than 2" condition, which only served his SVD steering), on signed-distance grids of his four workspace meshes (`sdf.py`; the sign comes from a filled voxelisation, so the inverted normals don't matter); gradients are central differences of the actual cost, per time step (the cost is a sum of per-step terms).
- Tests (`tests/test_contact_in_grasp.py`): on his banana run before its first in-grasp step, SNOPT and IPOPT both bring the targets' summed workspace distance below 60 % of the start (50.4 → 20.1 mm SNOPT, → 0.0 mm IPOPT), feasibly, with the object rigid with the thumb.

**Findings:**
- With his `Iterations limit` of 50 (minor iterations), SNOPT always stops at the limit (INFO 31) after 0.03–0.1 s, partway: e.g. 50.4 → 20.1 mm (banana), 49.3 → 0.2 mm (mustard), 53.9 → 26.1 mm (sugar box). IPOPT runs longer (0.7–1.8 s) and gets further (→ 0.0, 0.0, 22.6 mm) but ends with `Error_In_Step_Computation`.
- His light rigidity weights let the fingers slide relative to the thumb by up to ~20 mm (finger–thumb distance) while the object moves; that is his weighting, kept.
- Building the four workspace grids (4 mm, 12 cm margin) takes ~50 s once; they are cached.

**G4 Gait loop: implemented, convergence open (2026-11-03).**
- [x] `gait.py` (`GaitPlanner`, `GaitPlan`): port of `automated_gait_planner.py`'s loop: relocate fingers in a given order (his runs: [0,1,2,3], sugar_box [3,2,1,0]) toward their targets (G2), contacts = the mesh vertex nearest each fingertip (reproduces his recorded contacts exactly), stop when all are within 1 cm, otherwise the in-grasp step (G3) on fingers [0,1,2,3] (his `f_index`), targets carried with the object, at most 10 iterations.
- [x] User's choices after the first attempt (decision log): the in-grasp step's target term pulls each target to where its finger touches the object (the intent of his unused SVD rigid fit); relocation is two-stage (a T = 1 solve, then T = 10 from the joint-space line to its end).
- [x] `reject_failed_relocations` (off by default; his loop applied every result): keep a finger in place when its relocation ends infeasible or farther from its target than it started.
- [x] `gait_bench.py` (G6 runner): `python -m in_grasp.gait_bench --out … --jobs N`, `--compare`; his outcomes next to ours.
- Tests: `tests/test_gait.py` (one iteration's mechanics, the guard), `tests/test_gait_bench.py`.
- **Does not converge yet** on his banana run 0 (his: 6 iterations, 85 s, final [0.1, 0.0, 2.3, 5.3] mm):

  | relocation | in-grasp target term | result |
  |---|---|---|
  | T = 10 (cold) | workspace (G3) | 3 iterations in 548 s, [23.2, 38.0, 33.4, 9.3] mm |
  | T = 1 | workspace (G3) | stalls at [6.2, 26.3, 29.4, 7.9] mm from iteration 2 (the step stops once targets are inside the coarse workspace meshes) |
  | T = 1 | contacts | 10 iterations, 641 s, final [11.5, 18.8, 23.4, 4.8] mm; errors oscillate (best [7.7, 29.7, 15.1, 5.6]) |
  | two-stage T = 10 | contacts | 10 iterations, 3497 s, final [21.7, 7.1, 22.2, 22.1] mm; oscillating 5–45 mm per finger |
  | two-stage T = 10 + guard | contacts | 10 iterations, 2541 s, final [10.7, 8.5, 17.7, 9.8] mm |
  | T = 1 + guard | contacts | 10 iterations, 396 s, final [7.7, 13.9, 18.5, 4.8] mm; plateaus from iteration 2, most relocations rejected |

- **Why: his 2018 relocation problem.** Its collision constraint per time step is the *sum of violations* (`Σ|s_d|` over violating links), which is 0 with a zero "gradient" everywhere feasible, so at every feasible point SNOPT sees an active constraint with no gradient; the supplied gradients are steering directions `sign(s_d)·J·(p₂−p₁)`, not derivatives. About 40 % of relocations end at SNOPT INFO 3/13/32/41, some infeasible, some feasible but farther from the target than they started. The latter happen when the start violates his final-step constraints (tip in contact, links 1–2 clear): the in-grasp step lets fingers slide up to ~20 mm relative to the thumb (his weights), so a finger can leave contact or sink in. Relocations take 0.1–165 s.
- **His recorded runs didn't use that problem.** `automated_gait_planner.py` called `/regrasp_planner/relocate_finger` (`RelocateFingerKin`), served by `grasp_gaits/python/relocate_finger_kinematic_server.py`: a single configuration minimising the L1 distance from the fingertip to the target with SNOPT, subject only to a "stability" constraint (thumb y within 1 mm of the index/middle tips' mean y); no collision, no contact, the object mesh unused. His fingers pass through the object.
- **Proxy check** (plain fingertip IK, no collision, without his stability constraint): banana_0 and sugar_box_0 reach every target in the first round (no in-grasp move needed); mustard_bottle_0 and soft_scrub_0 don't converge in 10 iterations (his: 8 and 6). So his stability constraint is what made his loop need in-grasp moves, and a like-for-like G6 comparison needs his kinematic relocation.
- **User's decision:** his kinematic relocation (as in his recorded runs) in the loop, with his 2018 problem planning each finger's motion for the viewer.
- [x] `cpp/kinematic_relocation.{hpp,cpp}`, `relocation.KinematicRelocation`: port of `relocate_finger_kinematic_server.py` with his cost, constraint, gradients (as written, not the derivatives of his functions) and SNOPT option (`Iterations limit` 1000); SNOPT's final point returned whatever the outcome, as his server did. Shell fix: only the finger's 4 joints are variables (his 16 had derivatives only for those; under IPOPT the others drifted). Tests: `tests/test_kinematic_relocation.py`.
- **It doesn't reproduce his recorded relocations under SNOPT 7.5.** Every recorded start violates his 1 mm stability bound (by 0.8–67 mm; it never held in his runs either, his recorded steps end at 2–67 mm), and his constraint gradient is exactly zero at the start (it scales with the tip's displacement). SNOPT 7.5 goes elastic and immediately reports the infeasibility minimised (INFO 13) without moving the finger; his SNOPT (via pyOpt, 2017) kept reducing the cost: his index went 27.5 → 13.8 mm, his ring (which the constraint doesn't involve at all) 39.9 → 26.8 mm. SNOPT's elastic-mode logic changed repeatedly in 2013–2015 (its ChangeLog), and sweeping `Elastic weight` (10⁵ … 10⁻²) doesn't reproduce his steps either (median joint difference 0.4 rad).
- **Proxy:** a plain fingertip IK (his cost; no stability constraint, no collision) in the loop converges on 4 of the 20 runs (banana_0, sugar_box_0 in the first round without any in-grasp move; mustard_bottle_1, sugar_box_4), against his 12; the same with the G3 workspace term. With an exact IK the remaining errors sit with fingers whose targets are out of reach, and the in-grasp step (his weights, 50 iterations) barely moves the object (10 iterations in ~0.2 s).
- [x] `ContactInGraspRequest.target_term` / `GaitPlanner(target_term=…)`: `"contacts"` (default) or `"workspace"` (the G3 term), to compare the two.
- Asked the user how to proceed.

**G5 Viewer: done (2026-11-03).**
- [x] `viz/gait.py`, `in-grasp-demo --gait [--run banana_0]`: plays his recorded runs (each recorded single configuration interpolated from the previous one) with the targets (green, riding with the object) and fingertips (orange), a caption per segment and his per-iteration error table; "Plan this run" plans the selected run with the ported loop on a background thread (relocation T and iteration cap selectable) and plays the plan. `HandScene.set_object` takes any mesh.
- Tests (`tests/test_viz_gait.py`): recorded frames hit every recorded state; planned frames carry the targets with the object; the GUI's run, source and plan controls (planning stubbed).

### M9 Faithful gait port (~2–3 wk; checkpoints F0–F8)
Goal (user, 2026-11-04): bring his code over **as is**: run it on Python 3 and pull the core out of ROS, so that it runs in viser and later in other simulators. Plan: `/home/joe/.claude/plans/make-a-high-level-whimsical-duckling.md`.

#### Port fidelity audit (2026-11-04)
**Faithful (M0–M7, the relaxed-rigidity in-grasp planner).**
- His method sources are compiled unmodified. His service handler is ported line for line (`cpp/planner.cpp` vs `in_grasp_server.cpp`).
- The vendored ll4ma pieces differ only as their README lists.
- SNOPT reproduces his benchmark; relaxed rigidity matches bit for bit.
- Environment changes, all necessary: tf math copy, file-based `robotKDL`, upstream pagmo/ppnf + shim, matrix poses, MUMPS on one thread, timing.
- Shell fixes: finger offsets by id (toggle `legacy_finger_offsets`), seed clamped to bounds, request validation.
- Additions: IPOPT, presets, `plan_two_stage`, warm start, viewers, M7 placements (viewer only).

**To fix in M0–M6 (F2).**
1. Every variant gets his *benchmark* SNOPT options (rr_cost server, 2019-07). His rr_const server used `Scale option 0`, `Verify level -1`, `Time limit 5`, `Function precision 1e-10`, so "rr_const stalls unshifted" (M5) was never tested with his rr_const options.
2. `shift_inequalities` also tightens SNOPT's feasibility tolerance to 1e-6 (ppnf reads it from `c_tol`).
3. IPOPT is the default solver everywhere, contrary to "SNOPT stays primary".
4. Population seed 0 instead of random (matters only with `initialize_opt=False`).

**M8: what went wrong.**
- **Misread recordings (our bug).** His loop appended one shared target list to every recorded entry and moved those points in place after each in-grasp move (AGP:348-395), so every state of every `svd_r_*.p` holds the *final* targets. Our start targets were 7–40 mm off per finger on banana_0 and up to 129 mm elsewhere. Fixed in F0.
- **Wrong servers assumed.** As committed, the Python servers can't answer his committed client:
  - `relocate_finger_kinematic_server.py` returns 3 of the response's 4 fields;
  - `in_grasp_sd_server.py` reads `f_index[i].data` on an `int16[]` and crashes on `linear_finger_poses` at T = 10.

  The recorded joints never take `index_joint_2` below 0.0. That matches `in_grasp_manipulation/urdf/allegro.urdf`, which his C++ servers load, not the ll4ma URDF (−0.274) that the Python server's model loads. Likely sources (to be settled by reproduction, F6):
  - relocation: `in_hand_manipulation/src/finger_gaiting_sd_server.cpp` + `problems/finger_gaiting_fns_sd.cpp`;
  - in-grasp: one of `in_grasp_manipulation/src/old/in_grasp_{sd,dpt,gait_traj}_server.cpp` + `problems/old/in_grasp_gait*.cpp`.
- **Wrong explanation (G4).** His SNOPT was **7.5-1.4**, the same build as ours (`grasp_gaits/python/SNOPT_summary.out`, pyOpt's `SNOPTC`), so "SNOPT's elastic mode changed since 2017" is false.
- **His methods changed (removed in F1):**
  - modified in-grasp target terms (workspace "fix", pull-to-contacts, `target_term`);
  - finite-difference gradients instead of his steering gradients;
  - an SDF-grid L1 approximation;
  - `champion_x` instead of SNOPT's final point;
  - split velocity rows;
  - his 2018 trajectory relocation inside his 2017 loop, run two-stage;
  - `reject_failed_relocations`;
  - `rigid_transform` / `d_obj_pose` dropped;
  - C++ rewrites of his Python servers.
- **Kept as his 2018 component:** `finger_gait.cpp` / `point_jacobian.cpp` (verbatim @15c9c78), the `fg_server` shell port, and the FCL collision layer with its documented environment workarounds. Open fidelity notes:
  - `binvox.py` voxels make the object 0–2 mm thinner than his `.binvox`;
  - the URDF his 2018 server loaded at runtime isn't recorded.

**His dependencies, recovered** (`~/pkgs/bala_deps/`, full history; his README's `ll4ma_opt_wrapper` is gone):
- `ll4ma_opt_utils` **is** `optimization_pkg`: package name through 2017-12; `pagmo_wrapper_full.hpp`, `opt_problem_full.hpp` and `trajectory_optimization_full.hpp` 2017-09…10.
- `ll4ma_collision_wrapper` was `pcl_mesh_tools` (`convex_collision_checker`, libccd).
- `ll4ma_robots_description` was `urlg_robots_description` (hand convex-hull meshes his C++ servers load).
- `ll4ma_kdl` (2017 `robot_kdl`, Python `kdl_allegro_model`).
- His `pagmo_plugins_nonfree` fork (2017), `snopt-interface`, and `madebr/pyOpt` (full original pyOpt history; 1.2.0 = eee7d9a).
- Lost: the `reachable_cvx_*.ply` hulls of `in_grasp_dpt_server.cpp`.

#### Checkpoints
**Replan (2026-11-04, rev 2; user's choices):**
- The deliverable is his **final committed** version of each 2017 component, with the dependency revisions current at its last commit. Other revisions are built only as test fixtures.
- Reproducing his recorded runs is a **time-boxed** search over a fixed candidate list.
- His older Python in-grasp planner (producer of the stored benchmark trajectories) becomes **M10**, later.

The remaining checkpoints are P1 (his Python on Python 3), P2 (his 2017 C++ servers), P3 (provenance search + loop validation), P4 (viewer) and P5 (finalize).

**F0 Ground truth + audit: done (2026-11-04).**
- [x] `gait_data.load_gait_run` de-aliases the targets (`T_k · T_final⁻¹ · recorded`). `load_gait_input` reads his input files `r_<obj>_<i>.p` as his loop did (AGP:296-331; `mustard` names the mustard bottle).
- [x] The de-aliased start targets equal those computed from the input files to ~1e-17 on 24 of the 25 runs, pringles included.
  - mustard_bottle_1 is the exception (38 mm): its input file has the summary flattened into three entries, so his loop as committed would fail on it, and the file can't have produced that run.
- [x] This audit; the superseded decision-log rows are marked.

**F1 Deviations removed: done (2026-11-04).**
- [x] Deleted (git history keeps them; last state at 9fb9720):
  - `cpp/contact_in_grasp.*` + `contact_in_grasp.py`: the in-grasp step with changed target terms and finite-difference gradients;
  - `cpp/kinematic_relocation.*`: a C++ rewrite of his Python server;
  - `gait.py`: the loop with two-stage 2018 relocation, the guard and no `rigid_transform`;
  - `gait_bench.py` and their tests.
- [x] The gait viewer plays his recorded runs only, until F7.
- [x] Kept as his 2018 component: `relocation.FingerRelocation` (`finger_relocation@15c9c78`) and the FCL collision layer (G1/G2), no longer wired into any gait loop.

**F2 In-grasp planner fidelity fixes: done (2026-11-04).**
- [x] **Per-variant SNOPT options** (`cpp/planner.cpp`):
  - `rr_const` gets his rr_const server's options (38d1723): `Scale option 0`, `Verify level -1`, `Time limit 5` (unless `time_limit` is set), `Function precision 1e-10`, and no iteration limit or optimality tolerance.
  - `rr_cost`, `ik_rigid` and `point_contact` keep his benchmark server's options (d402741).
- [x] **SNOPT is the default** wherever its library is found: `SolverOptions`, `in-grasp-bench --solver`, and the demo's Solver dropdown. The C++ `SolverOptions` default stays `ipopt`, for builds without SNOPT. Tests that check IPOPT now say so.
- [x] **Documented:** the shift tightens SNOPT's feasibility tolerance to 1e-6, and the population seed is 0 where his server's was random.
- **Benchmark unchanged:** all five methods match `results/bench_snopt_2026-11-03.csv` goal for goal, P_err identical (100/100 each).
- **rr_const still needs the shift under SNOPT, even with his rr_const options.** Unshifted, SNOPT reports INFO 1 at the start point in 0.002 s: 1 % of the 100 goals within 1 cm, median 42.9 mm. With the shift: 100 %, 0.5 mm, 0.03 s.
  - Identical on our side: his rr_const problem source (unchanged since his server commit), his server's options, `c_tol` 1e-4, and the SNOPT build.
  - ~~Left to check: his 2017 ppnf fork and `snopt-interface`, against upstream ppnf and our shim (F5).~~ Checked in P2: both match ours, so they don't explain it. His pagmo2 fork is the remaining unchecked piece. The shift stays rr_const's SNOPT default.

**F3 pyOpt itself, with his SNOPT build: done (2026-11-04).**
- **The fork is pyOpt 1.2.0 for Python 3.** `~/pkgs/bala_deps/pyOpt` is the madebr fork at 635f120. Compared with 1.2.0 (eee7d9a) after `2to3`, docstrings stripped, the only changes in `pySNOPT` and the core classes are:
  - Python 3 / NumPy (`<>`, `xrange`, `numpy.float` → `float`, bytes file names, `IOError` → `OSError`);
  - MPI internals and an attribute rename (`h_start` → `hot_start`);
  - an `is_gradient` flag that is set and never read.

  The f2py signature file and `openunit.f` differ only in whitespace. pyOpt's f2py signatures (`snoptc`, `snmemb`, `sninit`, `snset*`, `snget*`) match SNOPT 7.5's argument lists.
- [x] **`scripts/build_pyopt.sh`** builds it into the env from a clone in `~/.cache/in_grasp/pyopt-build`. SNOPT's own 41 compiled Fortran sources go into `pyOpt/pySNOPT/source/`, as pyOpt's install instructions say. Build-copy changes, all environment:
  - only pySNOPT is compiled; the other optimizers are installed as Python packages without extensions, which their `__init__` files tolerate;
  - `SETUPTOOLS_USE_DISTUTILS=stdlib` for `numpy.distutils`;
  - gfortran 15 legacy flags;
  - `pyOpt.SNOPT` is exported, as 1.2.0's auto-import did; the fork lists only free optimizers;
  - NumPy ≥ 1.24 f2py layout for pySNOPT's character arguments: S8 arrays instead of S1 (n, 8), and byte strings for `start` / `ProbNm`. Without it SNOPT gets `nNames = 8`, and the problem name and start arrive as one letter.
- [x] **`tests/test_pyopt.py`.** TP37 through `pyOpt.SNOPT` with his kinematic server's options solves to f* = −3456, x* = [24, 12, 12], INFO 1. The summary file reads "SNOPT 7.5-1.4 (Dec 2015)", has the same "Keyword not recognized: IPRINT/ISUMM" lines as his and "Problem name SNOPT". All 17 size-independent options (tolerances, elastic weight, function precision, step limit, line search, verify / derivative level, crash, scale, …) equal those in his `grasp_gaits/deprecated/SNOPT_summary.out`.

**Run-era service definitions (2026-11-04).** The runs were recorded with the definitions from before ddbda3c, the commit that added the pickles and rewrote `RelocateFingerKin` for the 2018 collision work. Only the earlier field order fits his gait loop's positional calls:
- `RelocateFingerKin` (`grasp_gaits/srv`, at ddbda3c^): request (obj_pose `PoseStamped`, contact_pts `PointStamped[]`, f_idx, des_contact_pt `PointStamped`, js, T); response (next_contact_pt, n_js, stability_score, joint_traj). His C++ relocation server reads exactly these fields (`req.contact_pts`, `req.T`). His Python kinematic server returns 3 of the 4 response fields, which genpy rejects, so it couldn't have answered.
- `InGraspManipulationSd` (unchanged since 2017-10-16): request (init_joints, object_pose, des_contact_pts, f_index `int16[]`, T `int16`, weights, desired_object_pose); response (n_js, n_obj_pose, joint_traj). His Python in-grasp server reads `f_index[i].data`, which fails on `int16` elements.
- `GetHandContact` (`in_hand_manipulation/srv`): request (obj_pose, joint_state, f_index `Int64[]`, transform_points, initial_obj_pose); response (vertex_idx_arr, contact_pts).

So the recorded runs came from his C++ relocation and in-grasp servers (F5). His Python servers are still ported (F4), as his code, with these defects documented.

**P1 His Python gait code on Python 3: done (2026-11-05).**
- [x] **`in_grasp.bala`:** his 20 files at pinned revisions.
  - Gait loop, kinematic relocation server, contact server, in-grasp gait server with its cost / pyOpt wrapper / kinematics: repo @ddbda3c.
  - `ll4ma_kdl` model: @02a3440.
  - `pykdl_utils` / `hrl_geom`: hrl-kdl @d2f3bd1.
  - The run-era URDFs.

  Each copy is `2to3(original)` plus a committed patch (`bala/patches/`, 140 changed lines in all, two files untouched). `bala/vendor.py` rebuilds every diff from the original source; `bala/PROVENANCE.md` explains each kind of change: Python 3 / NumPy 2, package-relative imports, paths, ROS → `bala/ros.py`, no-op viz stand-ins.
- [x] **`bala/ros.py`, the in-process ROS stand-in:**
  - genpy-like messages;
  - his **run-era service definitions**;
  - calls that copy and type-check like ROS serialization;
  - Python 2 pickle loading of his files;
  - `object_models()` for his `/home/bala/object_models`.
- [x] **`in_grasp.bala_gait`:** starts his servers as their `__main__` blocks did and runs his `get_gait_plan` on `r_*.p`. `gait_data.parse_gait_record` reads its record like his. PyKDL 1.5.4 (`python-orocos-kdl`) and `urdf_parser_py` were added to `environment.yml`.
- **Findings:**
  - **Contacts.** His contact server reproduces **every contact read his loop made** in his 20 runs exactly (157 reads, ≤ 1e-9 m). The 6 start contacts that differ by up to 4.3 mm aren't reads: his loop copies them from the input files, which an earlier process wrote.
  - **His Python relocation server can't answer his loop as committed** (3 of 4 response fields). With the `fill_missing_response_fields` shell fix it runs, but in 0.003 s (SNOPT INFO 13), and its joints differ from his recorded steps by 0.3–0.8 rad.
  - **His Python in-grasp server can't either.** It reads `f_index[i].data` of an `int16[]`; with the `f_index_as_int64` shell fix it fails on his `linear_finger_poses` at his loop's T = 10, and runs only at T = 1. So his loop can't complete with his committed Python servers (tested).
  - His `rigid_transform` returns a quaternion with squared norm 1.0016 for banana_0's first in-grasp step: his SVD fit, kept.
- Tests: `tests/test_bala_port.py` (provenance check, no real ROS imports, the stand-in's genpy/serialization contract, contact reproduction, his servers' documented failures).

**P2 His final committed 2017 C++ gait servers: in progress (2026-11-05).**
- [x] **Dependencies vendored ROS-free** under `cpp/third_party/bala2017/`, with the same patch-checked provenance as P1 (`bala/vendor.py` covers the C++ files):
  - **`optimization_pkg` @4936713:** problem and wrapper headers; `trajectory_optimization_full.hpp` now includes the `opt_problem_full.hpp` declaration his problem files compile with.
  - **`pcl_mesh_tools` @9e52e83:** the libccd convex checker and its PCL helpers. ROS services, publishers, tf, the segmentation client and the PCL viewer are disabled with `#if 0`; rviz publishing is commented out, and `publish_robot_objects`, which his problems call, is a no-op.
  - **`robot_kdl` @990f089:** tf → `ll4ma_compat`; the `NodeHandle` constructor disabled.
  - PCL 1.15 (conda-forge) added to the env.
- **Pins corrected:**
  - `pcl_mesh_tools` is pinned at 9e52e83, not 38abd65. His final sources call `check_collisions(r_poses, link_idx)`, `check_self_collisions` and `add_obj_cloud(file, pose)`, which first appear at 9e52e83 (2017-11-20); his October build used uncommitted checker code.
  - His gait problems need the 2017 `robot_kdl`: they call `getFKEigen` (29 times), which the vendored 2022 version lacks.
- [x] **libccd @5677d38, vendored and built single precision.** His install script cloned libccd master (Dec 2017) and built it with defaults, which libccd's CMake makes **single precision**. It is a hidden static library, so it never mixes with the env's `libccd-double` that FCL uses. `-DBALA2017_CCD_DOUBLE=ON` builds the other variant for P3.
- [x] **His gait problems compile unmodified** from their original locations (`bala2017.cmake`, c3a8882): the relocation problem and both in-grasp problems. `cpp/third_party/bala2017/README.md` gives the pins and what the patches change.
- **His final servers start from random points.**
  - The relocation server solves a single configuration (`t_steps = 1`; `Iterations limit 100`, `Linesearch tolerance 0.1`, `c_tol` 1e-2) from `pagmo::population pop{prob, 1u}`: one random individual within the finger's joint limits, unseeded.
  - Of the in-grasp candidates, `in_grasp_sd_server` (T = 1) seeds from the current joints and is deterministic. `in_grasp_gait_traj_server` (T = `req.T`) and `in_grasp_dpt_server` (T = 1) start from random populations (their `set_xf` is commented out).
  - So his recorded relocation steps can't be reproduced step for step by any candidate, including the one that produced them. **P3 is statistical** (user's choice, 2026-11-05). It compares many seeded starts per step, plus loop-outcome statistics; the deterministic sd in-grasp server is checked exactly.
- [x] **His relocation server** (`finger_gaiting_sd_server.cpp`):
  - **Shell:** `cpp/gait2017_relocation.cpp` ports its ROS shell line by line. `main()` becomes the constructor, and `finger_gait_call()` becomes `plan(request, seed)`. `evaluate(request, x)` returns his problem's fitness at given joints.
  - **Module:** `in_grasp._gait2017_relocation`.
  - **Python:** `in_grasp.gait2017.RelocationService` registers it as `regrasp_planner/relocate_finger`, filling only `n_js` in the response, as his server did. `bala_gait.RELOCATION_SERVERS["cpp"]`.
  - **Inputs:**
    - the 2017 `allegro.urdf`;
    - his hand convex-hull vertex clouds (`ll4ma_robots_description@a3f4eff`, byte-identical);
    - the object cloud. YCB `nontextured.ply` stands in for his missing `vertices.ply`.
  - **Seeds:** unseeded by default, as his was. A `seed` makes a server's calls reproducible.
- **Findings:**
  - **His final relocation problem has its constraints switched off.** His threshold `{0.02, -1.0}` makes `inEqConstraints` return zeros. It minimises |target − FK(q)| + 0.5·|FK(q) − FK(q₀)|, the second term counting only when the tip moves more than 2 cm. Its gradient is that of the squared distance (−2Jᵀe), so SNOPT often ends with INFO 3 or 31 (his method, kept). The object cloud and the contacts don't affect it.
  - **His recorded relocations are this problem's optima.** Over the 620 relocation steps of his 20 runs, with 20 random starts each:
    - his recorded joints score within 1e-4 of our median cost on 540 steps (87 %);
    - they score within the range of our starts on 605;
    - 3 score lower than our best, and 12 higher than our worst.

    The joints themselves differ. A finger has 4 joints for a 3-D target, so the optimum is a curve, and the random start picks a point on it. A start comes within 1e-3 rad of his joints on 177 steps. P3 examines the 15 outliers.
  - **A shell bug found while porting, fixed.** Copies of a `robotKDL` share FK/Jacobian solvers that reference the original's chains. When the original went out of scope before the solve, the index-finger FK read freed memory and returned zero. The shell now keeps it alive through the solve, as his function did. A test checks FK against PyKDL for every finger.
- Tests: `tests/test_gait2017.py`:
  - FK consistency for every finger;
  - his recorded costs reached on banana_0;
  - seeded reproducibility, with only the relocated finger moving;
  - his loop with the C++ relocation server gets through the first round, then stops in his Python in-grasp server at T = 10.
- [x] **His in-grasp servers** (`in_grasp_{sd,dpt,gait_traj}_server.cpp`):
  - **Shell:** `cpp/gait2017_in_grasp.cpp` ports his three near-identical files as one, compiled once per server against the problem that server linked. sd and dpt link `in_grasp_gait.cpp` (T = 1); gait_traj links `in_grasp_gait_traj.cpp` (T = `req.T`).
  - **Modules:** `in_grasp._gait2017_in_grasp_{sd,dpt,gait_traj}`.
  - **Python:** `gait2017.InGraspService` registers one as `in_hand/primitive/in_grasp_manipulation`. `bala_gait.IN_GRASP_SERVERS["cpp_sd" | "cpp_dpt" | "cpp_gait_traj"]`. `run_his_loop` takes options for each server (seed, hulls, fixes).
  - **Object clouds:** his sd and gait_traj servers load the banana's cloud whatever the object; dpt reads `/obj_name`. Kept as committed; his in-grasp problems don't read it.
- [x] **Reachable-workspace hulls reconstructed** (`gait2017.reachable_hulls`). All three in-grasp servers load four hulls, `reachable_cvx_{index,middle,ring,thumb}.ply`, which are lost. The sd/dpt problem (`in_grasp_gait.cpp`) takes the desired contacts' signed distances to them; gait_traj's (`in_grasp_gait_traj.cpp`) has that term commented out in both cost and gradient. Two of his hulls survive in `grasp_gaits/data/robot_models` (2017-08-28):
  - `cvx_index.ply` is exactly the convex hull of `poisson_index.ply` (607 vertices, ≤ 1e-5 m apart: ASCII rounding);
  - `cvx_thumb.ply` is the hull of `voxel_thumb.ply` scaled by 0.9 about the palm origin.

  Recipes:
  - **`poisson`** (default): hull(poisson_f). These are the convex versions of the workspaces his Python in-grasp server used (`cvx_index`, `poisson_middle/ring/thumb`).
  - **`voxel_0.9`:** 0.9·hull(voxel_f).
  - **`surviving`:** his two files, plus poisson hulls for middle and ring.

  Every in-grasp service records its recipe. P3 compares them.
- **Findings:**
  - **Which problem each server linked** comes from his CMake history:
    - 2017-09-08: sd enabled, linking `in_grasp_gait.cpp`.
    - 2017-09-10: replaced by dpt (`in_grasp_reachable_server`), still linking `in_grasp_gait.cpp`.
    - 2017-09-11: gait_traj added.
    - From then to 2018-01, all three are commented out. The commented dpt line later names `in_grasp_rr_const.cpp`, so the build behind his runs isn't in git.
  - **As committed, only gait_traj runs.**
    - The sd shell doesn't link. Its wrapper (`pagmo_wrapper.hpp`) calls `sparse_gradient` / `gradient_sparsity`, which his final `in_grasp_gait.cpp` comments out. It is built with the full wrapper instead (a marked build fix).
    - sd and dpt pass `c_tol` vectors of size 0 and 2 for a problem with 1 constraint, which pagmo rejects in `set_c_tol`. Tested.
    - sd also never sets `robotKDL::f_dof`, which has no initialiser and indexes his gradient.

    `gait2017.ShellFixes` (`c_tol_size`: his value once per constraint; `f_dof`: 4, as his other two servers set it), off by default, lets them run in P3. gait_traj's `c_tol` matches its constraints at his loop's T = 10, and it is the only server that reads `req.T`.
  - **The two in-grasp problems move the object differently.**
    - `in_grasp_gait.cpp` (sd, dpt) moves it only through the desired contacts' signed distances to the hulls. It stores `desired_object_pose` and never reads it.
    - `in_grasp_gait_traj.cpp` (gait_traj) pulls the thumb toward `desired_object_pose`, his loop's `rigid_transform` fit, over all T steps. It ignores the hulls: its loops are identical under every recipe (100 of 100).

    So the lost hulls can't matter if gait_traj produced his runs.
  - **His loop runs end to end with his C++ servers.** With the relocation and gait_traj servers (poisson hulls, seed 0), banana_0 converges in 5 iterations, final errors [0.1, 0, 4.6, 6.8] mm. His run: 6 iterations, [0.1, 0, 2.3, 5.3] mm.
    - gait_traj solves end at SNOPT's major-iteration limit (INFO 32) in about 1–2 s. His first in-grasp step on banana_0 took 13.5 s.
    - With the fixes, sd stays at its start on that step (INFO 41).
- Tests (`tests/test_gait2017.py`, 10 in all):
  - the hull recipes against his two surviving hulls;
  - sd and dpt failing as committed;
  - sd's determinism with the fixes;
  - gait_traj's response;
  - his loop converging on banana_0 with his C++ servers.
- [x] **His SNOPT path equals ours (2026-11-05).**
  - **Plugin.** His `pagmo_plugins_nonfree` fork is upstream 9bc38a4 (2017-06-14) plus build and test changes only. Its `snopt7::evolve`, normalised for namespaces and formatting, matches upstream 687a453, which `install_ppnf.sh` builds (the user cloned it to `~/pkgs/bala_deps/pagmo_plugins_nonfree_upstream`), line for line:
    - the same fitness/gradient callback;
    - "Major feasibility tolerance" = min(c_tol) when positive and not set by the user;
    - "Derivative option" 3 or 0 by `has_gradient()`;
    - the same bounds (equalities `[0, 0]`, inequalities `(-inf, 0]`), cold start, zero states and multipliers, and initial `F` (every row set to the objective in both);
    - the gradient sparsity;
    - replacement only if `compare_fc` prefers the result.

    The one difference: 2017 copies the `pagmo::problem` into the callback's data, where upstream keeps a pointer. That doesn't change evaluations.
  - **C API.** His `snopt-interface` (76b166e, 2017-06-13, the last revision before his runs) and our shim (`cpp/snopt_shim`) do the same:
    - a 500-entry initial workspace;
    - no print file for an empty name, and summary on unit 6 when requested;
    - `snMemA` sizing, then reallocation with "Total int/real workspace";
    - 1-based indices, `ObjRow + 1`;
    - `snKerA` with SNOPT's default log and stop routines;
    - `snEnd`, then free.
  - **SNOPT** is 7.5-1.4 on both sides (F0).
  - **So rr_const's need for the shift (F2) isn't explained by the SNOPT path.** What's left of his 2019 rr_const stack that we haven't compared is his pagmo2 fork (`balakumar-s/pagmo2`, ≈v2.10), which isn't among the clones. The shift stays rr_const's SNOPT default.

**P3 Provenance and loop validation: done (2026-11-05), statistical, time-boxed.**
- **Tools:**
  - `in_grasp.bala_provenance` sends every recorded step his loop's request to each candidate server.
  - `in_grasp.bala_gait_bench` runs his loop on his 20 starts with chosen servers and seeds.
  - Results: `in_grasp_py/results/{relocation_steps,in_grasp_steps,gait_cpp_*}_2026-11-05.csv`.
- **Relocation: his final C++ server (R1) produced his recorded relocations.** Over his 620 relocation steps, his recorded joints were scored with the C++ problem's cost and compared with what each candidate reaches:

  | Candidate | His cost at the candidate's median (±1e-4) | Within its range | His cost below its best | Closest solution to his joints (median) |
  |---|---|---|---|---|
  | R1 C++ `finger_gaiting_sd_server`, 20 random starts | **540 (87 %)** | 605 | 3 | 0.015 rad (177 steps < 1e-3 rad) |
  | R5 Python kinematic server (response fix) | 97 (16 %) | 97 | 513 | 0.36 rad |

  - R2 and R3 (libccd precision, `pcl_mesh_tools` revision) can't differ from R1: his final relocation problem has its collision constraints switched off.
  - R4 (his Sept sources) wasn't built. R1 already explains 98 % of the steps, so the stopping rule applies.
- **In-grasp: his final gait_traj server (I2) is the best match.**
  - As committed, it is the only in-grasp server that runs (P2), and the only one that reads his loop's T = 10.
  - **Step level, inconclusive.** His 143 in-grasp requests (`in_grasp_steps_2026-11-05.csv`) were sent to two servers:
    - **gait_traj, 5 seeds:** it moves the object about as far as he did (median 11.7 mm vs his 10.2 mm), but not to where he did: 11.8 mm from his object position at the median, 6.2 mm for the best of 5 seeds, 6.4° in rotation. Most solves end at SNOPT's major-iteration limit (INFO 32: 346 of 715) or "cannot be improved" (INFO 41: 191), after a random start. So single steps scatter widely.
    - **sd with fixes:** it doesn't move the object at all (median 0 mm under every hull recipe).

    Only the loop statistics discriminate.
  - Loop level, his loop over his 20 starts with the C++ relocation server and each in-grasp candidate, 5 seeds:

    | In-grasp server | Converged per seed (his: 12 of 20) | Loops agreeing with his run | Median iterations when converged (his: 6) |
    |---|---|---|---|
    | **I2 gait_traj** (as committed; hulls irrelevant) | **14, 12, 10, 13, 9** | **76 %** | 5 |
    | I1 sd + shell fixes, `poisson` / `voxel_0.9` / `surviving` hulls | 0–7 / 2–4 / 1–6 | 53 / 53 / 50 % | 6 |
    | I3 dpt + shell fixes, same hulls | 0–1 / 0–1 / 0–1 | 43 / 41 / 41 % | 3–8 |

  - With gait_traj, the majority outcome over the 5 seeds matches his outcome on 15 of the 19 starts his loop can run. Where they differ:
    - mustard_bottle_0: he converged, ours never did;
    - sugar_box_2 and sugar_box_3: ours mostly converged, his didn't;
    - mustard_bottle_4: ours converged on 2 of 5.
  - mustard_bottle_1 fails in his loop as committed: its input file holds a flattened summary (F0). This is `TypeError: 'float' object is not subscriptable`, in his code.
  - Loops take a median of 11.5 s, against his 75 s (his runs went through ROS and rviz on 2017 hardware).
  - I4 (his Python in-grasp server) can't run his loop at T = 10 (P1).
- **Conclusion (time box reached):** his recorded runs are best explained by his final committed C++ relocation server and `in_grasp_gait_traj_server`. Step-level reproduction is impossible because both start SNOPT from random points. The loop statistics agree with his within the spread between seeds. This pair is the default everywhere (`bala_gait`, the viewer).

**F5 groundwork (2026-11-04).**
- **His 2017 C++ gait sources at HEAD are the run-era versions:**
  - relocation: `in_hand_manipulation/src/finger_gaiting_sd_server.cpp` + `problems/finger_gaiting_fns_sd.cpp`, last changed 2017-10-18;
  - in-grasp: `in_grasp_manipulation/src/old/in_grasp_{sd,dpt,gait_traj}_server.cpp` + `problems/old/in_grasp_gait{,_traj}.cpp`, identical to the 2017-10-16 subtree import, moved in 2019.
- **`optimization_pkg` pin: `ll4ma_opt_utils@4936713` (2017-10-27).** It is the last revision with `wrapper/pagmo_wrapper{,_full}.hpp` and `pagmo_opt/problems/trajectory_optimization{,_full}.hpp`, which d20cfb1 moved to ll4ma_planner the same day. Against 318341a (2017-09-28) the headers differ only in include paths.
- **`pcl_mesh_tools`:** `opt_problem_full.hpp` includes `pcl_mesh_tools/collision_checker/convex_collision_checker.h`, a path that predates the repo's 2017-12-28 restructure (aeb4c55, `libs/`). So the pin is before that.
- **`ll4ma_kdl`:** 2017-10…12 revisions to compare with the vendored 2022 `robot_kdl`.
- **Run date unknown:** his pickles carry no ROS timestamps. It lies between the servers' Sept–Oct 2017 versions and the commit on 2018-01-09. F6's step-level reproduction settles which revisions match.

### M10 His older Python in-grasp planner (later; user's choice 2026-11-04)
His Python in-grasp planner that produced the stored benchmark trajectories (`in_grasp_manipulation/data/trajectories`), ported as is like M9: minimal-diff Python 3 copies on pyOpt (F3), with the provenance check of `in_grasp.bala.vendor`. Not scheduled.

### M11 Lightning Grasp grasp demo on the Allegro V5 (2026-12-10)
The planner needs a stable initial grasp; his benchmark had 21. [Lightning Grasp](../lightning-grasp) (`lygra`), in the same workspace, generates fingertip grasps on any mesh in seconds. M11 makes it the planner's source of grasps and the main demo (`in-grasp-demo`; his benchmark demo moves to `--benchmark`).

**One hand model.** Lightning Grasp shipped the stock SimLab Allegro V4, and Bala's planner an ll4ma V4 whose thumb mount he edited by hand (yawed 8.7° and moved 3 mm; the stock values are commented out in `allegro.urdf`), with limits about 0.1 rad wider. The same joints put the thumb tips 22–25 mm apart. Neither is the lab's hand, an Allegro V5 (Type B) with other finger lengths (index 17.0 / 43.1 / 38.0 mm vs 16.4 / 54.0 / 38.4) and a thumb base about 2 cm away. The user chose the V5 for the whole pipeline.
- `scripts/make_allegro_v5.py` extracts it from `ll4ma-lab/allegro_hand_ros2_v5` at the commit `builder` pins into `src/in_grasp/assets/allegro_v5/`. The edits: `palm_link` as the root; no `<dynamics>` or palm inertial; relative mesh paths; four frame-only `link_*_0_contact` links at the fingertip hemisphere centres, derived as play2perfect does (14 mm radius). A test checks every joint against the lab robot's URDF, and that the asset regenerates byte for byte.
- `hand.py`: `HandSpec`, `ALLEGRO_V5` (default) and `ALLEGRO_V4_BALA` (his benchmark, gait code and their demos, which are V4 data). `HandModel`, `Planner` (`Config.for_hand`) and `HandScene` take a spec. No C++ change: the shell already takes every frame and joint name from `Config` and the limits from the URDF. On the V5, KDL FK equals yourdfpy's to 4e-16.

**Lightning Grasp in a worker.** It needs Python 3.9, torch and CUDA, so `grasps/lg_worker.py` runs under its interpreter, started and kept by `grasps.LightningGrasp` (JSON lines; Lightning Grasp's own stdout goes to a log). The worker registers the V5 with Lightning Grasp (`RobotFactory.register`), reading the same URDF; the lightning-grasp repo isn't modified. The V5 class:
- contacts: the four tip links (their meshes' convex hulls), backs disabled; the palm only when asked;
- the canonical placement box: Lightning Grasp's V4 box moved with the fingertips (8 mm closer to the palm, 25 mm lower);
- a self-collision whitelist: same-finger links that aren't parent and child, and the palm against each finger's first two links. The V5's collision geometry is its full meshes, and those hulls overlap near shared joints in ordinary poses.
- `np.float` / `np.int` shims for urdfpy 0.0.22, which parses the V5's material colours with them.
- GPU memory is freed after each request (`gc` + `empty_cache`); without it, the 8th object in one worker ran out of memory. The client restarts the worker after any CUDA error.

Kept grasps: thumb in contact (his methods carry the object with the thumb), no palm contact, force closure at μ = 0.5 (`lygra.grasp_metrics`), joints within limits, contact error ≤ 3 mm; near-duplicates dropped; the best 200 by ε. A grasp's `q` is in planner order and its `object_pose` is the mesh frame in `palm_link`, so it is directly a `Request`. Cache: `~/.cache/in_grasp/grasps`, keyed by mesh and hand-URDF contents and the settings except the seed (Regenerate replaces the entry). On Bala's ten objects: 378–4740 raw grasps, 177–200 kept, 2.5–12.6 s each after the first (about 25 s, preparing the hand). The contacts lie on the planner's own fingertips (GPU test), a median 14.5 mm from the contact-frame centres.

**The demo** (`viz/grasp_demo.py`): object (Bala's ten, every YCB object ≤ 12 cm, or a mesh file), Lightning Grasp settings, grasp by rank (ε, contact-finger joint margin, all-joint margin) with contacts and normals drawn, goal gizmo, and the shared planner panel. The planning worker, job types, solve and Planner panel moved from `live.py` to `viz/planning.py`, shared by both demos. The Result folder adds each contact fingertip's gap to the surface at the start and end (`sdf.py`).

**Findings.**
- *Reachable goals.* His methods carry the object rigidly with the thumb tip, so a grasp reaches exactly only the poses its four thumb joints produce. On such goals (thumb joints moved up to 0.25 rad; median 20 mm, 13°), the planner gets within 2 mm and 2° on 95–98 % of 240 (Apple, Banana, Tuna × top-20 grasps × 4). Small arbitrary goals (5 mm along a palm axis, 10° about one) succeed 16–24 % at the same tolerance: translations along x/y often, rotations about palm x/y almost never. His V4 benchmark (79 % at that tolerance) uses recorded, reachable goals. The demo's **Random reachable goal** button makes such goals. *(Superseded 2026-12-11: those plans let the other fingers drift up to 44.7 mm; see below.)*
- *Joint limits.* The V5's ranges are narrow (index abduction ±0.3 rad) and many high-ε grasps sit at a limit; about 60 % of failed arbitrary goals end with a contact-finger joint at a limit. Sorting by contact-finger joint margin helps on the Apple (18 → 24 %), not overall.
- *Tip shape.* The V5 tip cap is flatter than a hemisphere (a sphere fit to the cap gives 10.4 mm); the 14 mm radius is the bounds-based value play2perfect and `builder` use, so the surface gaps carry about 1–2 mm of shape and SDF (2 mm grid) error.

**Holding the contacts (2026-12-11).** In the demo a plan reported feasible could end with a finger centimetres off the object, or pressed into it. Neither the viewer nor the port was at fault (the viewer's object pose equals the C++'s to 1e-16):
- *Bala's relaxed rigidity is loose at his weights.* rr_const (`in_grasp_rr_const.cpp:357-393`) constrains each non-thumb contact fingertip at every step to `wr·|p_f − (T_thumb T_thumb0⁻¹ T_f0).p|² ≤ c_tol` and its roll about the palm y axis to `wo·roll² ≤ c_tol` (c_tol = 1e-4; the other two rotation axes are free). With his `rr` preset (wr = 0.05, wo = 0.001) a finger may drift **44.7 mm** from its place and roll 18°. His V4 benchmark plans sit at that bound (median drift 43 mm over 40 goals), and on the V5 the thumb-reachable goals above drifted 17–41 mm. In the other variants wr weighs a cost, so it bounds nothing.
- *Tighter limits fail for two reasons.* Many goals can't be reached with the contacts held: an IK check (other contact fingers following the thumb within their limits) succeeds for 2–6 mm object moves on 80–100 % of grasps but mostly not for 16–36 mm ones. And the solver's start matters: Bala's two-stage solve, or a straight-line joint seed, passes through poses that break the constraint.
- *Fixes, without changing his method:* `planner.drift_limit` / `wr_for_drift` convert between wr and the limit; the grasp demo's default is a **5 mm** limit (user's choice; a slider, 0.5–45 mm). `rigid.py` fits the joints of all contact fingers to the pose nearest the goal that holds every contact with the roll inside its limit (`closest_rigid`), and builds a trajectory there that holds them at every step (`rigid_path`: linear joints, each other finger re-solved from there so it stays on the same of its redundant solutions); it seeds his solve as `initial_jtraj`. A straight-line seed to the same end failed 4 of 5 times on the 50 mm goals (fingers rolled 0.34–1.2 rad; mid-path drift to 9.7 mm); the path seeds all 5. "Random reachable goal" keeps only goals every contact finger can follow. The Result folder reports each finger's drift and the change of its surface gap (flagged beyond 2 mm; the change, since Lightning Grasp leaves contacts up to 3 mm off).
- *Results* (Apple, Banana, Tuna; top 8 grasps by contact-finger joint margin). Goals the fingers can follow (24, median 15 mm): `planner.yaml` reaches 88 % within 2 mm / 2° with drift 0.6 mm median, 2.3 mm max, no contact flagged; Bala's settings reach 100 % with drift 19.1 mm median and a contact flagged on every plan. 50 mm goals (24): neither reaches; `planner.yaml` stops at the nearest held pose (drift ≤ 5 mm, 12 % flagged), Bala's drift 37 mm median. The rigid fit and path take 0.2–0.5 s, so Live drags skip them and warm-start instead.

**Settings files (2026-12-11).** The planner's and the grasp generator's settings are YAML (user's request): `src/in_grasp/configs/planner.yaml` (the grasp demo), `planner_bala.yaml` (his, for the benchmark demo) and `grasps.yaml`, loaded by `config.py` (`PlannerSettings`, `GraspSettings`; plain dataclasses and `yaml.safe_load`). A user file holds only the keys it changes and is merged over the shipped one; unknown keys, wrong types and impossible values are errors naming the file and key. `--planner-config` / `--grasp-config` (`in-grasp-demo`), `--config` (`in-grasp-grasps`), `--print-config`, and the demo's **Save settings**. The worker's hard-coded thresholds (joint-limit tolerance, deduplication) and canonical box moved into `grasps.yaml`, and the cache key covers every setting but the seed (the cached sets regenerated once). `in-grasp-bench` stays hard-wired to his settings.


- **F1 ROS Noetic node** wrapping the `in_grasp` core library, keeping `InGraspManipulation.srv`. Then **F2 Humble**. See [docs/ROS_MIGRATION_TODO.md](docs/ROS_MIGRATION_TODO.md).
- **F3 Finger relocation.** *(Now M8.)* `finger_relocation/src/problem/finger_gait.cpp` has compile errors at HEAD (undeclared `dist_thresh`/`obj_pose_err`, a stray `)`), and its sparsity work is unfinished. Port it with the same shell/binding pattern once it's fixed.
- **F4 Collision checking.** It's a no-op today (`collision_constraints.cpp` stubs). One option is fpte's cuRobo sphere checker.
- **F5 Legacy cleanup.** Remove or archive `grasp_gaits/`, `old/` and `src/**/old/`, and dedupe the `in_grasp_manipulation/data/` copy (see [Data notes](#data-notes)).
- **F6 Hardware controllers** (`in_hand_controllers`): needs Allegro + BioTac, plus the TacNet force model, which hasn't been found.
- **F7 Theseus cross-check**: reimplement the formulation in Theseus to compare.

---

## 5. Dependencies (new stack)

**Since 2026-12-10: uv + system libraries.** `pyproject.toml` is at the repo root (scikit-build-core, `cmake.source-dir = "in_grasp_py"`); `uv sync` builds and installs the package into `.venv`, and `uv.lock` pins the Python dependencies. Ubuntu 22.04 packages:

| Package (apt) | Version | Purpose |
|---|---|---|
| liborocos-kdl-dev, liburdfdom-dev | 1.5.1, 3.0.1 | kinematics + URDF parsing |
| libeigen3-dev, libboost-all-dev, libtbb-dev | 3.4, 1.74, 2021.5 | C++ deps |
| libmumps-seq-dev, liblapack-dev | 5.4.1, 3.10 | IPOPT's linear solver and LAPACK |
| libfcl-dev, liboctomap-dev | 0.7.0, 1.9.7 | finger gaiting (M8) |
| libpcl-dev, libopenmpi-dev | 1.12.1 | Bala's 2017 gait servers (M9); MPI only because Ubuntu's VTK needs it |
| build-essential, gfortran | GCC 11 | build; Fortran for SNOPT and pyOpt |

Built by `in_grasp_py/cmake/deps.cmake` on the first configure (pinned by URL + SHA-256, into `_skbuild/<tag>/deps`, shipped next to the extension modules with `$ORIGIN` rpaths): **IPOPT 3.14.19** (Ubuntu's 3.11 lacks what pagmo 2.20 and the planner's `max_wall_time` need), **pagmo2 2.20.0** (not in apt), **pagmo_plugins_nonfree @687a453**. The same versions as the conda env for all three. CMake and Ninja come from PyPI. SNOPT, pyOpt and PyKDL are built by `in_grasp_py/scripts/build_{snopt,pyopt,pykdl}.sh` with the system compilers.

**Until 2026-12-10: conda-forge** (the `ihm` env; all confirmed in M2 except ppnf; versions resolved on 2026-11-02 in parentheses):

| Package | Purpose |
|---|---|
| python 3.11 | runtime |
| pagmo-devel (≥2.19, C++17; got 2.20 with IPOPT + NLopt) | optimizer framework. Bala used a fork of 2.10 (`balakumar-s/pagmo2`); `wrapper.hpp` compiles against 2.20 unchanged |
| pagmo_plugins_nonfree | SNOPT7 wrapper (runtime `.so` load). **Not on conda-forge**: `in_grasp_py/scripts/install_ppnf.sh` builds `esa/pagmo_plugins_nonfree@687a453` into the env. Optional at build time |
| ipopt (3.14.19) | fallback solver (the conda-forge pagmo is built with IPOPT) |
| orocos-kdl (1.5), urdfdom (6.0), urdfdom_headers | kinematics + URDF parsing. ROS `kdl_parser` is not packaged; a reduced copy is vendored |
| eigen (5.0.1), boost (1.90), tbb | C++ deps |
| pybind11 (3.1), scikit-build-core (1.1), cmake, ninja, cxx-compiler (GCC 15), fortran-compiler | build (Fortran for SNOPT in M5) |
| numpy, scipy, pandas, pytest | Python deps |

**pip:** viser (1.1.1 in `ihm`), yourdfpy, trimesh. The package itself is installed with `pip install --no-build-isolation -e in_grasp_py` (M3).

**SNOPT7:** commercial and licensed. **SNOPT 7.5-1.4 source** is at `/home/joe/Downloads/snopt7.zip`; `in_grasp_py/scripts/build_snopt.sh` builds it into `~/.local/opt/snopt7` (see M5). It's not needed at build time of `in_grasp`; it's loaded at runtime. Keep it out of git.

Use a separate env (`ihm`) rather than `gepetto_py10`, so these conda-forge C++ packages stay out of the CUDA/Theseus env.

---

## 6. Reuse

Copy with attribution rather than importing fpte, to avoid coupling.

| What | From |
|---|---|
| URDF → viser loading | `fpte/web_vis/main.py` `load_visual_urdf` (≈l.155), `create_visualized_urdf` (≈l.166) |
| Trajectory playback | `fpte/web_vis/main.py` `update_trajectory_step` / `set_trajectory` / `play_trajectory` (≈l.1599–1684); `fpte/web_vis/ik_custom_mesh_state.py` `make_trajectory_state` |
| Slider sync guard + safe range | `fpte/web_vis/main.py` `set_trajectory_slider_value` / `configure_trajectory_slider` (≈l.583–599) |
| Status line | `fpte/web_vis/main.py` `set_status` (≈l.485) |
| Warm-up pattern | `fpte/web_vis/main.py` `warm_up_curobo` (≈l.1480) |
| Transform gizmo | `fpte/third_party/curobo/curobo/_src/util/viser_visualizer.py` `add_control_frame` (≈l.167–202) |
| URDF consistency tests | `fpte/web_vis/tests/test_urdf_visualization_consistency.py` |
| Allegro meshes | `fpte/curobo_content/robot_assets/ll4ma_robots_description/meshes/` → copied (12 files) into `in_grasp_py/src/in_grasp/assets/` |
| YCB object meshes | `gepetto_solvers/python/gepetto_solvers/core/objects/ycb/ycb_data/google_16k/` |

**Benchmark object → YCB map** (to verify visually in M1):

| Benchmark object | YCB mesh |
|---|---|
| Apple | 013_apple |
| Banana | 011_banana |
| Jello | 009_gelatin_box |
| Lego | 073-*_lego_duplo |
| Fork | 030_fork |
| Orange | 017_orange |
| Plane | 072-*_toy_airplane |
| Screwdriver | 043/044_*_screwdriver |
| Spatula | 033_spatula |
| Tuna | 007_tuna_fish_can |

**Python 3 ports.** Only the minimal set gets ported:
- the needed subset of `in_grasp_manipulation/python/object_list.py`;
- `in_hand_manipulation_data/scripts/error_api.py`;
- the loop in `in_grasp_manipulation/scripts/generate_in_grasp.py`.

Everything else (≈200 Python 2 files) stays untouched as legacy.

---

## 7. Data notes

- **Goal-pose CSVs:** `in_grasp_manipulation/data/initial_data/goal_poses/{relaxed-rigidity,relaxed-position,relaxed-position-orientation,trinkle}.csv`. Each has 100 rows (10 objects × 10).
  - Columns: `0` name, `1` "x,y,z" offset D (thumb_tip → object frame, in the thumb_tip frame; from an ArUco marker plus a hand-measured "centroid"; shared by an object's two grasps — not unused, as first recorded), `2` 16 grasp joint angles, `3` fingers (e.g. `0,1,3`), `4–9` initial object pose (xyz rpy, palm frame), `10–15` desired pose, `16–21` probably a previously reached pose (unverified).
  - `random_relaxed-rigidity.csv` and `2f_4f_relaxed-rigidity.csv` use a different 17-column layout.
- **Duplicate tree.** `in_grasp_manipulation/data/` (1,512 files) duplicates `in_hand_manipulation_data/data/in_grasp_manipulation/`: 1,510 files are identical in content and 2 are extra. The port treats **`in_grasp_manipulation/data/`** as canonical.
- **Missing upstream LFS blobs:** `relaxed_rigidity*.p` (in both data trees) and `in_grasp_manipulation/python/rss_data.hdf5` were never uploaded. They're not needed on this path.
- **Pickles** (`*.p`) are Python 2 protocol-0 pickles of ROS message objects. They're not used by the port; if ever needed, convert them once with ROS message classes available.

---

## 8. Risks and mitigations

| Risk | Mitigation |
|---|---|
| API drift from Bala's pagmo2 v2.10 fork to upstream 2.19 in `wrapper.hpp` (`con_optimization`) | **Resolved (M2):** compiles unchanged against pagmo 2.20 |
| Upstream pagmo_plugins_nonfree differs from Bala's fork (`snopt7` ctor path semantics, integer vs numeric options) | Path becomes a parameter; decide option handling in M5 and log it |
| SNOPT **7.5**'s bundled C interface lacks `solveA`, which upstream ppnf's 7.2–7.6 API needs | **Resolved (M5):** `cpp/snopt_shim/snopt7_c_ppnf.c` implements ppnf's C API on SNOPT 7.5's kernels |
| Licensed SNOPT source accidentally committed | Build outside the repo; reference by path / env var only |
| IPOPT gives different solutions than SNOPT | IPOPT solves a shifted problem (`g ≤ 0.99·c_tol`, see M2 findings), so its solutions are close to but not identical with SNOPT's. **M5:** SNOPT reproduces Bala; IPOPT matches on the relaxed methods' medians only |
| conda-forge lacks a package (ppnf, orocos-kdl, urdfdom) | **Resolved (M2):** only ppnf is missing; it's built by `scripts/install_ppnf.sh`, and the build works without it (IPOPT only) |
| YCB mesh origin ≠ Bala's object frame (ArUco/centroid based) | Visual offset only; calibrate with `in_grasp_manipulation/data/initial_data/object_grasps/object_centroids.csv` or accept |
| SNOPT not thread-safe | **Done (M3):** one process-wide solve lock in `planner.py`; the C++ solve releases the GIL |
| ≈15% of solves hit ≈13 s | Demo time limit; warm start. With IPOPT, no benchmark solve exceeds 4.6 s (M5) |

---

## 9. Known limitations

**From the method.** These stay unless they're explicitly changed.
- The thumb is the only supported rigid finger.
- Collision avoidance is not active (stubs).
- Only the y-component of the orientation offset is constrained (`in_grasp_rr_const.cpp:386-393`).
- The object pose is inferred from thumb FK × a fixed initial offset, not tracked.

**From the port** (`in_grasp_py`, as of M6).
- **IPOPT is a stand-in, SNOPT is the reference.** IPOPT solves the methods' squared inequalities shifted by 0.99·c_tol (M2). It matches Bala's medians on the three relaxed methods but not goal for goal, does worse on the ik-rigid / point-contact baselines, and often reports non-success statuses on `rr_cost` for plans that are fine (M3, M5).
- **SNOPT 7.5 goes through our shim** (`cpp/snopt_shim/`), because its bundled C interface doesn't match pagmo_plugins_nonfree's. A SNOPT ≥ 7.6 install with `snopt-interface` should work directly (`snopt_minor_version` 6, or 7 for 7.7), but that path is untested.
- **`rr_const` under SNOPT needs the inequality shift** (on by default for it); unshifted, SNOPT stops at the start point (M5). Bala's benchmark used `rr_cost`, which SNOPT solves unshifted.
- **Object placement is fitted, not recorded.** Bala's object frame has no geometry (thumb tip plus an ArUco offset, palm orientation), so `fit_objects` fits each YCB mesh per grasp: contacts on the surface, no hand penetration (M7). The orientation about the contacts is a plausible choice, not the real one. Visual only: planning never uses the meshes.
- **One solve at a time per process** (a global lock): SNOPT and MUMPS keep global state.
- **The demo listens on all interfaces** (`--host 0.0.0.0`) with no authentication; use `--host 127.0.0.1` to keep it local.
- The vendored `robotKDL` throws a bare `int` on a bad URDF; `Planner` in Python checks the path first, C++ callers see `std::terminate` unless they catch `...`.
---

## 10. Decision log

| Date | Decision | Why |
|---|---|---|
| 2026-10-27 | `dev/gepetto` = `regrasp_refactor_dev` + `sys_id_dev` (+ no-op `master` merge) is the integration branch | Newest code was split across branches; master was stale (2019-04) |
| 2026-11-02 | Scope = in-grasp relaxed-rigidity planner only | Only working, hardware-free method; finger relocation is broken, controllers need hardware |
| 2026-11-02 | Drop ROS for now; Noetic→Humble deferred to [docs/ROS_MIGRATION_TODO.md](docs/ROS_MIGRATION_TODO.md) | Focus on Python 3 + viser; long-term target is Humble anyway |
| 2026-11-02 | Keep Bala's C++ method + pagmo; strip the ROS shell; pybind11 to Python 3 | Exact same math and solver, so his benchmark numbers can be reproduced |
| 2026-11-02 | SNOPT stays primary (runtime-loaded); IPOPT fallback via a `solver` param | License available but not installed yet; unblocks bring-up |
| 2026-11-02 | Use the provided SNOPT 7.4-1.1 source (it is 7.5-1.4, M5); build it outside the repo into a local prefix; never commit it | Licensed code; same SNOPT generation Bala's install flow used |
| 2026-11-02 | The user decides when commits happen; work pauses at commit points | User preference |
| 2026-11-03 | Commits are made at each milestone checkpoint without pausing; never pushed unless asked | User preference (supersedes the line above) |
| 2026-11-03 | Live demo: plan on drag-end, optional live replanning, latest-wins worker; warm start from the previous plan, two-stage otherwise | Never blocks the GUI; warm start is 2–3× faster with the same accuracy (M4 findings) |
| 2026-11-03 | `python -m in_grasp.viz` runs the live demo; the replay viewer moved behind `--replay` | The live planner is the main demo now |
| 2026-11-03 | The benchmark baselines `ik_rigid` and `point_contact` are built as variants | Needed for the full benchmark comparison; their sources compile unmodified |
| 2026-11-03 | SNOPT is built by `scripts/build_snopt.sh` into `~/.local/opt/snopt7` with the env's compilers; `libsnopt7_c` is relinked against `libsnopt7` | Same libgfortran as IPOPT/MUMPS in-process; SNOPT's makefiles leave `libsnopt7_c` without its dependency |
| 2026-11-03 | The IPOPT benchmark results are kept in `in_grasp_py/results/` | Baseline for the SNOPT comparison without a 15-minute rerun |
| 2026-11-03 | M5 fidelity tolerance: medians within ±10% or 2 mm / 0.02 (O_err), success rate within 10 points | Accepted by the user |
| 2026-11-03 | `install_ppnf.sh` patches `Boost::system` out of ppnf's link interface | Boost ≥ 1.89 has no such target; Boost.System is header-only |
| 2026-12-10 | The repo is a uv project (`pyproject.toml` at the root); C++ libraries from apt; no conda env | The user's choice: one tool (`uv sync`), no conda |
| 2026-12-10 | IPOPT 3.14.19, pagmo2 2.20.0 and ppnf @687a453 are built by CMake on the first configure (`cmake/deps.cmake`), as shared libraries shipped with the extensions | Not in apt (pagmo, ppnf) or too old (Ubuntu's IPOPT 3.11); the same versions as the conda env keep the results |
| 2026-12-10 | ppnf's `boost::dll::import_symbol` becomes `boost::dll::import` on Boost < 1.76; the vendored URDF headers fall back to `urdf_parser.h` | Ubuntu 22.04's Boost 1.74 and urdfdom 3.0 predate those names |
| 2026-12-10 | The build ignores an active conda env and `/opt/ros` (`CMAKE_IGNORE_PREFIX_PATH`) instead of preferring `$CONDA_PREFIX` | Keeps other copies of the same libraries out of the build (the M8 two-octomap crash) |
| 2026-11-03 | Our own shim (`libsnopt7_c_ppnf.so`) provides ppnf's SNOPT C API on SNOPT 7.5 | 7.5's bundled interface has a different `snProblem` and no `solveA`; the shim needs no further downloads and reproduces Bala's results |
| 2026-11-03 | `shift_inequalities` defaults: IPOPT always; SNOPT only for `rr_const` | `rr_const` stalls under SNOPT without it; the benchmark methods reproduce Bala unshifted |
| 2026-11-03 | Object meshes are placed by a per-grasp fit (`object_placements.json`), not bbox centring | Bala's frame has no geometry; the fit puts the contacting tips on the surface without hand penetration (M7) |
| 2026-11-03 | ~~M8 keeps Bala's methods: FCL collision as in his 2018 relocation, his contact-target in-grasp step, his gait loop with trajectory relocation~~ **Superseded 2026-11-04 (M9)** | User: "move his method into our modern code base, not change it" |
| 2026-11-03 | Collision: vendor Bala's 2018 FCL layer (`handEnv` + `collisionChecker`), ROS and PCL stripped; binvox written by our own voxeliser on the octree lattice | Keeps his method; PCL was only needed for loaders the relocation doesn't use |
| 2026-11-03 | FCL nearest points are not re-transformed (port note in `collision_checker.cpp`) | FCL ≥ 0.6 returns world-frame points; his transform targeted the 2018 FCL's object frames |
| 2026-11-03 | His duplicated `thumb_link_2` in the collision link list is kept | Port as-is; noted as a known defect (thumb_link_3 unchecked) |
| 2026-11-03 | Finger relocation = his 2018 hardware-tested trajectory problem, vendored verbatim, behind a port of his 2018 service (kept as his 2018 component; **no longer in the gait loop**, 2026-11-04) | User's choice of a working gait planner with collision-free relocation trajectories |
| 2026-11-03 | Pairwise signed distance: distance, or −analytic/SAT penetration depth (port note in `collision_checker.cpp`) | FCL 0.7's libccd EPA segfaults on contained shapes, which his contact constraint creates |
| 2026-11-03 | ~~Contact-target in-grasp: port with the workspace term fixed~~ **Superseded 2026-11-04 (M9): removed** — to pull targets outside a workspace onto it, true (finite-difference) gradients | User's choice; as written, the term was inactive or pushed the wrong way, and his recorded in-grasp steps didn't bring targets into reach |
| 2026-11-03 | Object distance visits octree boxes by AABB lower bound (exact) | The full loop over ~10⁴ boxes per link made relocation unusably slow |
| 2026-11-03 | CMake prefers `$CONDA_PREFIX` and ignores the package registry | A ROS install's octomap 1.9 got mixed in and crashed the module at exit |
| 2026-11-03 | `IN_GRASP_SNOPT_LIB` defaults to `~/.local/opt/snopt7/lib/libsnopt7_c_ppnf.so` when present | Where `build_snopt.sh` installs it; SNOPT works in the demo and bench without extra setup |
| 2026-11-03 | ~~Gait in-grasp step: the target term is~~ **Superseded 2026-11-04 (M9): removed** — the L1 distance from each target to where its finger touches the object at the start (palm_link); the workspace distance is only reported | User's choice (G4): with the workspace term the loop stalled once targets were inside the coarse workspace meshes; this is the intent of the SVD rigid fit his loop computed and never used |
| 2026-11-03 | ~~Gait relocation is two-stage~~ **Superseded 2026-11-04 (M9): removed** — a single-configuration solve (T = 1) finds the end configuration, then his trajectory problem (T = 10) starts from the joint-space line to it | User's choice (G4): cold-started T = 10 relocations took up to 241 s and often ended infeasible |
| 2026-11-04 | ~~Gait loop relocation = port of his kinematic server~~ **Superseded 2026-11-04 (M9): the C++ rewrite is removed; his Python server is ported as Python 3 instead** — (`relocate_finger_kinematic_server.py`, what his recorded runs used), with his 2018 problem planning the finger motions for the viewer | User's choice after G4 showed his 2018 problem stalls the loop; supersedes the two-stage row above for the loop's end configurations (pending: the port doesn't reproduce his steps under SNOPT 7.5, G4) |
| 2026-11-04 | **The port is of his code as is**: his C++ compiled unmodified (at the revision contemporaneous with what's being reproduced), his Python as minimal-diff Python 3 copies; only environment changes and toggleable shell fixes, each listed in a provenance README | User: "bring over his code as is, simply make it run on python 3 and pull the core things out of ros" |
| 2026-11-04 | All M8 changes to his gait methods are removed (git history keeps them) | User's choice after the audit |
| 2026-11-04 | His Python servers run on pyOpt itself (madebr fork audited against 1.2.0, built against the same SNOPT 7.5-1.4 source), not on a reimplementation | His recorded `SNOPT_summary.out` shows pyOpt's `SNOPTC` on 7.5-1.4: this is his exact path |
| 2026-11-04 | Recorded targets are de-aliased in the loader; provenance of his recorded runs is decided by reproducing single steps with each candidate server | His loop stored one shared target list; the committed Python servers can't answer his committed client |
| 2026-11-04 | His missing dependencies are read from the user's clones in `~/pkgs/bala_deps/` (ll4ma-lab GitHub / robot-learning Bitbucket), vendored only as needed, with provenance | `ll4ma_opt_wrapper` is gone; `optimization_pkg` = `ll4ma_opt_utils` history, `pcl_mesh_tools` = `ll4ma_collision_wrapper` history |
| 2026-11-04 | SNOPT options per variant as in his servers (rr_const: his 2019-11 rr_const server; others: his 2019-07 benchmark server); SNOPT is the default solver where its library is found | Audit: every variant had his benchmark options, and IPOPT was the default, contrary to "SNOPT stays primary" |
| 2026-11-04 | M9 rev 2: deliver his final committed 2017 versions; time-boxed provenance search over a fixed candidate list; his older Python in-grasp planner → M10 | User's choices after the C++ provenance finding and the size of his 2017 stack |
| 2026-11-05 | His Python files are vendored as `2to3(original@rev)` + committed patches, checked by a test that rebuilds the diffs; ROS replaced by an in-process stand-in keeping genpy's message and serialization contract and his run-era service definitions | Every change to his code is visible and reviewable; runtime behaviour at ROS boundaries (argument counts, type checks, copies) matches his |
| 2026-11-05 | His defects are kept; `ros.SHELL_FIXES` (off by default) lets his Python servers past the two interface mismatches, never past bugs in his method code | Port as is; the toggles exist only so the provenance search can run them |
| 2026-11-05 | P3 provenance comparison is statistical (many seeded starts per step, recorded cost vs the distribution, plus loop-outcome statistics), time-boxed; libccd single precision built from the user's clone | His final relocation and two of the in-grasp servers start SNOPT from a random point, so no candidate can reproduce his steps exactly |
| 2026-11-05 | His C++ servers are seeded only when a seed is given (default: unseeded, as his) | Reproducible tests and search without changing his method |
| 2026-11-05 | His in-grasp servers' lost `reachable_cvx_*` hulls are reconstructed as convex hulls of his 2017 workspace meshes (default: `poisson`), with two other recipes for P3; his sd server is built with the full pagmo wrapper so it links | His surviving `cvx_index` = hull(`poisson_index`) exactly; the sd shell can't link against his final problem file otherwise |
| 2026-11-02 | viser in-process (no middleware) | Purely kinematic, single process, simplest |
| 2026-11-02 | Vendor ROS-stripped minimal copies of `ll4ma_kdl` / `ll4ma_opt_utils` pieces, recording upstream commits | Their catkin packaging can't be used without ROS; only ~5 files needed |
| 2026-11-02 | Method `.cpp` files compiled unmodified from their original location | Single source of truth; fidelity |
| 2026-11-02 | ROS `tf` math is replaced by a port of tf's own `Matrix3x3` algorithms, not by Eigen/KDL equivalents | RPY extraction (gimbal-lock branch, solution choice) must match the original bit for bit |
| 2026-11-02 | SNOPT is optional at build time (`IN_GRASP_WITH_SNOPT` when ppnf is found) | Builds and tests work before SNOPT/ppnf are installed |
| 2026-11-02 | IPOPT path: inequalities shifted by 0.99·c_tol, `tol=1e-4`, start point clamped to bounds | The methods' squared-error inequalities have no interior; this matches SNOPT's effective `g ≤ c_tol`. Unshifted IPOPT reports infeasible |
| 2026-11-02 | SNOPT "Major iterations limit" is set with `set_integer_option` | Upstream ppnf passes integer options through `snSetInt`; Bala's fork took it as numeric |
| 2026-11-02 | The finger-offset matrices are stored by finger id (shell fix) | The server stored them by position in `fingers`, but the methods index them by id. Behaviour is unchanged for `[0,1,3]` and `[0,1,2,3]` (tested bit for bit in M3 via `legacy_finger_offsets`) |
| 2026-11-02 | One extension module per variant; C++ types bound `module_local`; hidden symbol visibility | Every method defines `opt_problems::optProblem`, so variants can't share a binary, and pybind11 rejects the same C++ type registered twice |
| 2026-11-02 | Python dataclasses are the public API; the bound C++ structs are internal | One set of types for every variant, NumPy in and out, and validation messages that name the field |
| 2026-11-02 | IPOPT's MUMPS runs on one OpenMP thread during `plan()` | 2× faster on these problem sizes and bitwise-reproducible results (M3 findings) |
| 2026-11-02 | Install with `pip install --no-build-isolation -e in_grasp_py` | Uses the conda env's build tools and C++ libraries; no downloads |
| 2026-12-10 | The pipeline (Lightning Grasp, planner, viewers) uses one hand model, the lab's Allegro V5 right hand, from one URDF; Bala's V4 stays only for his benchmark and gait code | User's choice (M11): the lab robot's hand; his data is V4 |
| 2026-12-10 | Lightning Grasp runs in a persistent worker process under its own interpreter; the lightning-grasp repo is not modified (the V5 is registered from the worker) | Its Python 3.9 + torch + CUDA environment can't share in_grasp's 3.11 one; preparing the hand costs about 8 s, so the worker stays up |
| 2026-12-10 | Grasps are generated on demand from the demo and cached on disk; `in-grasp-grasps` precomputes | User's choice; cached objects need no GPU |
| 2026-12-10 | Kept grasps exclude palm contacts by default (thumb in contact, force closure, within limits) | His methods move the object with the fingertips; a palm contact makes in-grasp motion meaningless |
| 2026-12-10 | Contact frames are frame-only links at the bounds-based fingertip hemisphere centres (14 mm) | play2perfect's and `builder`'s convention for this hand; his method treats the tip frame as the contact |
| 2026-12-10 | The demo offers thumb-reachable goals (Random reachable goal) instead of changing his method | Free 6-D goals are mostly outside a grasp's thumb-reachable set (M11 findings) |
| 2026-12-11 | The grasp demo limits contact-finger drift to 5 mm by default (rr_const's wr from the limit, a slider) instead of Bala's 44.7 mm | User's choice: his weights let fingers leave the surface; contacts should hold |
| 2026-12-11 | The grasp demo seeds each solve with a contact-holding trajectory to the nearest reachable pose (`rigid.py`), passed as his `initial_jtraj`; his method and C++ are unchanged | His two-stage and straight-line seeds break the constraint on the way; the path seeds plan where they fail |
| 2026-12-11 | Planner and grasp-generator settings are YAML files (`configs/`), partial user files merged over them, strictly checked | User's request: human-readable and editable; typos must not pass silently |
| 2026-12-11 | YCB meshes are downloaded into the repo (`assets/ycb/`, git-ignored) from ll4ma-lab/ycb-fixed-meshes at a pinned revision by `in-grasp-fetch-ycb`, not read from another checkout | User's choice: the repo sets itself up, and the meshes can't be pushed by accident. Its google_16k files are byte-identical to the gepetto_solvers copy used before, so cached grasps and fitted placements stay valid |

---

## 11. Open questions

- [x] Which SNOPT version, and is a C interface included? **7.5-1.4 source** (`~/Downloads/snopt7.zip`; first recorded as 7.4-1.1), with a C/C++ interface in `interfaces/` that has no `solveA`. Still to confirm what upstream ppnf needs (M5).
- [x] Fidelity tolerance for M5: is the proposed ±10% / 2 mm / 0.02 acceptable? **Yes** (user, 2026-11-03). (`O_err` is a quaternion distance, not radians.) With IPOPT, the relaxed methods pass it; the baselines don't.
- [ ] Should the demo default to `_rr_const` (live method) or `_rr_cost` (what produced the published benchmark, confirmed in M5)? With IPOPT, `rr_const` is faster and always reports success (M3 findings); with SNOPT both work (`rr_const` with the shift). The demo defaults to `rr_const`; `--variant rr_cost` or the Variant dropdown switches.
- [x] Vendor the Allegro meshes, or resolve them from an `ll4ma_robots_description` checkout? **Vendored**: 12 files (~1 MB) in `src/in_grasp/assets/`, so they ship with the package.
- [ ] Per-object mesh corrections for Fork, Spatula, Jello and Tuna: tune by eye in the viewer, or leave them approximate?

---

## 12. Changelog

- 2026-11-02: Plan created (M0). ROS deferred; architecture, milestones, risks and decisions recorded.
- 2026-11-02: SNOPT source identified (7.4-1.1, `~/Downloads/snopt7.zip`); M5 build steps and the related risk added; open question closed.
- 2026-11-02: M0 complete: `.gitignore` `*data` rule removed, repo-audit `readme.md` written, `in_grasp_py/` skeleton added (1 test passing).
- 2026-11-02: M1 complete: replay viewer, data/kinematics/objects modules, vendored meshes; 26 tests (FK reproduces recorded reached poses to < 1 µm).
- 2026-11-02: M2 complete: `ihm` env, vendored ll4ma + kdl_parser + tf/urdf compat, planner shell with the shell fixes, `rr_const`/`rr_cost` variants, IPOPT path. Goal #0 plans to 3.0 mm / 1.5° in 0.26 s; ctest 3/3. SNOPT support is waiting on `scripts/install_ppnf.sh`.
- 2026-11-02: M3 complete: pybind11 extensions per variant, `in_grasp.planner` API (dataclasses, presets, `plan_two_stage`, solve lock), MUMPS pinned to one thread (2× faster, deterministic), 33 new tests (59 total). IPOPT + `rr_const` plans all 100 benchmark goals (median 0.8 mm, 0.14 s).
- 2026-11-03: M4 complete: live viser demo (`python -m in_grasp.viz`): goal gizmo, latest-wins planning with warm start, animation, planner controls, result panel; scene/playback shared with the replay viewer; `Result.status_text`; 12 new tests (71 total).
- 2026-11-03: M5 in progress: SNOPT source is 7.5-1.4 (not 7.4-1.1); built outside the repo by `scripts/build_snopt.sh`, toy problems solve. `metrics.py` (reproduces Bala's distances exactly), `bench.py`, `ik_rigid`/`point_contact` variants. IPOPT matches Bala's relaxed-rigidity results within the proposed tolerance; the baselines don't. SNOPT runs wait on ppnf.
- 2026-11-03: M5 tolerance accepted. `install_ppnf.sh` fixed for Boost 1.90 (no `Boost::system` target); CMake finds the Boost components ppnf's exported targets need.
- 2026-11-03: M5 complete: ppnf installed (Boost fix); SNOPT C-API shim for ppnf on SNOPT 7.5; SNOPT reproduces all five benchmark methods within tolerance (relaxed-rigidity bit for bit, goal for goal) at 0.01 s median; `shift_inequalities` makes `rr_const` work under SNOPT; extra solver options; SNOPT ctest + 4 tests (85 total).
- 2026-11-03: M6 complete: README reorganised around a quickstart, console scripts `in-grasp-demo` / `in-grasp-bench`, known limitations brought up to date, version 0.1.0, tag `in-grasp-py-v0.1`. All milestones done; future work is listed in §4.
- 2026-11-03: M7 complete: per-grasp mesh placement fit (`sdf.py`, `fit_objects.py`, `object_placements.json`, 21 grasps, contacts ≤ 0.25 mm, no penetration); viewers use it; corrected the notes on CSV column 1 (offset D) and grasps per object. M8 (finger gaiting) planned.
- 2026-11-03: M8 G1: Bala's 2018 FCL collision layer vendored (ROS/PCL-free), `in_grasp._finger_gait.HandEnv`, `collision.py`, `binvox.py`; conda-forge fcl + octomap; FCL nearest-point frame and ROS-octomap mix-up fixed.
- 2026-11-03: M8 G2: his 2018 finger relocation (vendored verbatim) behind a port of his service, `in_grasp.relocation`; FCL 0.7 EPA crash and the per-box loop's cost worked around without changing results.
- 2026-11-03: M8 G3: his contact-target in-grasp step ported (`contact_in_grasp`) with the workspace term fixed per the user; targets now move toward the workspaces.
- 2026-11-03: M8 G4/G5: in-grasp target term pulls targets to the contacts and two-stage relocation (user's choices); still not converging; found that his recorded runs used a kinematic relocation without collision (`relocate_finger_kinematic_server.py`). Gait viewer `in-grasp-demo --gait`; recorded contacts are as last read; `gait_bench.py`.
- 2026-11-04: M8 G4: his kinematic relocation ported (`KinematicRelocation`); under SNOPT 7.5 it doesn't move fingers from his recorded starts (his stability constraint is violated with a zero gradient there); fingertip-IK proxy converges 4/20 vs his 12/20; in-grasp `target_term` selectable.
- 2026-11-04: Port fidelity audit; M8 superseded by M9 (faithful gait port). F0: recorded targets de-aliased (his loop stored the final targets in every entry), `load_gait_input` for his input files; his SNOPT was 7.5-1.4 like ours; his recorded runs most likely came from his C++ servers.
- 2026-11-04: M9 F1: the M8 changes to his gait methods removed (contact_in_grasp, kinematic_relocation rewrite, gait.py, gait_bench.py). F2: per-variant SNOPT options as in his servers, SNOPT default; benchmark unchanged bit for bit; rr_const still needs the shift under SNOPT with his options.
- 2026-11-04: M9 F3: pyOpt (madebr fork = 1.2.0 + Python 3 only, audited) built against SNOPT 7.5-1.4 by `scripts/build_pyopt.sh`; reproduces TP37 and his recorded SNOPT option block.
- 2026-11-05: M9 P1: his Python gait code on Python 3 (`in_grasp.bala`, `bala_gait`), patch-checked provenance; reproduces every contact read of his loop; his committed Python servers can't run his loop (documented, tested).
- 2026-11-05: M9 P2: his 2017 C++ stack vendored ROS-free (optimization_pkg, pcl_mesh_tools, robot_kdl, libccd single precision) and his gait problems compiled unmodified; his relocation server's shell ported (`in_grasp.gait2017`). His recorded relocations score this problem's optimum cost (87 % of 620 steps at our median, 605 within our range).
- 2026-11-05: M9 P2: his three in-grasp servers' shells ported (`cpp/gait2017_in_grasp.cpp`); only gait_traj runs as committed (sd doesn't link, sd/dpt `c_tol` sizes rejected; toggles for P3); reachable hulls reconstructed from his 2017 workspace meshes; his loop converges on banana_0 with his C++ servers.
- 2026-11-05: M9 P3: step-level provenance (his relocations = his final C++ server: 87 % of 620 steps at its median cost vs 16 % for his Python server) and loop validation (his C++ relocation + gait_traj servers converge on 9–14 of 20 starts per seed, his 12; 76 % per-loop agreement; sd/dpt with fixes 0–7). P4: the gait viewer plans a run with his loop and servers.
- 2026-11-05: M9 P5: README (his gait loop, the viewer's planning), M10 recorded as later work; M9 done except the ppnf comparison.
- 2026-11-05: M9 P2 closed: his ppnf fork's `evolve` and his 2017 snopt-interface C API match upstream ppnf and our shim, so the SNOPT path doesn't explain rr_const's need for the shift (his pagmo2 fork is the remaining unchecked piece). M9 done.
- 2026-12-10: M11: Lightning Grasp grasp demo on the Allegro V5 (the new `in-grasp-demo`; `--benchmark` for his). One hand model: `assets/allegro_v5/` (from ll4ma's V5 at `builder`'s commit, checked against the lab robot), `hand.py` specs, V5 the default; his V4 for his benchmark and gait code. `grasps/` (Lightning Grasp worker, client, cache, `in-grasp-grasps`), `objects.catalog()`, `viz/grasp_demo.py`, `viz/planning.py` (shared with the benchmark demo). 184 tests (27 new, one GPU). On thumb-reachable goals the planner gets within 2 mm / 2° 95–98 % of the time on the V5.
- 2026-12-11: M11 contacts and settings: rr_const's drift limit made explicit (`drift_limit`, `wr_for_drift`; his rr weights allow 44.7 mm, his benchmark drifts 43 mm), the grasp demo at 5 mm with a contact-holding seed (`rigid.py`), reachable goals the fingers can follow, a contact table in Result; YAML settings (`config.py`, `configs/planner.yaml`, `planner_bala.yaml`, `grasps.yaml`) with `--planner-config`, `--grasp-config`, `--config`, `--print-config` and Save settings. 237 tests (47 new). On goals the fingers can follow: 88 % reached, drift 0.6 mm median (his settings: 100 %, 19 mm).
- 2026-12-11: `uv run in-grasp-fetch-ycb` downloads the YCB meshes from the lab's Hugging Face dataset (ll4ma-lab/ycb-fixed-meshes @8d79bdf, 78 objects, 673 MB, hashes checked) into git-ignored `assets/ycb/`, now `ycb_root()`'s default; the files match the gepetto_solvers copy byte for byte. 190 tests (6 new, offline).
- 2026-12-10: The repo becomes a uv project (`pyproject.toml` at the root, `uv sync`, `uv.lock`) built against Ubuntu 22.04's C++ libraries; the conda env, `environment.yml` and `install_ppnf.sh` are gone. `cmake/deps.cmake` builds IPOPT 3.14.19, pagmo2 2.20.0 and ppnf @687a453 on the first configure; SNOPT, pyOpt and a new `build_pykdl.sh` (PyKDL 1.5.1) build with the system compilers. Fixes for Ubuntu's older libraries: ppnf on Boost 1.74 (`boost::dll::import`), `urdf_parser.h` from urdfdom 3, MPI for Ubuntu's VTK. 157 tests pass, as in the conda env; ctest 5/5. The SNOPT benchmark is bit for bit the 2026-11-03 one (all 500 solves); with IPOPT the relaxed methods are within 0.6 mm goal for goal, and the baselines, which IPOPT already solved poorly, move within tolerance (ik-rigid success 42 → 38 %, point-contact 2 → 1 %) with Ubuntu's MUMPS 5.4 and reference LAPACK.
