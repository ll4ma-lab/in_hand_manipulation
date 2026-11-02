# in_grasp_py

A ROS-free Python 3 interface to the relaxed-rigidity in-grasp manipulation planner (`../in_grasp_manipulation`), plus viser demos.

**Status:** M1 done (replay viewer); M2 done (ROS-free C++ planner, IPOPT). See [../MIGRATION.md](../MIGRATION.md) for the roadmap, the architecture and what each milestone adds.

## Replay viewer

The replay viewer steps through Bala's stored benchmark trajectories. For each step it shows:
- the Allegro hand;
- the object following the thumb;
- a translucent ghost at the desired pose;
- the object's path.

It's pure Python (viser, yourdfpy, trimesh, scipy) and runs in the `ihm` env (see below):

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
| `viz/replay.py` | the viewer |

## C++ planner (M2)

Bala's method sources (`../in_grasp_manipulation/src/problems/*.cpp`) are compiled unmodified, without ROS:
- `cpp/third_party/ll4ma/` holds ROS-stripped copies of the few lab files they need; see its README.
- `cpp/planner.{hpp,cpp}` is a port of the ROS service handler.

Each method variant (`rr_const`, `rr_cost`) is built into its own library.

```bash
conda env create -f environment.yml          # env "ihm" (conda-forge: pagmo+IPOPT, KDL, urdfdom, GCC)
conda run -n ihm cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=$HOME/miniconda3/envs/ihm
conda run -n ihm cmake --build build
conda run -n ihm ctest --test-dir build --output-on-failure    # smoke tests + "no ROS headers" check
conda run -n ihm build/in_grasp_smoke_rr_const                 # plans benchmark goal #0 with IPOPT
```

SNOPT, the solver Bala used, goes through `pagmo_plugins_nonfree`. That plugin isn't on conda-forge, so build it into the env with:

```bash
conda activate ihm && bash scripts/install_ppnf.sh
```

Then re-run CMake; it prints `SNOPT support ON`. The SNOPT library itself (`libsnopt7_c.so`) is licensed: build it outside the repo (MIGRATION.md M5) and pass its path at runtime. Without the plugin, the planner builds with IPOPT only.
