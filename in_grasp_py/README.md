# in_grasp_py

A ROS-free Python 3 interface to the relaxed-rigidity in-grasp manipulation planner (`../in_grasp_manipulation`), plus viser demos.

**Status:** M1 done (replay viewer). See [../MIGRATION.md](../MIGRATION.md) for the roadmap, the architecture and what each milestone adds.

## Replay viewer

The replay viewer steps through Bala's stored benchmark trajectories. For each step it shows:
- the Allegro hand;
- the object following the thumb;
- a translucent ghost at the desired pose;
- the object's path.

It's pure Python (viser, yourdfpy, trimesh, scipy), and until the `ihm` env exists (M2) it runs in `gepetto_py10`:

```bash
cd in_grasp_py
PYTHONPATH=src conda run -n gepetto_py10 python -m in_grasp.viz --replay   # http://localhost:8080
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 conda run -n gepetto_py10 python -m pytest -q
```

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

The full environment for the planner bindings (M2+) is described by `environment.yml`:

```bash
conda env create -f environment.yml   # env "ihm"
```
