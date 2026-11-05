# `in_grasp.bala`: Bala's Python 2 gait code on Python 3

These are his files, run without ROS (MIGRATION.md M9 P1). Each copy is
`2to3(original at a pinned revision)` plus the edits in `patches/<file>.patch`, a unified diff
against that 2to3 output. `vendor.py` holds the manifest (file → repo, revision, path). Its `check()`
(`tests/test_bala_port.py`) rebuilds every diff from the original source, so a copy can't differ from
his code by anything its patch doesn't show. After editing a copy, run
`python -m in_grasp.bala.vendor update` and review the patch.

## Sources

| Copies | From | Revision | Why that revision |
|---|---|---|---|
| `grasp_gaits/` (gait loop, kinematic relocation server, `frames`, `grasp_class`, `splocs`, `util`), `in_hand_manipulation/hand_contact_point_server.py`, `in_grasp_manipulation/` (in-grasp gait server, its cost, `traj_opt`, the pyOpt wrapper and functions, its `kdl_allegro_model` + `handModel`) | this repo | ddbda3c (2018-01-09) | The commit that added his recorded runs. Everything is unchanged since, except `grasp_class.py` and `in_grasp_manipulation/python/kdl_allegro_model.py` |
| `ll4ma_kdl/` (`kdl_allegro_model`, `handModel`): what the relocation and contact servers import (`ll4ma_kdl/scripts` on `sys.path`) | `ll4ma_kdl` | 02a3440 (2017-03-31) | Current until 2018-03 |
| `pykdl_utils/`, `hrl_geom/` (`KDLKinematics`, `kdl_tree_from_urdf_model`, `PoseConv`, `transformations`) | `hrl-kdl` (gt-ros-pkg) | d2f3bd1 (2017-06-16) | Current until 2018-04 |
| `data/urlg_robots_description/urdf/allegro_right/allegro_hand_description_right.urdf` | `ll4ma_robots_description` (then `urlg_robots_description`) | e6c25aa (2018-01-06) | The kinematics (origins, axes, limits) are identical across the run window (2017-10 … 2018-01) |
| `data/in_grasp_manipulation/urdf/allegro.urdf` | this repo | ddbda3c | The file his in-grasp model loads; 2019 changed only mesh package paths. Also the URDF of his C++ servers (`in_grasp.gait2017`) |
| `data/urlg_robots_description/meshes/allegro/convex_hull/vertices/*.ply` (7 hand convex-hull vertex clouds, byte-identical) | `ll4ma_robots_description` | a3f4eff (2017-06-11) | Unchanged until 2018-08 (f45812a added the BioTac tip). Read by his C++ servers' collision checker |

The external clones are in `~/pkgs/bala_deps/` (`$BALA_DEPS`).

## What the patches change (all environment, except the marked shell items)

- **Python 3 / NumPy 2.** `2to3` (in the baseline) covers `print`, `except`, `has_key`, `xrange`, `dict.keys()` and the like. On top of it:
  - integer `/` → `//` where Python 2 divided integers (`len(q0)/m`, `m/2`, `T_/t`);
  - `file(` → `open(`;
  - `np.mat` → `np.asmatrix` (removed in NumPy 2, same semantics);
  - `np.asfarray(a)` → `np.asarray(a, dtype=float)`;
  - `int(t_step)` of a 1-element array → `int(np.asarray(t_step).reshape(()))`;
  - `collections.Iterable` → `collections.abc.Iterable`;
  - PyKDL ≥ 1.5 renamed `Joint.None` to `Joint.Fixed`.
- **Imports.** ROS imports (`rospy`, `rospkg`, `roslib`, `*_msgs.msg`, `*.srv`) come from `in_grasp.bala.ros`, the in-process stand-in that keeps the ROS contract (below). His bare imports between his modules become package-relative. His servers ran as separate processes; here two `kdl_allegro_model` copies share one, so bare names would collide. `sys.path.insert` and `rospkg` lookups of packages that no longer exist are commented out (`# [port]`), keeping his line numbers.
- **Paths.**
  - `/home/bala/object_models/` → `ros.object_models()`: the YCB `google_16k` folders under his object names, as symlinks.
  - His in-grasp model's working-directory-relative `../urdf/allegro.urdf` → `data/in_grasp_manipulation/urdf/allegro.urdf`.
  - His input files are Python 2 pickles of genpy messages, read with `ros.load_py2_pickle`.
- **Stand-ins (`stubs/`)** for rviz markers (`viz_markers`), trajectory publishing (`trajectory_pub`) and `in_grasp_client`. They're imported by his loop and server, aren't part of the methods, and every call does nothing.
- **Optional imports.** `grasp_class` imports `gdist` and `pathos` for functions the gait code doesn't call. They're guarded, so they're `None` when not installed.
- **Script entry points.** `in_grasp_sd_server.py` ran `main()` on import; that's now under `if __name__ == '__main__'`. The shell (`in_grasp.bala_gait`) does what each `__main__` did.
- **Shell (changes how his code is driven, not what it computes).** `get_gait_plan` takes the finger order `P` as a parameter. His loop hard-coded `P=[0,1,2,3]`; his sugar_box runs used the commented-out `[3,2,1,0]`.

## The ROS stand-in (`ros.py`)
- **Messages behave like genpy's:** field order, defaults, and positional construction with exactly one value per field, else `TypeError`.
- **Services use the definitions in force when his runs were recorded:** `RelocateFingerKin` from before ddbda3c, `InGraspManipulationSd`, `GetHandContact`.
- **A call copies the request and response as ROS serialization would.** Values are checked against field types; anything with `__float__` passes for a float, as `struct.pack` allowed; primitive arrays arrive as tuples. Neither side shares objects with the other. His relocation server writes into the request's joint state.

**His defects, kept** (`ros.SHELL_FIXES`, off by default, lets the first two pass):
1. `relocate_finger_kinematic_server.py` returns 3 values for `RelocateFingerKin`'s 4 response fields, which genpy rejects (`fill_missing_response_fields`).
2. `in_grasp_sd_server.py` reads `req.f_index[i].data`, but `f_index` is `int16[]` (`f_index_as_int64`).
3. `cost_relaxed_rigid_gait.py` reads `linear_finger_poses`, which nothing sets, at every step after the first, so his in-grasp server can't run his loop's T = 10. Not toggleable: it's in his method's code.

So his loop can't complete with his committed Python servers; his recorded runs came from his C++ servers (MIGRATION.md M9).
