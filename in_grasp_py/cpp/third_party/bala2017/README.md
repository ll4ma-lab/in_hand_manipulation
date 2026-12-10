# Bala's 2017 C++ gait stack, ROS-free

These are the dependencies of his final committed 2017 gait servers (MIGRATION.md M9 P2), as they
were when those servers were last committed. His gait problems themselves are **not** copied:
`bala2017.cmake` compiles them unmodified, from their original locations in this repo:

- `in_hand_manipulation/src/problems/finger_gaiting_fns_sd.cpp` (2017-10-18);
- `in_grasp_manipulation/src/problems/old/in_grasp_gait{,_traj}.cpp`.

His ROS service shells are ported line by line as `in_grasp_py/cpp/gait2017_*.cpp`:

- `gait2017_relocation.cpp`: `finger_gaiting_sd_server.cpp`.
- `gait2017_in_grasp.cpp`: `in_grasp_{sd,dpt,gait_traj}_server.cpp`, as one file compiled once per
  server.

Python reaches them through `in_grasp.gait2017`. As committed, the sd server doesn't link. Its
wrapper calls `sparse_gradient` and `gradient_sparsity`, which his final `in_grasp_gait.cpp` comments
out. So it is built with the wrapper his other two servers include, a marked shell fix.

Each file here is the original at a pinned revision, plus the edits in `patches/<file>.patch`. The
manifest is `in_grasp.bala.vendor` (`MANIFEST`, `cpp:` entries). `tests/test_bala_port.py` rebuilds
every diff from the user's clones in `~/pkgs/bala_deps` (`$BALA_DEPS`). After editing a copy, run
`python -m in_grasp.bala.vendor update`.

| Here | His name | Repo @ revision | Why that revision |
|---|---|---|---|
| `include/optimization_pkg/` (`opt_problem{,_full}.hpp`, `trajectory_optimization{,_full}.hpp`, `pagmo_wrapper_full.hpp`, `debug.h`) | `optimization_pkg` | `ll4ma_opt_utils` @ 4936713 (2017-10-27) | The last revision with the wrappers his servers include |
| `include/pcl_mesh_tools/`, `src/collision_checker/`, `src/pcl_add/` (libccd convex collision checker, PCL helpers) | `pcl_mesh_tools` | `ll4ma_collision_wrapper` @ 9e52e83 (2017-11-20) | The first revision with the checker API his final sources call (`check_collisions(r_poses, link_idx)`, `check_self_collisions`, `add_obj_cloud(file, pose)`) |
| `include/ll4ma_kdl/`, `src/manipulator_kdl/` (`robotKDL`) | `ll4ma_kdl` | `ll4ma_kdl` @ 990f089 (2017-10-10) | Current at his relocation sources' last commit (has `getFKEigen`) |
| `libccd/src/`, `include/ccd/simplex.h` | `ccd` | `libccd` @ 5677d38 (2017-11-14) | master when his install script cloned it (2017-12). Built **single precision**, its default and his build; `-DBALA2017_CCD_DOUBLE=ON` builds double. His `~/local/include/ccd` also held the internal `simplex.h` his checker includes |

PCL comes from the system (Ubuntu 22.04's 1.12; the conda-forge build used until 2026-12 had 1.15; his was ROS Kinetic's 1.7). `kdl_parser` is the ROS-free one in
`ll4ma/src/kdl_parser.cpp`.

## What the patches change

Environment only. No line of his methods changes:

- **ROS removed:** `ros/`, `tf/`, `pcl_ros/`, message and service includes, publishers, subscribers
  and service clients.
  - `#if 0` blocks hold the checker's `create_publisher`, `pcl_callback` and its service-client
    `add_obj_cloud`.
  - `publish_robot_objects()` is a no-op, and publish calls are commented out.
  - `robotKDL`'s `ros::NodeHandle` constructor is under `#if 0`.
- **Includes:** made absolute (`ll4ma_kdl/manipulator_kdl/robot_kdl.h`). `trajectory_optimization_full.hpp`
  includes `opt_problem_full.hpp`. pagmo's SNOPT header is guarded. An explicit `boost/format` is
  added where PCL 1.7 had pulled it in.
- **Newer libraries:** urdfdom 6 holds `std::shared_ptr` (`auto` iterator in `robotKDL::urdfParser`).
  `ll4ma_compat/urdf_model.hpp` gains `initFile`.

Each change carries a `[port]` comment, and the patch shows his original lines.

## Inputs his servers read

- **Hand convex-hull vertex clouds** and **URDF:** `in_grasp/bala/data`. See
  `src/in_grasp/bala/PROVENANCE.md`.
- **Object cloud:** his `/home/bala/object_models/<obj>/google_16k/vertices.ply` is not available.
  YCB's `nontextured.ply` stands in for it (`in_grasp.gait2017`).
- **Reachable-workspace hulls** `reachable_cvx_*.ply`, lost. All three in-grasp servers load them,
  but only the sd and dpt servers' problem reads them; gait_traj's has that term commented out.
  They are reconstructed from his 2017 workspace meshes (`in_grasp.gait2017.reachable_hulls`).
