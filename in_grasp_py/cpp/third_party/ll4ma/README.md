# Vendored ll4ma pieces (ROS removed)

These are the minimum lab (LL4MA, University of Utah) sources the in-grasp planner needs, with ROS stripped out. Each original keeps its include path, so `in_grasp_manipulation/src/problems/*.cpp` compiles against them unmodified. License: [LICENSE](LICENSE) (BSD-3-Clause, University of Utah) unless a file header says otherwise.

| File | Upstream | Changes |
|---|---|---|
| `include/ll4ma_kdl/manipulator_kdl/robot_kdl.h` | ll4ma_kdl `main@78fa833`, same path | ROS, tf, eigen_conversions, geometry_msgs and `urdf/model.h` includes replaced by `ll4ma_compat/*`; `debug.h` include made absolute; the two `ros::NodeHandle` constructors and `read_tree_param` removed; always uses KDL's own `chainjnttojacdotsolver.hpp` (no `XENIAL_BUILD`) |
| `src/robot_kdl.cpp` | ll4ma_kdl `main@78fa833`, `src/manipulator_kdl/robot_kdl.cpp` | `robot_kdl.h` include made absolute; `read_tree_param` and the two `ros::NodeHandle` constructors removed. Everything else is verbatim. |
| `include/ll4ma_kdl/debug.h` | ll4ma_kdl `main@78fa833` | verbatim |
| `include/ll4ma_opt_utils/problems/opt_problem_base.hpp`, `src/opt_problem_base.cpp` | ll4ma_opt_utils `main@4ea5bfa`, `ll4ma_opt_utils/` | verbatim |
| `include/ll4ma_opt_wrapper/debug.h` | ll4ma_opt_utils `main@4ea5bfa`, `ll4ma_opt_wrapper/include/` | verbatim |
| `include/ll4ma_opt_wrapper/pagmo_opt/wrapper.hpp` | ll4ma_opt_utils `main@4ea5bfa`, `ll4ma_opt_wrapper/include/` | the (unused) `pagmo_plugins_nonfree/snopt7.hpp` include is only made when `IN_GRASP_WITH_SNOPT` is defined |
| `include/kdl_parser/kdl_parser.hpp`, `src/kdl_parser.cpp` | ROS `kdl_parser` (BSD, Willow Garage) | reduced to `treeFromFile` / `treeFromString` / `treeFromUrdfModel` on urdfdom; logging via stderr |
| `include/ll4ma_compat/tf_matrix.hpp` | new | `tf::Matrix3x3` / `tf::Quaternion` subset with ROS tf's (Bullet's, zlib license) algorithms for `getRPY`, `setRPY`, `getRotation`, `setRotation`; `tf::matrixEigenToTF`, `tf::twistKDLToEigen`; `ROS_ERROR` → stderr |
| `include/ll4ma_compat/urdf_model.hpp` | new | `urdf::Model` (`initString` plus the `urdf::ModelInterface` members) on urdfdom |
| `include/ll4ma_collision_wrapper/libs/fcl/collision_checker.h`, `src/collision_checker.cpp` | ll4ma_collision_wrapper `391e5e6` (2018-04-12, the version Bala's 2018 finger relocation used), `libs/fcl/` | ROS, PCL, tf and service-message includes removed (urdf via `ll4ma_compat`, `ROS_ERROR` stand-in); `debug.h` include made absolute; `boost::shared_ptr` → urdfdom 6's `std::shared_ptr` types; `Vector3<S>` → `fcl::Vector3<S>` (ambiguous with Eigen 5's alias); nearest points no longer re-transformed (FCL ≥ 0.6 returns them in the world frame, the 2018 FCL in object frames); `loadModelPLY` throws (needs PCL; unused) |
| `include/ll4ma_collision_wrapper/debug.h`, `include/ll4ma_collision_wrapper/types/common.h` | ll4ma_collision_wrapper `391e5e6` | verbatim |
| `include/ll4ma_collision_wrapper/libs/pcl_add/pcl_eigen_conversion.h` | new (stands in for the PCL header of the same path) | declares `pclEigen` with only `loadBinvoxOctree`; provides the `std` and `Eigen` namespaces the original include chain did |
| `src/binvox_octree.cpp` | ll4ma_collision_wrapper `391e5e6`, `pclEigen::loadBinvoxOctree` from `src/libs/pcl_add/pcl_eigen_conversion.cpp` (itself octomap's `binvox2bt`, BSD) | verbatim |
| `include/in_hand_collision_lib/scene/hand_env.h`, `src/hand_env.cpp` | this repo, `in_hand_collision_lib` at `15c9c78` (2018-04-20, hardware-tested) | rviz marker functions (`visualization_msgs`) and `get_orient_contacts` (needs `ll4ma_kdl/utils/transforms.h`, unused by finger relocation) removed; `#pragma once` added |

The upstream repos are on Bitbucket (`robot-learning/ll4ma_kdl`, `robot-learning/ll4ma_opt_utils`, `robot-learning/ll4ma_collision_wrapper`). `ll4ma_collision_wrapper` declares no license (`package.xml`: `TODO`); like the other pieces, it is the same lab's code. See [docs/ROS_MIGRATION_TODO.md](../../../../docs/ROS_MIGRATION_TODO.md) for their state.

Build notes:
- `LL4MA_COLLISION_MODEL=false` is a public compile definition. Collision checking needs `ll4ma_collision_wrapper` (KrisLibrary, CGAL), and it's a stub in the in-grasp methods anyway.
- With GCC 15 the base class's empty virtual stubs (`opt_problem_base.hpp:76-87`) and `optProblem::gradient` (`in_grasp_opt_problem.hpp:37`) warn "no return statement". They are never called: the sparse-gradient path is used (`SPARSE_GRADIENT=true`), and every other stub is overridden.
- The collision pieces (`ll4ma_collision` library, `in_grasp._finger_gait` module) need conda-forge `fcl` 0.7 and `octomap`; without them the gait module is skipped. Build against the env's octomap: ROS 2 Humble's `/opt/ros/humble/share/octomap` (1.9) found through CMake's package registry produced a module loading two octomaps and crashing at exit, so the build ignores the registry and prefers `$CONDA_PREFIX`.
