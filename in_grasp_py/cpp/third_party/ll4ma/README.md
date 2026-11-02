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

The upstream repos are on Bitbucket (`robot-learning/ll4ma_kdl`, `robot-learning/ll4ma_opt_utils`). See [docs/ROS_MIGRATION_TODO.md](../../../../docs/ROS_MIGRATION_TODO.md) for their state.

Build notes:
- `LL4MA_COLLISION_MODEL=false` is a public compile definition. Collision checking needs `ll4ma_collision_wrapper` (KrisLibrary, CGAL), and it's a stub in the in-grasp methods anyway.
- With GCC 15 the base class's empty virtual stubs (`opt_problem_base.hpp:76-87`) and `optProblem::gradient` (`in_grasp_opt_problem.hpp:37`) warn "no return statement". They are never called: the sparse-gradient path is used (`SPARSE_GRADIENT=true`), and every other stub is overridden.
