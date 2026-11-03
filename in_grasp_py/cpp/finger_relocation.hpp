// ROS-free port of Bala's 2018 finger relocation service (finger_relocation/src/fg_server.cpp@15c9c78,
// fgPlanner::fg_call): plan one finger's trajectory to a new contact point on the object while the
// other fingers stay put, with his FCL collision layer (MIGRATION.md M8, G2).
//
// Conventions: poses in palm_link; joints ordered index, middle, ring, thumb x 0..3; the object is a
// binvox voxelisation of its mesh (in_grasp.binvox) placed at a pose.
#pragma once

#include <memory>
#include <string>

#include <Eigen/Core>

#include "planner.hpp"  // SolverOptions

namespace in_grasp
{
/// Mirrors the request of his RelocateFingerKin service.
struct RelocationRequest
{
  Eigen::VectorXd init_joints;    // 16
  int finger = 0;
  Eigen::Vector3d target = Eigen::Vector3d::Zero();         // desired contact point (palm_link)
  Eigen::Vector3d target_normal = Eigen::Vector3d::Zero();  // passed through; unused by his problem
  Eigen::VectorXd target_joints;  // optional (4): a joint-space target for the finger instead
  int T = 10;
  Eigen::MatrixXd initial_jtraj;  // optional seed: (T+1) x 16, or a few rows to interpolate toward
};

struct RelocationResult
{
  Eigen::MatrixXd joint_traj;      // (T+1) x 16, row 0 = init_joints; only `finger` moves
  Eigen::Vector3d final_tip;       // fingertip position at the last step
  double solve_time = 0.0;
  double initial_cost = 0.0;
  double final_cost = 0.0;
  double max_constraint_violation = 0.0;
  bool feasible = false;           // all constraints within c_tol (1e-4)
  int solver_status = 0;
  std::string solver;
};

class FingerRelocator
{
public:
  /// His 2018 setup: robotKDL with the 12 collision links, handEnv(octree_resolution).
  explicit FingerRelocator(const std::string &urdf_path, double octree_resolution = 0.002);
  ~FingerRelocator();
  FingerRelocator(const FingerRelocator &) = delete;
  FingerRelocator &operator=(const FingerRelocator &) = delete;

  /// Object from a binvox file of its mesh, at `pose` (mesh frame in palm_link).
  void set_object(const std::string &binvox_path, const Eigen::Matrix4d &pose);
  void set_object_pose(const Eigen::Matrix4d &pose);

  /// Not thread-safe (shared collision state, SNOPT); serialize calls.
  RelocationResult plan(const RelocationRequest &req, const SolverOptions &opts = {});

  Eigen::Vector3d fingertip(const Eigen::VectorXd &q, int finger) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace in_grasp
