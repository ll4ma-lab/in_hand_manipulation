// Port of the finger relocation Bala's recorded gait runs used (MIGRATION.md M8, G4):
// grasp_gaits/python/relocate_finger_kinematic_server.py (relocateServer.optimize, relocateOpt), the
// /regrasp_planner/relocate_finger (RelocateFingerKin) service automated_gait_planner.py called.
//
// One configuration of finger f's joints within their limits, starting at the current joints (his
// server passed all 16, but only f's have derivatives, so SNOPT leaves the others alone; IPOPT's
// barrier would move them, so the shell optimizes f's 4 and holds the others). Cost: the
// L1 distance from finger f's tip to the target. One constraint, 0 <= g <= 0.001, his "stability":
// g = |mean_y(index tip, middle tip) - thumb tip y| with finger f's tip moved and the others at the
// start. No collision and no contact: the object mesh his server loaded was never used. SNOPT with
// his options (Iterations limit 1000). His gradients are kept as he wrote them, though they are not
// the derivatives of his functions: cost -(target - tip)^T J, constraint [0, dy, 0] J with dy the
// tip's y displacement from the start (J = finger f's 3 x 4 position Jacobian). The lower bound
// g >= 0 always holds and is left out.
#pragma once

#include <memory>
#include <string>

#include <Eigen/Core>

#include "planner.hpp"  // SolverOptions, kDof

namespace in_grasp
{
struct KinematicRelocationRequest
{
  Eigen::VectorXd init_joints;  // 16
  int finger = 0;
  Eigen::Vector3d target = Eigen::Vector3d::Zero();  // palm_link
};

struct KinematicRelocationResult
{
  Eigen::VectorXd joints;  // 16
  Eigen::Vector3d final_tip = Eigen::Vector3d::Zero();
  double stability = 0.0;  // g at the result (his bound: 0.001)
  double solve_time = 0.0;
  double initial_cost = 0.0;
  double final_cost = 0.0;
  double max_constraint_violation = 0.0;
  bool feasible = false;
  int solver_status = 0;
  std::string solver;
};

class KinematicRelocator
{
public:
  explicit KinematicRelocator(const std::string &urdf_path);
  ~KinematicRelocator();
  KinematicRelocator(const KinematicRelocator &) = delete;
  KinematicRelocator &operator=(const KinematicRelocator &) = delete;

  /// Not thread-safe (SNOPT); serialize calls.
  KinematicRelocationResult plan(const KinematicRelocationRequest &req, const SolverOptions &opts = {});

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace in_grasp
