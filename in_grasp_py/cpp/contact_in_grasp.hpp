// Port of Bala's gait-time in-grasp step (MIGRATION.md M8, G3): in_grasp_manipulation/python/
// in_grasp_sd_server.py + cost_relaxed_rigid_gait.py, solved with pagmo instead of pyOpt.
//
// The object moves rigidly with the thumb; target contact points (one per finger, fixed on the
// object) should end inside each finger's reachable workspace. Variables: the joint configurations
// u_1..u_T (u_0 = the start). Cost, as his: per step t < T the squared relaxed-rigidity terms
// (finger position in the thumb frame, the y component of the orientation difference); at u_T the
// L1 rigidity terms plus wp x the target term. Constraints: joint limits, |u_t+1 - u_t| <= 10.1.
//
// Changed with the user (decision log, 2026-11-03): the target term is the L1 distance from each
// target to where its finger touches the object at the start (fixed in palm_link), i.e. the object
// moves so the targets come to the fingers, the intent of the SVD rigid fit his gait loop computed
// and never used. His term was the distance from the targets to reachable-workspace meshes,
// applied, through trimesh's sign and inverted meshes, to targets inside them and only when more
// than 2 qualified; the workspace distance is still reported. Gradients are central differences of
// this cost (his were pseudo-inverse steering directions).
#pragma once

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "planner.hpp"  // SolverOptions, kDof

namespace in_grasp
{
/// Signed distance of a workspace mesh on a regular grid (positive outside), as in_grasp.sdf.
struct DistanceGrid
{
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  double pitch = 0.0;
  std::array<int, 3> shape{0, 0, 0};
  std::vector<float> values;  // C order, shape[0] x shape[1] x shape[2]

  bool empty() const { return values.empty(); }
  /// Value and gradient by trilinear interpolation; outside the grid, the boundary value plus the
  /// distance to the grid box (gradient pointing away from it).
  double eval(const Eigen::Vector3d &p, Eigen::Vector3d *grad = nullptr) const;
};

struct ContactInGraspRequest
{
  Eigen::VectorXd init_joints;         // 16
  Eigen::Matrix4d object_pose = Eigen::Matrix4d::Identity();  // palm_link
  Eigen::Matrix<double, 4, 3> targets = Eigen::Matrix<double, 4, 3>::Zero();  // per finger, palm_link
  // Where each finger touches the object now (palm_link); default: the fingertips at init_joints.
  std::optional<Eigen::Matrix<double, 4, 3>> contacts;
  // "contacts": the L1 distance from the targets to the contacts (default); "workspace": the G3 term,
  // the L1 distance of targets outside their finger's workspace to it.
  std::string target_term = "contacts";
  std::vector<int> fingers{0, 1, 2, 3};
  int T = 10;
  // His server's hard-coded [wp, wr, wo, wl, max_iter]; wr and wo are divided by T, as he did.
  std::vector<double> weights{100.0, 10.0, 0.1, 0.0, 50.0};
};

struct ContactInGraspResult
{
  Eigen::MatrixXd joint_traj;           // (T+1) x 16, row 0 = init_joints
  Eigen::Matrix4d final_object_pose;    // thumb FK x the start offset
  double contact_distance_start = 0;    // summed L1 distance of the targets to the contacts
  double contact_distance_end = 0;
  double workspace_distance_start = 0;  // summed L1 distance of targets outside their workspaces
  double workspace_distance_end = 0;
  double solve_time = 0.0;
  double initial_cost = 0.0;
  double final_cost = 0.0;
  double max_constraint_violation = 0.0;
  bool feasible = false;
  int solver_status = 0;
  std::string solver;
};

class ContactInGraspPlanner
{
public:
  explicit ContactInGraspPlanner(const std::string &urdf_path);
  ~ContactInGraspPlanner();
  ContactInGraspPlanner(const ContactInGraspPlanner &) = delete;
  ContactInGraspPlanner &operator=(const ContactInGraspPlanner &) = delete;

  /// Reachable workspace of `finger` (palm_link), as a signed-distance grid.
  void set_workspace(int finger, const DistanceGrid &grid);

  /// Not thread-safe (SNOPT); serialize calls.
  ContactInGraspResult plan(const ContactInGraspRequest &req, const SolverOptions &opts = {});

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace in_grasp
