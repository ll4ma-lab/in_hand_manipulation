// ROS-free port of in_grasp_manipulation/src/in_grasp_server.cpp (srvClass::in_grasp_call).
//
// planner.cpp is compiled once per method variant (in_grasp_rr_const.cpp, in_grasp_rr_cost.cpp,
// ...), because every variant defines the same class opt_problems::optProblem. Each variant
// therefore lives in its own library / extension module.
//
// Conventions match the original service: poses are 4x4 transforms in palm_link, joints are
// ordered index, middle, ring, thumb x joints 0..3, and the object moves rigidly with the thumb.
#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace in_grasp
{
inline constexpr int kNumFingers = 4;
inline constexpr int kJointsPerFinger = 4;
inline constexpr int kDof = kNumFingers * kJointsPerFinger;
inline constexpr int kThumb = 3;

/// Robot model. Defaults are in_grasp_manipulation/config/robot/allegro.yaml.
struct Config
{
  std::string urdf_path;
  std::vector<std::string> base_frames{"palm_link", "palm_link", "palm_link", "palm_link"};
  std::vector<std::string> ee_frames{"index_tip", "middle_tip", "ring_tip", "thumb_tip"};
  std::vector<std::string> joint_names{
      "index_joint_0", "index_joint_1", "index_joint_2", "index_joint_3",
      "middle_joint_0", "middle_joint_1", "middle_joint_2", "middle_joint_3",
      "ring_joint_0", "ring_joint_1", "ring_joint_2", "ring_joint_3",
      "thumb_joint_0", "thumb_joint_1", "thumb_joint_2", "thumb_joint_3"};
  /// hand_coll_links: the server builds link chains for these (unused by the in-grasp methods).
  std::vector<std::string> link_names{
      "index_link_0", "index_link_1", "index_link_2", "index_tip",
      "middle_link_0", "middle_link_1", "middle_link_2", "middle_tip",
      "ring_link_0", "ring_link_1", "ring_link_2", "ring_tip",
      "thumb_link_0", "thumb_link_1", "thumb_link_2", "thumb_tip"};
};

/// Mirrors in_grasp_manipulation/srv/InGraspManipulation.srv (request part).
struct Request
{
  Eigen::VectorXd init_joints;                                   // 16
  Eigen::Matrix4d object_pose = Eigen::Matrix4d::Identity();     // palm_link
  Eigen::Matrix4d desired_object_pose = Eigen::Matrix4d::Identity();
  /// [w_orientation, w_position (relaxed rigidity), w_desired, w_smooth, vel_limit, ...].
  /// Fewer than 6 entries get the server's default pose weights {1,1,1,0.1,0.1,0.1} appended.
  std::vector<double> weights;
  std::vector<int> fingers{0, 1, 2, 3};                          // must include the thumb (3)
  int rigid_finger = kThumb;                                     // only 3 is supported
  int T = 10;
  bool initialize_opt = true;
  Eigen::VectorXd final_joints;    // optional (16): seed by linear interpolation
  Eigen::MatrixXd initial_jtraj;   // optional ((T+1) x 16): seed with a previous trajectory
  /// Store the finger offsets by position in `fingers`, as the original server did, instead of by
  /// finger id (padded with identities so no read goes out of bounds). Regression checks only.
  bool legacy_finger_offsets = false;
};

struct SolverOptions
{
  std::string solver = "ipopt";      // "ipopt" | "snopt"
  std::string snopt_library;         // full path to the SNOPT C library (libsnopt7_c_ppnf.so)
  unsigned snopt_minor_version = 5;  // 7.x (7.5-1.4 is in hand); 2..6 share one C API, 7 is the newer one
  double time_limit = 0.0;           // seconds, <= 0 means none
  int max_iterations = 500;          // SNOPT major iterations / IPOPT max_iter
  unsigned seed = 0;                 // population seed (matters only with initialize_opt=false)
  unsigned verbosity = 0;            // pagmo algorithm verbosity
  /// Solve g(x) <= c_tol instead of g(x) <= 0 (see shifted_inequalities in planner.cpp). 1 / 0, or -1
  /// for the default: always with IPOPT; with SNOPT only for rr_const, which stalls without it. The
  /// benchmark's SNOPT runs (rr_cost and the baselines) reproduce Bala's results unshifted.
  int shift_inequalities = -1;
  /// Extra options for the chosen solver (SNOPT or IPOPT names), applied after the defaults above.
  std::map<std::string, int> integer_options;
  std::map<std::string, double> numeric_options;
};

struct Result
{
  Eigen::MatrixXd joint_traj;                 // (T+1) x 16, row 0 = init_joints
  std::vector<Eigen::Matrix4d> obj_traj;      // T+1 object poses
  Eigen::Matrix4d final_object_pose;
  // metrics
  double solve_time = 0.0;                    // seconds, solver evolve() only
  double initial_cost = 0.0;
  double final_cost = 0.0;
  double max_constraint_violation = 0.0;      // max(0, inequality constraints) at the result
  bool feasible = false;                      // all constraints within c_tol (1e-4)
  int solver_status = 0;                      // SNOPT INFO / Ipopt::ApplicationReturnStatus
  std::string solver;
};

class Planner
{
public:
  explicit Planner(const Config &config);
  ~Planner();
  Planner(const Planner &) = delete;
  Planner &operator=(const Planner &) = delete;

  /// Plans one in-grasp trajectory. Not thread-safe (SNOPT isn't); serialize calls.
  Result plan(const Request &req, const SolverOptions &opts = {}) const;

  /// Pose of finger f's tip in palm_link for a 16-joint configuration (planner's KDL model).
  Eigen::Matrix4d fingertip_pose(const Eigen::VectorXd &q, int finger) const;
  const std::vector<double> &lower_limits() const;
  const std::vector<double> &upper_limits() const;

  /// The method source this planner was compiled with, e.g. "rr_const".
  static const char *variant();
  static bool has_snopt();

  /// Throws std::invalid_argument when req can't be planned (see the shell fixes in MIGRATION.md M2).
  static void validate(const Request &req, const SolverOptions &opts);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace in_grasp
