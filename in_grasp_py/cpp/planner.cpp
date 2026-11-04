// ROS-free port of srvClass::in_grasp_call() from in_grasp_manipulation/src/in_grasp_server.cpp.
// Step order and data layout follow the original; differences are marked "shell fix".

// Same order as the original server: the method header, then the pagmo wrapper.
// LL4MA_COLLISION_MODEL=false comes from the build (collision checking is a stub).
#include <in_grasp_manipulation/problems/in_grasp_opt_problem.hpp>
#include <ll4ma_opt_wrapper/pagmo_opt/wrapper.hpp>

#include <pagmo/algorithms/ipopt.hpp>
#ifdef IN_GRASP_WITH_SNOPT
#include <pagmo_plugins_nonfree/snopt7.hpp>
#endif

#include "planner.hpp"

#include <console_bridge/console.h>
#include <omp.h>

#include <algorithm>
#include <chrono>
#include <set>
#include <stdexcept>

#ifndef IN_GRASP_VARIANT
#error "IN_GRASP_VARIANT must name the method source (set by CMake add_variant)"
#endif

namespace in_grasp
{
namespace
{
constexpr double kConstraintTol = 1e-4;

// tf::Matrix3x3::getRPY of the rotation block, as the server does for the desired thumb pose.
void rpy_from_matrix(const Eigen::MatrixXd &T, double &r, double &p, double &y)
{
  tf::Matrix3x3 R(T(0, 0), T(0, 1), T(0, 2),
                  T(1, 0), T(1, 1), T(1, 2),
                  T(2, 0), T(2, 1), T(2, 2));
  R.getRPY(r, p, y);
}

// The methods write every inequality as a squared error, g(x) = w*|e|^2 <= 0, which has no strict
// interior and a zero gradient wherever it holds. SNOPT mostly copes within its feasibility
// tolerance (ppnf sets "Major feasibility tolerance" to min(c_tol) = 1e-4), but IPOPT reports the
// problem infeasible, and SNOPT on rr_const declares the start point optimal. This hands the solver
// the same effective bound, g(x) <= c_tol, explicitly (SolverOptions::shift_inequalities).
struct shifted_inequalities
{
  pagmo::con_optimization inner;
  double shift = 0.0;

  pagmo::vector_double fitness(const pagmo::vector_double &x) const
  {
    pagmo::vector_double f = inner.fitness(x);
    for (std::size_t i = 1 + inner.get_nec(); i < f.size(); ++i)
      f[i] -= shift;
    return f;
  }
  std::pair<pagmo::vector_double, pagmo::vector_double> get_bounds() const { return inner.get_bounds(); }
  pagmo::vector_double::size_type get_nic() const { return inner.get_nic(); }
  pagmo::vector_double::size_type get_nec() const { return inner.get_nec(); }
  pagmo::vector_double gradient(const pagmo::vector_double &x) const { return inner.gradient(x); }
  pagmo::sparsity_pattern gradient_sparsity() const { return inner.gradient_sparsity(); }
  std::string get_name() const { return inner.get_name() + " (inequalities shifted by c_tol)"; }
  pagmo::thread_safety get_thread_safety() const { return pagmo::thread_safety::none; }
};

// MUMPS (IPOPT's linear solver) runs OpenMP regions on the calling thread. On these small KKT
// systems, using every core is ~2x slower than one thread and makes results differ run to run
// (~1e-13). Solve on one thread and restore the caller's setting afterwards.
struct one_omp_thread
{
  int saved = omp_get_max_threads();
  one_omp_thread() { omp_set_num_threads(1); }
  ~one_omp_thread() { omp_set_num_threads(saved); }
};
}  // namespace

struct Planner::Impl
{
  manipulator_kdl::robotKDL robot_kdl;

  explicit Impl(const Config &c)
    : robot_kdl(c.urdf_path, c.base_frames, c.ee_frames, c.link_names, std::vector<double>{0.0, 0.0, -9.8})
  {
    std::vector<std::string> j_names = c.joint_names;
    robot_kdl.getJointLimits(j_names, robot_kdl.up_bounds, robot_kdl.low_bounds);
  }
};

Planner::Planner(const Config &config)
{
  if (config.ee_frames.size() != kNumFingers || config.base_frames.size() != kNumFingers ||
      config.joint_names.size() != kDof)
    throw std::invalid_argument("Config must have 4 base/ee frames and 16 joint names");
  // robotKDL parses the URDF once per chain, and urdfdom warns every time about allegro.urdf's
  // undefined (visual-only) materials. Keep urdfdom's errors.
  console_bridge::setLogLevel(console_bridge::CONSOLE_BRIDGE_LOG_ERROR);
  impl_ = std::make_unique<Impl>(config);
  if (impl_->robot_kdl.getNumChains() != kNumFingers || impl_->robot_kdl.dof != kDof)
    throw std::runtime_error("Failed to build the KDL model from " + config.urdf_path);
}

Planner::~Planner() = default;

const char *Planner::variant() { return IN_GRASP_VARIANT; }

bool Planner::has_snopt()
{
#ifdef IN_GRASP_WITH_SNOPT
  return true;
#else
  return false;
#endif
}

const std::vector<double> &Planner::lower_limits() const { return impl_->robot_kdl.low_bounds; }
const std::vector<double> &Planner::upper_limits() const { return impl_->robot_kdl.up_bounds; }

Eigen::Matrix4d Planner::fingertip_pose(const Eigen::VectorXd &q, int finger) const
{
  if (q.size() != kDof)
    throw std::invalid_argument("q must have 16 joints");
  if (finger < 0 || finger >= kNumFingers)
    throw std::invalid_argument("finger must be in 0..3");
  Eigen::MatrixXd T;
  impl_->robot_kdl.getFK(finger, q.segment(finger * kJointsPerFinger, kJointsPerFinger), T);
  return T;
}

void Planner::validate(const Request &req, const SolverOptions &opts)
{
  // shell fix: the server indexed these without checks.
  if (req.init_joints.size() != kDof)
    throw std::invalid_argument("init_joints must have 16 entries");
  if (req.rigid_finger != kThumb)
    throw std::invalid_argument("rigid_finger must be 3 (the thumb is hardcoded in the server and methods)");
  if (req.fingers.empty() || req.fingers.size() > kNumFingers)
    throw std::invalid_argument("fingers must list 1..4 finger ids");
  std::set<int> seen;
  for (int f : req.fingers)
  {
    if (f < 0 || f >= kNumFingers)
      throw std::invalid_argument("finger ids must be in 0..3");
    if (!seen.insert(f).second)
      throw std::invalid_argument("finger ids must be unique");
  }
  if (!seen.count(req.rigid_finger))
    throw std::invalid_argument("fingers must include the rigid finger (3)");
  if (req.weights.size() < 5)
    throw std::invalid_argument("weights needs at least 5 entries [wo, wr, wd, wi, vel_limit]");
  if (req.T < 1)
    throw std::invalid_argument("T must be >= 1");
  if (req.final_joints.size() != 0 && req.final_joints.size() != kDof)
    throw std::invalid_argument("final_joints must be empty or have 16 entries");
  if (req.initial_jtraj.size() != 0 && req.initial_jtraj.cols() != kDof)
    throw std::invalid_argument("initial_jtraj must have 16 columns");
  if (opts.solver == "snopt")
  {
    if (!has_snopt())
      throw std::invalid_argument("built without SNOPT support (pagmo_plugins_nonfree not found at build time)");
    if (opts.snopt_library.empty())
      throw std::invalid_argument(
          "solver='snopt' needs snopt_library (libsnopt7_c_ppnf.so, scripts/build_snopt.sh)");
  }
  else if (opts.solver != "ipopt")
  {
    throw std::invalid_argument("solver must be 'snopt' or 'ipopt'");
  }
}

Result Planner::plan(const Request &req, const SolverOptions &opts) const
{
  validate(req, opts);
  manipulator_kdl::robotKDL &robot_kdl_ = impl_->robot_kdl;

  const Eigen::VectorXd &joints_0 = req.init_joints;

  vector<Eigen::MatrixXd> data_mat;
  vector<vector<double>> data_arr;

  // Get initial object to thumb frame:
  Eigen::MatrixXd obj_mat = req.object_pose;

  Eigen::MatrixXd thumb_mat;
  robot_kdl_.getFK(3, joints_0.segment(12, 4), thumb_mat);

  Eigen::MatrixXd obj_offset = thumb_mat.inverse() * obj_mat;

  // convert desired object pose to thumb pose:
  Eigen::MatrixXd des_obj_mat = req.desired_object_pose;
  Eigen::MatrixXd des_thumb_mat = des_obj_mat * obj_offset.inverse();

  vector<double> des_pose;
  des_pose.resize(6);
  des_pose[0] = des_thumb_mat(0, 3);
  des_pose[1] = des_thumb_mat(1, 3);
  des_pose[2] = des_thumb_mat(2, 3);
  rpy_from_matrix(des_thumb_mat, des_pose[3], des_pose[4], des_pose[5]);

  // Relaxed rigidity data:
  // [des_obj_pose(6x1), rigid_finger,fingers(4x1),position_offset(n_f*3),orientation_offset(n_f*3)]
  vector<int> fingers = req.fingers;
  vector<double> fingers_d(fingers.begin(), fingers.end());
  vector<double> weights = req.weights;
  if (weights.size() < 6)
  {
    vector<double> pose_weights = {1.0, 1.0, 1.0, 0.1, 0.1, 0.1};
    weights.insert(weights.end(), pose_weights.begin(), pose_weights.end());
  }
  vector<double> r_fin;
  int r_f = req.rigid_finger;
  r_fin.resize(1, r_f);
  data_arr.resize(4 + fingers.size() + 1);
  data_arr[0] = des_pose;
  data_arr[1] = weights;
  data_arr[2] = r_fin;
  data_arr[3] = fingers_d;

  Eigen::VectorXd thumb_pose;
  robot_kdl_.getFK(r_f, joints_0.segment(12, 4), thumb_pose, true);
  vector<double> thumb_pose_arr(thumb_pose.data(), thumb_pose.data() + thumb_pose.size());
  data_arr[4 + fingers.size()] = thumb_pose_arr;

  // compute offsets in thumb frame:
  Eigen::MatrixXd thumb_inv = thumb_mat.inverse();
  Eigen::VectorXd f_pose;
  Eigen::MatrixXd f_mat;
  vector<double> orient_offset;
  // shell fix: the methods read data_mats_[finger id], but the server pushed the offsets in
  // `fingers` order, which only agrees when the non-rigid fingers are 0..k-1. Store by id
  // (legacy_finger_offsets keeps the old layout, for regression checks).
  data_mat.assign(kNumFingers, Eigen::MatrixXd::Identity(4, 4));
  for (int i = 0; i < int(fingers.size()); ++i)
  {
    int f = int(fingers_d[i]);
    robot_kdl_.getFK(f, joints_0.segment(f * 4, 4), f_mat);

    // Compute offset matrix:
    Eigen::MatrixXd offset_mat = thumb_inv * f_mat;
    data_mat[req.legacy_finger_offsets ? i : f] = offset_mat;
    robot_kdl_.getFK(f, joints_0.segment(f * 4, 4), f_pose, true);

    Eigen::VectorXd pose_diff = thumb_pose - f_pose;
    vector<double> position_offset;
    position_offset.resize(pose_diff.size());

    pose_diff[0] = offset_mat(0, 3);
    pose_diff[1] = offset_mat(1, 3);
    pose_diff[2] = offset_mat(2, 3);

    // Compute orientation offset:
    vector<double> thumb_orient(thumb_pose_arr.data() + 3, thumb_pose_arr.data() + 6);
    vector<double> f_orient(f_pose.data() + 3, f_pose.data() + 6);
    robot_kdl_.euler_diff(f_orient, thumb_orient, orient_offset);

    pose_diff[3] = orient_offset[0];
    pose_diff[4] = orient_offset[1];
    pose_diff[5] = orient_offset[2];
    Eigen::VectorXd::Map(&position_offset[0], pose_diff.size()) = pose_diff;

    data_arr[4 + i] = position_offset;
  }

  vector<double> vel_limits;
  vel_limits.resize(16, req.weights[4]);
  int t_steps_ = req.T;

  vector<double> j0(joints_0.data(), joints_0.data() + joints_0.size());
  opt_problems::optProblem opt_problem;
  opt_problem.updateTimesteps(t_steps_);
  opt_problem.updateRobotModel(robot_kdl_);
  opt_problem.updateInitialState(j0);
  opt_problem.updateData(vel_limits, data_arr, data_mat);
  pagmo::problem prob{pagmo::con_optimization{opt_problem}};

  // set tolerances for inequality constraints:
  vector<double> tol(opt_problem.m_nic + opt_problem.m_nec, kConstraintTol);
  prob.set_c_tol(tol);

  pagmo::problem solve_prob = prob;
  const bool shift = opts.shift_inequalities >= 0
                         ? opts.shift_inequalities > 0
                         : opts.solver == "ipopt" || std::string(IN_GRASP_VARIANT) == "rr_const";
  if (shift)
  {
    // Slightly less than c_tol, so the solver's own violation tolerance (1e-6) stays inside it.
    // Under SNOPT this also tightens "Major feasibility tolerance" from his 1e-4 to 1e-6, because
    // ppnf takes it from the problem's c_tol (MIGRATION.md M9 F2).
    solve_prob = pagmo::problem{shifted_inequalities{pagmo::con_optimization{opt_problem}, 0.99 * kConstraintTol}};
    solve_prob.set_c_tol(vector<double>(opt_problem.m_nic + opt_problem.m_nec, 1e-6));
  }
  pagmo::algorithm algo;
  if (opts.solver == "snopt")
  {
#ifdef IN_GRASP_WITH_SNOPT
    ppnf::snopt7 sn_v(false, opts.snopt_library, opts.snopt_minor_version);
    if (std::string(IN_GRASP_VARIANT) == "rr_const")
    {
      // His rr_const server's options (38d1723, 2019-11).
      sn_v.set_integer_option("Scale option", 0);
      sn_v.set_integer_option("Verify level", -1);
      sn_v.set_numeric_option("Time limit", opts.time_limit > 0.0 ? opts.time_limit : 5.0);
      sn_v.set_numeric_option("Function precision", 1e-10);
    }
    else
    {
      // His benchmark server's options (d402741, 2019-07: rr_cost, ik_rigid, point_contact). It set
      // the iteration limit with set_numeric_option on his plugin fork; upstream ppnf passes
      // integer options through snSetInt.
      sn_v.set_integer_option("Major iterations limit", opts.max_iterations);
      sn_v.set_numeric_option("Major optimality tolerance", 1e-4);
      sn_v.set_integer_option("Verify level", -1);
      if (opts.time_limit > 0.0)
        sn_v.set_numeric_option("Time limit", opts.time_limit);
    }
    for (const auto &[name, value] : opts.integer_options)
      sn_v.set_integer_option(name, value);
    for (const auto &[name, value] : opts.numeric_options)
      sn_v.set_numeric_option(name, value);
    algo = pagmo::algorithm{sn_v};
#endif
  }
  else
  {
    pagmo::ipopt ip;
    ip.set_string_option("hessian_approximation", "limited-memory");
    ip.set_integer_option("max_iter", opts.max_iterations);
    ip.set_numeric_option("tol", 1e-4);  // as SNOPT's "Major optimality tolerance" above
    ip.set_integer_option("print_level", opts.verbosity > 0 ? 5 : 0);
    ip.set_string_option("sb", "yes");  // no IPOPT banner
    if (opts.time_limit > 0.0)
      ip.set_numeric_option("max_wall_time", opts.time_limit);
    for (const auto &[name, value] : opts.integer_options)
      ip.set_integer_option(name, value);
    for (const auto &[name, value] : opts.numeric_options)
      ip.set_numeric_option(name, value);
    algo = pagmo::algorithm{ip};
  }
  algo.set_verbosity(opts.verbosity);

  pagmo::population pop{solve_prob, 1u, opts.seed};

  vector<double> x_in(16 * t_steps_, 0.0);
  for (int i = 0; i < t_steps_; ++i)
    for (int j = 0; j < 16; ++j)
      x_in[i * 16 + j] = joints_0[j];
  // seed using previous joint trajectory:
  if (req.initial_jtraj.rows() == t_steps_ + 1)
  {
    for (int i = 0; i < t_steps_; ++i)
      for (int j = 0; j < 16; ++j)
        x_in[i * 16 + j] = req.initial_jtraj(i + 1, j);
  }
  // seed using final joint angles by linear interpolation (step 0 keeps joints_0, as in the server):
  if (req.final_joints.size() > 0)
  {
    for (int i = 1; i < t_steps_; ++i)
      for (int j = 0; j < 16; ++j)
        x_in[i * 16 + j] = joints_0[j] + (req.final_joints[j] - joints_0[j]) * double(i + 1) / double(t_steps_);
  }
  // shell fix: the interpolation can land an ulp outside a joint limit when final_joints sits on
  // it. SNOPT projects the start point onto the bounds itself; pagmo's IPOPT rejects it instead.
  const auto bounds = prob.get_bounds();
  for (std::size_t k = 0; k < x_in.size(); ++k)
    x_in[k] = std::clamp(x_in[k], bounds.first[k], bounds.second[k]);

  vector<double> f_in = prob.fitness(x_in);
  if (req.initialize_opt)
    pop.set_xf(0, x_in, solve_prob.fitness(x_in));

  Result res;
  res.solver = opts.solver;
  res.initial_cost = f_in[0];

  pagmo::population pop_res;
  {
    one_omp_thread guard;
    auto t_start = std::chrono::steady_clock::now();
    pop_res = algo.evolve(pop);
    res.solve_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  }

  if (opts.solver == "ipopt")
    res.solver_status = int(algo.extract<pagmo::ipopt>()->get_last_opt_result());
#ifdef IN_GRASP_WITH_SNOPT
  else
    res.solver_status = algo.extract<ppnf::snopt7>()->get_last_opt_result();
#endif

  vector<double> j_best = pop_res.champion_x();
  vector<double> f_best = prob.fitness(j_best);  // unshifted, judged with c_tol = 1e-4
  res.final_cost = f_best[0];
  res.feasible = prob.feasibility_f(f_best);
  for (std::size_t i = 1; i < f_best.size(); ++i)
    res.max_constraint_violation = std::max(res.max_constraint_violation, f_best[i]);

  // joint trajectory: row 0 = j0; only the joints of `fingers` move.
  const int n_pts = int(j_best.size()) / 16;
  res.joint_traj.resize(n_pts + 1, 16);
  res.joint_traj.row(0) = joints_0.transpose();
  vector<double> j_arr(16);
  for (int i = 0; i < n_pts; i++)
  {
    for (int j = 0; j < 16; j++)
      j_arr[j] = j0[j];
    for (int k = 0; k < int(fingers.size()); ++k)
      for (int j = 0; j < 4; ++j)
        j_arr[fingers[k] * 4 + j] = j_best[i * 16 + fingers[k] * 4 + j];
    for (int j = 0; j < 16; j++)
      res.joint_traj(i + 1, j) = j_arr[j];
  }

  // new object pose:
  Eigen::Map<Eigen::VectorXd> th_j(&j_arr[12], 4);
  robot_kdl_.getFK(3, th_j, thumb_mat);
  res.final_object_pose = thumb_mat * obj_offset;

  // compute object trajectory:
  res.obj_traj.resize(n_pts + 1);
  robot_kdl_.getFK(3, joints_0.segment(12, 4), thumb_mat);
  res.obj_traj[0] = thumb_mat * obj_offset;
  Eigen::VectorXd thumb_joints(4);
  for (int i = 0; i < n_pts; i++)
  {
    for (int j = 4 * r_f; j < 4 * r_f + 4; ++j)
      thumb_joints[j - 4 * r_f] = j_best[i * 16 + j];
    robot_kdl_.getFK(3, thumb_joints, thumb_mat);
    res.obj_traj[i + 1] = thumb_mat * obj_offset;
  }
  return res;
}
}  // namespace in_grasp
