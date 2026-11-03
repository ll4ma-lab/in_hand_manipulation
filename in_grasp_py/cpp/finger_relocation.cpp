// ROS-free port of fgPlanner (finger_relocation/src/fg_server.cpp@15c9c78): init() and fg_call().
// Step order and data layout follow the original; differences are marked "shell fix".

// As the original server: the problem header, then the pagmo wrapper (SPARSE_GRADIENT from the build).
#include <finger_relocation/problem/finger_gait.h>
#include <in_hand_manipulation/pagmo_opt/trajectory_optimization.hpp>

#include <pagmo/algorithms/ipopt.hpp>
#ifdef IN_GRASP_WITH_SNOPT
#include <pagmo_plugins_nonfree/snopt7.hpp>
#endif

#include "finger_relocation.hpp"

#include <omp.h>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace in_grasp
{
namespace
{
constexpr double kConstraintTol = 1e-4;

// The 12 collision links of his 2018 server, as he listed them (thumb_link_2 twice).
const std::vector<std::string> kHandLinkNames = {
    "index_link_1", "index_link_2", "index_tip", "middle_link_1", "middle_link_2", "middle_tip",
    "ring_link_1",  "ring_link_2",  "ring_tip",  "thumb_link_2",  "thumb_link_2",  "thumb_tip"};

std::string read_text(const std::string &path)
{
  std::ifstream f(path);
  if (!f)
    throw std::invalid_argument("cannot read " + path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

std::vector<double> pose7(const Eigen::Matrix4d &T)
{
  Eigen::Quaterniond q(Eigen::Matrix3d(T.block<3, 3>(0, 0)));
  return {T(0, 3), T(1, 3), T(2, 3), q.x(), q.y(), q.z(), q.w()};
}

// IPOPT path, as in planner.cpp: his collision rows are accumulated violations, g(x) >= 0 and
// satisfied only at 0, so an interior-point method needs the bound g(x) <= c_tol made explicit.
struct shifted_inequalities
{
  pagmo::trajectory_optimization inner;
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

// As in planner.cpp: MUMPS (inside IPOPT) on one OpenMP thread during the solve.
struct one_omp_thread
{
  int saved = omp_get_max_threads();
  one_omp_thread() { omp_set_num_threads(1); }
  ~one_omp_thread() { omp_set_num_threads(saved); }
};
}  // namespace

struct FingerRelocator::Impl
{
  manipulator_kdl::robotKDL allegro_kdl;
  fcl_ccheck::handEnv c_check;

  Impl(const std::string &urdf_path, double resolution)
    : allegro_kdl(urdf_path, std::vector<std::string>(4, "palm_link"),
                  std::vector<std::string>{"index_tip", "middle_tip", "ring_tip", "thumb_tip"}, kHandLinkNames,
                  std::vector<double>{0.0, 0.0, -9.8}),
      c_check(float(resolution))
  {
    // init(): collision links from the URDF, joint limits from the URDF, 16 dof.
    std::string urdf = read_text(urdf_path);
    std::vector<std::string> link_names = kHandLinkNames;
    c_check.load_hand_links(link_names, urdf);
    allegro_kdl.urdfParser();
    allegro_kdl.dof = 16;
  }

  // Link poses of all 12 collision links for a 16-joint configuration, as fg_call computes them.
  std::vector<std::vector<double>> link_poses(const Eigen::VectorXd &hand_q)
  {
    std::vector<std::vector<double>> poses(12);
    Eigen::VectorXd finger_q(4), l_pose;
    for (int j = 0; j < 4; ++j)
    {
      finger_q.tail(4) = hand_q.segment(4 * j, 4);
      for (int i = 0; i < 3; ++i)
      {
        allegro_kdl.getLinkPose(j * 3 + i, finger_q, l_pose);
        allegro_kdl.getSTDVector(l_pose, poses[j * 3 + i]);
      }
    }
    return poses;
  }
};

FingerRelocator::FingerRelocator(const std::string &urdf_path, double octree_resolution)
  : impl_(std::make_unique<Impl>(urdf_path, octree_resolution))
{
  if (impl_->allegro_kdl.getNumChains() != kNumFingers)
    throw std::runtime_error("Failed to build the KDL model from " + urdf_path);
}

FingerRelocator::~FingerRelocator() = default;

void FingerRelocator::set_object(const std::string &binvox_path, const Eigen::Matrix4d &pose)
{
  std::ifstream probe(binvox_path);
  if (!probe)
    throw std::invalid_argument("cannot read " + binvox_path);  // shell fix: the loader exit()s
  impl_->c_check.load_obj(binvox_path);
  set_object_pose(pose);
}

void FingerRelocator::set_object_pose(const Eigen::Matrix4d &pose)
{
  std::vector<double> p = pose7(pose);
  impl_->c_check.update_grasp_obj_pose(p);
}

Eigen::Vector3d FingerRelocator::fingertip(const Eigen::VectorXd &q, int finger) const
{
  if (q.size() != kDof || finger < 0 || finger >= kNumFingers)
    throw std::invalid_argument("fingertip needs 16 joints and a finger in 0..3");
  Eigen::VectorXd pose;
  impl_->allegro_kdl.getFK(finger, q.segment(finger * kJointsPerFinger, kJointsPerFinger), pose, false);
  return pose.head<3>();
}

RelocationResult FingerRelocator::plan(const RelocationRequest &req, const SolverOptions &opts)
{
  // shell fix: validation the service didn't do.
  if (req.init_joints.size() != kDof)
    throw std::invalid_argument("init_joints must have 16 entries");
  if (req.finger < 0 || req.finger >= kNumFingers)
    throw std::invalid_argument("finger must be in 0..3");
  if (req.T < 1)
    throw std::invalid_argument("T must be >= 1");
  if (req.target_joints.size() != 0 && req.target_joints.size() != kJointsPerFinger)
    throw std::invalid_argument("target_joints must be empty or have 4 entries");
  if (opts.solver == "snopt")
  {
#ifndef IN_GRASP_WITH_SNOPT
    throw std::invalid_argument("built without SNOPT support (pagmo_plugins_nonfree not found at build time)");
#endif
    if (opts.snopt_library.empty())
      throw std::invalid_argument("solver='snopt' needs snopt_library (libsnopt7_c_ppnf.so, scripts/build_snopt.sh)");
  }
  else if (opts.solver != "ipopt")
    throw std::invalid_argument("solver must be 'snopt' or 'ipopt'");

  manipulator_kdl::robotKDL &allegro_kdl = impl_->allegro_kdl;
  fcl_ccheck::handEnv &c_check = impl_->c_check;

  int f = req.finger;
  std::vector<double> joints_0(req.init_joints.data(), req.init_joints.data() + kDof);
  Eigen::VectorXd des_pt;
  if (req.target_joints.size() > 0)
  {
    des_pt = req.target_joints;
  }
  else
  {
    des_pt.resize(6);
    des_pt << req.target, req.target_normal;
  }
  int t_steps = req.T;
  std::vector<double> vel_limits(16, t_steps < 3 ? 100.2 : 0.2);

  // Collision state at the start, and the links of the other fingers.
  std::vector<std::vector<double>> link_poses = impl_->link_poses(req.init_joints);
  c_check.update_hand_state(link_poses);
  std::vector<int> f_idx;
  for (int i = 0; i < 4; ++i)
    if (i != f)
      for (int j = 0; j < 3; ++j)
        f_idx.push_back(i * 3 + j);
  c_check.update_collision_links(f_idx);

  opt_problems::optProblem opt_problem(t_steps, allegro_kdl, des_pt, vel_limits, joints_0, f, c_check);
  pagmo::problem prob{pagmo::trajectory_optimization{opt_problem}};
  prob.set_c_tol(std::vector<double>(opt_problem.m_nic, kConstraintTol));

  pagmo::problem solve_prob = prob;
  const bool shift = opts.shift_inequalities >= 0 ? opts.shift_inequalities > 0 : opts.solver == "ipopt";
  if (shift)
  {
    solve_prob = pagmo::problem{shifted_inequalities{pagmo::trajectory_optimization{opt_problem}, 0.99 * kConstraintTol}};
    solve_prob.set_c_tol(std::vector<double>(opt_problem.m_nic, 1e-6));
  }

  pagmo::algorithm algo;
  if (opts.solver == "snopt")
  {
#ifdef IN_GRASP_WITH_SNOPT
    // His server used the plugin's defaults; only a time limit and explicit extra options are added.
    ppnf::snopt7 sn_v(false, opts.snopt_library, opts.snopt_minor_version);
    if (opts.time_limit > 0.0)
      sn_v.set_numeric_option("Time limit", opts.time_limit);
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
    ip.set_numeric_option("tol", 1e-4);
    ip.set_integer_option("print_level", opts.verbosity > 0 ? 5 : 0);
    ip.set_string_option("sb", "yes");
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

  // Seed: joints_0 repeated; a T+1-point trajectory as is; or interpolation toward its point 1.
  std::vector<double> x_in(16 * t_steps, 0.0);
  for (int i = 0; i < t_steps; ++i)
    for (int j = 0; j < 16; ++j)
      x_in[i * 16 + j] = joints_0[j];
  const Eigen::MatrixXd &init = req.initial_jtraj;
  if (init.rows() == t_steps + 1 && init.cols() == 16)
  {
    for (int i = 1; i < init.rows(); ++i)
      for (int j = 0; j < 16; ++j)
        x_in[(i - 1) * 16 + j] = init(i, j);
  }
  else if (init.rows() > 1 && init.rows() < t_steps && init.cols() == 16)
  {
    for (int i = 1; i < t_steps; ++i)
      for (int j = 0; j < 16; ++j)
        x_in[i * 16 + j] = joints_0[j] + (init(1, j) - joints_0[j]) * double(i) / t_steps;
  }
  // shell fix (as in planner.cpp): pagmo's IPOPT rejects a start outside the bounds.
  const auto bounds = prob.get_bounds();
  for (std::size_t k = 0; k < x_in.size(); ++k)
    x_in[k] = std::clamp(x_in[k], bounds.first[k], bounds.second[k]);

  RelocationResult res;
  res.solver = opts.solver;
  res.initial_cost = prob.fitness(x_in)[0];
  pop.set_xf(0, x_in, solve_prob.fitness(x_in));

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

  std::vector<double> j_best = pop_res.champion_x();
  std::vector<double> f_best = prob.fitness(j_best);
  res.final_cost = f_best[0];
  res.feasible = prob.feasibility_f(f_best);
  for (std::size_t i = 1; i < f_best.size(); ++i)
    res.max_constraint_violation = std::max(res.max_constraint_violation, f_best[i]);

  // Trajectory: point 0 = joints_0; then the moving finger's joints, the others at joints_0.
  const int n_pts = int(j_best.size()) / 16;
  res.joint_traj.resize(n_pts + 1, 16);
  res.joint_traj.row(0) = req.init_joints.transpose();
  for (int i = 0; i < n_pts; ++i)
    for (int k = 0; k < 4; ++k)
      for (int j = 0; j < 4; ++j)
        res.joint_traj(i + 1, k * 4 + j) = k == f ? j_best[i * 16 + k * 4 + j] : joints_0[k * 4 + j];
  res.final_tip = fingertip(res.joint_traj.bottomRows<1>().transpose(), f);
  return res;
}
}  // namespace in_grasp
