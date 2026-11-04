// Port of grasp_gaits/python/relocate_finger_kinematic_server.py; see kinematic_relocation.hpp.
#include <ll4ma_kdl/manipulator_kdl/robot_kdl.h>
#include <pagmo/algorithm.hpp>
#include <pagmo/algorithms/ipopt.hpp>
#include <pagmo/population.hpp>
#include <pagmo/problem.hpp>
#ifdef IN_GRASP_WITH_SNOPT
#include <pagmo_plugins_nonfree/snopt7.hpp>
#endif

#include "kinematic_relocation.hpp"

#include <omp.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <stdexcept>

namespace in_grasp
{
namespace
{
constexpr double kStabilityBound = 0.001;  // cnst_bounds_up
constexpr int kIterationsLimit = 1000;     // his max_iter

struct KinematicProblem
{
  manipulator_kdl::robotKDL *kdl = nullptr;
  int f = 0;  // the variables are finger f's 4 joints
  Eigen::Vector3d des = Eigen::Vector3d::Zero();
  std::array<Eigen::Vector3d, 4> f_poses{};  // fingertips at the start (robot_kdl.f_poses)
  std::vector<double> lb, ub;

  Eigen::Vector3d tip(const pagmo::vector_double &x) const
  {
    Eigen::MatrixXd T;
    kdl->getFK(f, Eigen::Map<const Eigen::VectorXd>(x.data(), 4), T);
    return T.block<3, 1>(0, 3);
  }

  Eigen::MatrixXd jacobian(const pagmo::vector_double &x) const
  {
    Eigen::MatrixXd J;
    kdl->getJacobian(f, Eigen::Map<const Eigen::VectorXd>(x.data(), 4), J);
    return J.topRows(3);
  }

  // stability_constraint(): |mean y of the index and middle tips - thumb tip y|.
  double stability(const Eigen::Vector3d &f_pose) const
  {
    std::array<Eigen::Vector3d, 4> p = f_poses;
    p[f] = f_pose;
    return std::abs(0.5 * (p[0][1] + p[1][1]) - p[3][1]);
  }

  pagmo::vector_double fitness(const pagmo::vector_double &x) const
  {
    Eigen::Vector3d t = tip(x);
    return {(des - t).lpNorm<1>(), stability(t) - kStabilityBound};
  }

  // His cost_fn_gradient and stability_constraint_grad (finger f's joints; the rest of his were zero).
  pagmo::vector_double gradient(const pagmo::vector_double &x) const
  {
    Eigen::Vector3d t = tip(x);
    Eigen::MatrixXd J = jacobian(x);
    Eigen::RowVector4d g_cost = -(des - t).transpose() * J;
    Eigen::Vector3d n(0.0, (t - f_poses[f])[1], 0.0);
    Eigen::RowVector4d g_stab = n.transpose() * J;
    pagmo::vector_double g(g_cost.data(), g_cost.data() + 4);
    g.insert(g.end(), g_stab.data(), g_stab.data() + 4);
    return g;
  }

  std::pair<pagmo::vector_double, pagmo::vector_double> get_bounds() const { return {lb, ub}; }
  pagmo::vector_double::size_type get_nic() const { return 1; }
  pagmo::vector_double::size_type get_nec() const { return 0; }
  std::string get_name() const { return "kinematic finger relocation (port of relocate_finger_kinematic_server.py)"; }
  pagmo::thread_safety get_thread_safety() const { return pagmo::thread_safety::none; }
};

struct one_omp_thread
{
  int saved = omp_get_max_threads();
  one_omp_thread() { omp_set_num_threads(1); }
  ~one_omp_thread() { omp_set_num_threads(saved); }
};
}  // namespace

struct KinematicRelocator::Impl
{
  manipulator_kdl::robotKDL kdl;

  explicit Impl(const std::string &urdf_path)
    : kdl(urdf_path, Config{}.base_frames, Config{}.ee_frames, Config{}.link_names,
          std::vector<double>{0.0, 0.0, -9.8})
  {
    std::vector<std::string> names = Config{}.joint_names;
    kdl.getJointLimits(names, kdl.up_bounds, kdl.low_bounds);
  }
};

KinematicRelocator::KinematicRelocator(const std::string &urdf_path) : impl_(std::make_unique<Impl>(urdf_path))
{
  if (impl_->kdl.getNumChains() != kNumFingers || impl_->kdl.dof != kDof)
    throw std::runtime_error("Failed to build the KDL model from " + urdf_path);
}

KinematicRelocator::~KinematicRelocator() = default;

KinematicRelocationResult KinematicRelocator::plan(const KinematicRelocationRequest &req, const SolverOptions &opts)
{
  if (req.init_joints.size() != kDof)
    throw std::invalid_argument("init_joints must have 16 entries");
  if (req.finger < 0 || req.finger >= kNumFingers)
    throw std::invalid_argument("finger must be in 0..3");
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

  KinematicProblem p;
  p.kdl = &impl_->kdl;
  p.f = req.finger;
  p.des = req.target;
  const int f = req.finger;
  p.lb.assign(impl_->kdl.low_bounds.begin() + f * 4, impl_->kdl.low_bounds.begin() + f * 4 + 4);
  p.ub.assign(impl_->kdl.up_bounds.begin() + f * 4, impl_->kdl.up_bounds.begin() + f * 4 + 4);
  pagmo::vector_double x0(req.init_joints.data() + f * 4, req.init_joints.data() + f * 4 + 4);
  for (int i = 0; i < kNumFingers; ++i)
  {
    Eigen::MatrixXd T;
    impl_->kdl.getFK(i, req.init_joints.segment(i * 4, 4), T);
    p.f_poses[i] = T.block<3, 1>(0, 3);
  }
  // SNOPT moves a start outside the bounds onto them; pagmo's IPOPT rejects one (shell fix).
  for (int j = 0; j < 4; ++j)
    x0[j] = std::clamp(x0[j], p.lb[j], p.ub[j]);

  pagmo::problem prob{p};
  prob.set_c_tol(std::vector<double>(1, 1e-6));  // SNOPT's default feasibility tolerance

  pagmo::algorithm algo;
  if (opts.solver == "snopt")
  {
#ifdef IN_GRASP_WITH_SNOPT
    // His pyOpt options: {'Iterations limit': 1000, 'Solution': 'Yes', 'iPrint': 1, 'iSumm': 1}.
    ppnf::snopt7 sn(false, opts.snopt_library, opts.snopt_minor_version);
    sn.set_integer_option("Iterations limit", kIterationsLimit);
    if (opts.time_limit > 0.0)
      sn.set_numeric_option("Time limit", opts.time_limit);
    for (const auto &[name, value] : opts.integer_options)
      sn.set_integer_option(name, value);
    for (const auto &[name, value] : opts.numeric_options)
      sn.set_numeric_option(name, value);
    algo = pagmo::algorithm{sn};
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

  pagmo::population pop{prob, 1u, opts.seed};
  pop.set_xf(0, x0, prob.fitness(x0));

  KinematicRelocationResult res;
  res.solver = opts.solver;
  res.initial_cost = prob.fitness(x0)[0];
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

  // His server returned SNOPT's final point whatever the outcome (pyOpt's xstr).
  pagmo::vector_double x = pop_res.get_x()[0];  // not champion_x(): that can be the start
  pagmo::vector_double fx = prob.fitness(x);
  res.joints = req.init_joints;
  res.joints.segment(f * 4, 4) = Eigen::Map<const Eigen::VectorXd>(x.data(), 4);
  res.final_tip = p.tip(x);
  res.stability = p.stability(res.final_tip);
  res.final_cost = fx[0];
  res.max_constraint_violation = std::max(0.0, fx[1]);
  res.feasible = prob.feasibility_f(fx);
  return res;
}
}  // namespace in_grasp
