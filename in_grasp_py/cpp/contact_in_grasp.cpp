// Port of in_grasp_manipulation/python/in_grasp_sd_server.py (inGraspPlanner.call / plan) and
// cost_relaxed_rigid_gait.py (cost, final_cost); see contact_in_grasp.hpp for what changed.
#include <ll4ma_kdl/manipulator_kdl/robot_kdl.h>
#include <pagmo/algorithm.hpp>
#include <pagmo/algorithms/ipopt.hpp>
#include <pagmo/population.hpp>
#include <pagmo/problem.hpp>
#ifdef IN_GRASP_WITH_SNOPT
#include <pagmo_plugins_nonfree/snopt7.hpp>
#endif

#include "contact_in_grasp.hpp"

#include <omp.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <stdexcept>

namespace in_grasp
{
double DistanceGrid::eval(const Eigen::Vector3d &p, Eigen::Vector3d *grad) const
{
  Eigen::Vector3d hi;
  for (int a = 0; a < 3; ++a)
    hi[a] = origin[a] + pitch * (shape[a] - 1);
  Eigen::Vector3d q = p.cwiseMax(origin).cwiseMin(hi);
  Eigen::Vector3d s = (q - origin) / pitch;
  int i0[3];
  double w[3];
  for (int a = 0; a < 3; ++a)
  {
    i0[a] = std::min(int(std::floor(s[a])), shape[a] - 2);
    w[a] = s[a] - i0[a];
  }
  auto at = [&](int x, int y, int z) {
    return double(values[(std::size_t(x) * shape[1] + y) * shape[2] + z]);
  };
  double c[2][2][2];
  for (int dx = 0; dx < 2; ++dx)
    for (int dy = 0; dy < 2; ++dy)
      for (int dz = 0; dz < 2; ++dz)
        c[dx][dy][dz] = at(i0[0] + dx, i0[1] + dy, i0[2] + dz);
  auto lerp = [](double a, double b, double t) { return a + (b - a) * t; };
  double c00 = lerp(c[0][0][0], c[1][0][0], w[0]), c01 = lerp(c[0][0][1], c[1][0][1], w[0]);
  double c10 = lerp(c[0][1][0], c[1][1][0], w[0]), c11 = lerp(c[0][1][1], c[1][1][1], w[0]);
  double c0 = lerp(c00, c10, w[1]), c1 = lerp(c01, c11, w[1]);
  double value = lerp(c0, c1, w[2]);
  Eigen::Vector3d outside = p - q;
  if (grad)
  {
    double gx = lerp(lerp(c[1][0][0] - c[0][0][0], c[1][1][0] - c[0][1][0], w[1]),
                     lerp(c[1][0][1] - c[0][0][1], c[1][1][1] - c[0][1][1], w[1]), w[2]);
    double gy = lerp(lerp(c[0][1][0] - c[0][0][0], c[1][1][0] - c[1][0][0], w[0]),
                     lerp(c[0][1][1] - c[0][0][1], c[1][1][1] - c[1][0][1], w[0]), w[2]);
    double gz = c1 - c0;
    *grad = Eigen::Vector3d(gx, gy, gz) / pitch;
    if (outside.norm() > 0.0)
      *grad = outside.normalized();
  }
  return value + outside.norm();
}

namespace
{
constexpr double kVelocityBound = 10.1;  // pyOpt_wrapper_manipulator: |u_t+1 - u_t| <= 10.1

struct ContactProblem
{
  // Model (shared, not owned) and the request's constants.
  manipulator_kdl::robotKDL *kdl = nullptr;
  const std::array<DistanceGrid, 4> *workspaces = nullptr;
  int T = 1;
  std::vector<double> u0;
  std::vector<int> fingers;
  Eigen::Matrix4d f_T_o = Eigen::Matrix4d::Identity();  // object in the thumb-tip frame
  std::array<Eigen::Vector3d, 4> target_local{};        // targets in the object frame
  std::array<Eigen::Vector3d, 4> contacts{};            // contacts at the start, palm_link
  std::array<Eigen::Vector3d, 4> finger_dist{};         // finger tip in the thumb frame at u0
  std::array<Eigen::Vector3d, 4> orient_rig{};          // rpy(thumb) - rpy(finger) at u0
  double wp = 0, wr = 0, wo = 0;
  bool workspace_term = false;
  std::vector<double> lb, ub;

  Eigen::Matrix4d fk(const Eigen::VectorXd &q, int f, Eigen::Vector3d *rpy = nullptr) const
  {
    Eigen::MatrixXd T;
    kdl->getFK(f, q.segment(f * 4, 4), T);
    if (rpy)
    {
      Eigen::VectorXd pose;
      kdl->getFK(f, q.segment(f * 4, 4), pose, true);
      *rpy = pose.tail<3>();
    }
    return T;
  }

  // cost(): squared relaxed-rigidity terms (wl = 0 in his server, so no l_linear).
  double step_cost(const Eigen::VectorXd &q) const
  {
    Eigen::Vector3d a, b;
    Eigen::Matrix4d inv_thumb = fk(q, kThumb, &a).inverse();
    double l = 0.0;
    for (int i : fingers)
    {
      if (i == kThumb)
        continue;
      Eigen::Matrix4d T_mat = inv_thumb * fk(q, i, &b);
      Eigen::Vector3d dist = T_mat.block<3, 1>(0, 3) - finger_dist[i];
      double d_y = (a - b)[1] - orient_rig[i][1];
      l += wr * dist.squaredNorm() + wo * d_y * d_y;
    }
    return l;
  }

  Eigen::Vector3d target(const Eigen::Matrix4d &obj, int k) const
  {
    return obj.block<3, 3>(0, 0) * target_local[k] + obj.block<3, 1>(0, 3);
  }

  // The target term: summed L1 distance of the targets (moving with the object) to the contacts.
  double contact_distance(const Eigen::VectorXd &q) const
  {
    Eigen::Matrix4d obj = fk(q, kThumb) * f_T_o;
    double d = 0.0;
    for (int k : fingers)
      d += (target(obj, k) - contacts[k]).lpNorm<1>();
    return d;
  }

  // Summed L1 distance of targets outside their finger's workspace (reported only).
  double workspace_distance(const Eigen::VectorXd &q) const
  {
    Eigen::Matrix4d obj = fk(q, kThumb) * f_T_o;
    double off = 0.0;
    for (int k : fingers)
    {
      const DistanceGrid &grid = (*workspaces)[k];
      if (grid.empty())
        continue;
      Eigen::Vector3d n = target(obj, k), g;
      double d = grid.eval(n, &g);
      if (d > 0.0 && g.norm() > 0.0)
        off += d * g.normalized().lpNorm<1>();  // |n - v|_1 with v the nearest workspace point
    }
    return off;
  }

  // final_cost(): wp x target term + L1 position and squared orientation rigidity.
  double final_cost(const Eigen::VectorXd &q) const
  {
    Eigen::Vector3d a, b;
    Eigen::Matrix4d inv_thumb = fk(q, kThumb, &a).inverse();
    double l = wp * (workspace_term ? workspace_distance(q) : contact_distance(q));
    for (int i : fingers)
    {
      if (i == kThumb)
        continue;
      Eigen::Matrix4d T_mat = inv_thumb * fk(q, i, &b);
      Eigen::Vector3d dist = T_mat.block<3, 1>(0, 3) - finger_dist[i];
      double d_y = (a - b)[1] - orient_rig[i][1];
      l += wr * dist.lpNorm<1>() + wo * d_y * d_y;
    }
    return l;
  }

  Eigen::VectorXd step(const pagmo::vector_double &x, int t) const  // u_t, t = 0..T
  {
    return t == 0 ? Eigen::Map<const Eigen::VectorXd>(u0.data(), kDof)
                  : Eigen::Map<const Eigen::VectorXd>(x.data() + (t - 1) * kDof, kDof);
  }

  double block_cost(const Eigen::VectorXd &q, int t) const { return t < T ? step_cost(q) : final_cost(q); }

  pagmo::vector_double fitness(const pagmo::vector_double &x) const
  {
    pagmo::vector_double f(1 + get_nic(), 0.0);
    for (int t = 1; t <= T; ++t)
      f[0] += block_cost(step(x, t), t);
    std::size_t r = 1;
    for (int t = 0; t < T; ++t)
      for (int j = 0; j < kDof; ++j)
      {
        double du = x[t * kDof + j] - (t == 0 ? u0[j] : x[(t - 1) * kDof + j]);
        f[r++] = du - kVelocityBound;
        f[r++] = -du - kVelocityBound;
      }
    return f;
  }

  // The objective is a sum of per-step terms, so each step's block is differenced on its own.
  pagmo::vector_double gradient(const pagmo::vector_double &x) const
  {
    pagmo::vector_double g;
    g.reserve(T * kDof + 4 * kDof * T);
    for (int t = 1; t <= T; ++t)
    {
      Eigen::VectorXd q = step(x, t);
      for (int j = 0; j < kDof; ++j)
      {
        const double h = 1e-6;
        Eigen::VectorXd qp = q, qm = q;
        qp[j] += h;
        qm[j] -= h;
        g.push_back((block_cost(qp, t) - block_cost(qm, t)) / (2.0 * h));
      }
    }
    for (int t = 0; t < T; ++t)
      for (int j = 0; j < kDof; ++j)
      {
        // rows du - b and -du - b: d/du_t+1 = +1 / -1, d/du_t = -1 / +1 (u_0 is fixed)
        if (t > 0)
          g.push_back(-1.0);
        g.push_back(1.0);
        if (t > 0)
          g.push_back(1.0);
        g.push_back(-1.0);
      }
    return g;
  }

  pagmo::sparsity_pattern gradient_sparsity() const
  {
    pagmo::sparsity_pattern sp;
    for (int i = 0; i < T * kDof; ++i)
      sp.emplace_back(0, i);
    std::size_t r = 1;
    for (int t = 0; t < T; ++t)
      for (int j = 0; j < kDof; ++j)
      {
        for (int sign = 0; sign < 2; ++sign, ++r)
        {
          if (t > 0)
            sp.emplace_back(r, (t - 1) * kDof + j);
          sp.emplace_back(r, t * kDof + j);
        }
      }
    return sp;
  }

  std::pair<pagmo::vector_double, pagmo::vector_double> get_bounds() const { return {lb, ub}; }
  pagmo::vector_double::size_type get_nic() const { return 2 * kDof * T; }
  pagmo::vector_double::size_type get_nec() const { return 0; }
  std::string get_name() const { return "contact-target in-grasp (port of in_grasp_sd_server.py)"; }
  pagmo::thread_safety get_thread_safety() const { return pagmo::thread_safety::none; }
};

struct one_omp_thread
{
  int saved = omp_get_max_threads();
  one_omp_thread() { omp_set_num_threads(1); }
  ~one_omp_thread() { omp_set_num_threads(saved); }
};
}  // namespace

struct ContactInGraspPlanner::Impl
{
  manipulator_kdl::robotKDL kdl;
  std::array<DistanceGrid, 4> workspaces;

  explicit Impl(const std::string &urdf_path)
    : kdl(urdf_path, Config{}.base_frames, Config{}.ee_frames, Config{}.link_names,
          std::vector<double>{0.0, 0.0, -9.8})
  {
    std::vector<std::string> names = Config{}.joint_names;
    kdl.getJointLimits(names, kdl.up_bounds, kdl.low_bounds);
  }
};

ContactInGraspPlanner::ContactInGraspPlanner(const std::string &urdf_path)
  : impl_(std::make_unique<Impl>(urdf_path))
{
  if (impl_->kdl.getNumChains() != kNumFingers || impl_->kdl.dof != kDof)
    throw std::runtime_error("Failed to build the KDL model from " + urdf_path);
}

ContactInGraspPlanner::~ContactInGraspPlanner() = default;

void ContactInGraspPlanner::set_workspace(int finger, const DistanceGrid &grid)
{
  if (finger < 0 || finger >= kNumFingers)
    throw std::invalid_argument("finger must be in 0..3");
  if (grid.values.size() != std::size_t(grid.shape[0]) * grid.shape[1] * grid.shape[2] || grid.pitch <= 0 ||
      std::min({grid.shape[0], grid.shape[1], grid.shape[2]}) < 2)
    throw std::invalid_argument("workspace grid: values must match a shape of at least 2 x 2 x 2");
  impl_->workspaces[finger] = grid;
}

ContactInGraspResult ContactInGraspPlanner::plan(const ContactInGraspRequest &req, const SolverOptions &opts)
{
  if (req.init_joints.size() != kDof)
    throw std::invalid_argument("init_joints must have 16 entries");
  if (req.T < 1)
    throw std::invalid_argument("T must be >= 1");
  if (req.weights.size() < 5)
    throw std::invalid_argument("weights needs 5 entries [wp, wr, wo, wl, max_iter]");
  std::set<int> seen;
  for (int f : req.fingers)
    if (f < 0 || f >= kNumFingers || !seen.insert(f).second)
      throw std::invalid_argument("fingers must be unique ids in 0..3");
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
  if (req.target_term != "contacts" && req.target_term != "workspace")
    throw std::invalid_argument("target_term must be 'contacts' or 'workspace'");

  // update_grasp(): object in the thumb-tip frame and the rigidity references at the start.
  ContactProblem p;
  p.kdl = &impl_->kdl;
  p.workspaces = &impl_->workspaces;
  p.workspace_term = req.target_term == "workspace";
  p.T = req.T;
  p.u0.assign(req.init_joints.data(), req.init_joints.data() + kDof);
  p.fingers = req.fingers;
  Eigen::Vector3d a, b;
  Eigen::Matrix4d thumb0 = p.fk(req.init_joints, kThumb, &a);
  p.f_T_o = thumb0.inverse() * req.object_pose;
  Eigen::Matrix4d o_T_p = req.object_pose.inverse();
  for (int k = 0; k < 4; ++k)
  {
    Eigen::Vector3d t = req.targets.row(k).transpose();
    p.target_local[k] = o_T_p.block<3, 3>(0, 0) * t + o_T_p.block<3, 1>(0, 3);
    Eigen::Matrix4d tip = p.fk(req.init_joints, k, &b);
    p.contacts[k] = req.contacts ? Eigen::Vector3d(req.contacts->row(k).transpose()) : tip.block<3, 1>(0, 3);
    Eigen::Matrix4d T_mat = thumb0.inverse() * tip;
    p.finger_dist[k] = T_mat.block<3, 1>(0, 3);
    p.orient_rig[k] = a - b;
  }
  // update_weights(): wp, wr / T, wo / T (wl unused: his server sets it to 0).
  p.wp = req.weights[0];
  p.wr = req.weights[1] / double(req.T);
  p.wo = req.weights[2] / double(req.T);
  const int max_iter = int(req.weights[4]);
  for (int t = 0; t < req.T; ++t)
  {
    p.lb.insert(p.lb.end(), impl_->kdl.low_bounds.begin(), impl_->kdl.low_bounds.end());
    p.ub.insert(p.ub.end(), impl_->kdl.up_bounds.begin(), impl_->kdl.up_bounds.end());
  }

  pagmo::problem prob{p};
  prob.set_c_tol(std::vector<double>(prob.get_nc(), 1e-6));  // SNOPT's default feasibility tolerance

  pagmo::algorithm algo;
  if (opts.solver == "snopt")
  {
#ifdef IN_GRASP_WITH_SNOPT
    // His pyOpt options: {'Iterations limit': max_iter, 'Solution': 'No', 'iPrint': 0, 'iSumm': 0}.
    ppnf::snopt7 sn(false, opts.snopt_library, opts.snopt_minor_version);
    sn.set_integer_option("Iterations limit", max_iter);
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

  // Seed: the start repeated (his u_input); clamped to the bounds.
  pagmo::vector_double x_in(kDof * req.T);
  for (int t = 0; t < req.T; ++t)
    for (int j = 0; j < kDof; ++j)
      x_in[t * kDof + j] = std::clamp(p.u0[j], p.lb[t * kDof + j], p.ub[t * kDof + j]);
  pagmo::population pop{prob, 1u, opts.seed};
  pop.set_xf(0, x_in, prob.fitness(x_in));

  ContactInGraspResult res;
  res.solver = opts.solver;
  res.initial_cost = prob.fitness(x_in)[0];
  res.contact_distance_start = p.contact_distance(req.init_joints);
  res.workspace_distance_start = p.workspace_distance(req.init_joints);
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

  pagmo::vector_double x_best = pop_res.champion_x();
  pagmo::vector_double f_best = prob.fitness(x_best);
  res.final_cost = f_best[0];
  res.feasible = prob.feasibility_f(f_best);
  for (std::size_t i = 1; i < f_best.size(); ++i)
    res.max_constraint_violation = std::max(res.max_constraint_violation, f_best[i]);
  res.joint_traj.resize(req.T + 1, kDof);
  for (int t = 0; t <= req.T; ++t)
    res.joint_traj.row(t) = p.step(x_best, t).transpose();
  Eigen::VectorXd q_end = res.joint_traj.bottomRows<1>().transpose();
  res.final_object_pose = p.fk(q_end, kThumb) * p.f_T_o;
  res.contact_distance_end = p.contact_distance(q_end);
  res.workspace_distance_end = p.workspace_distance(q_end);
  return res;
}
}  // namespace in_grasp
