// Port of in_grasp_manipulation/src/old/in_grasp_{sd,dpt,gait_traj}_server.cpp (Bala, 2017-10-16);
// see the header. GAIT2017_IN_GRASP_SERVER selects the server: the lines where his three files
// differ are under #if, everything else is common to all three. Comments "his:" quote the
// original where the port differs.
#include "gait2017_in_grasp.hpp"

#define GAIT2017_SD 1
#define GAIT2017_DPT 2
#define GAIT2017_GAIT_TRAJ 3
#if !defined(GAIT2017_IN_GRASP_SERVER)
#error "define GAIT2017_IN_GRASP_SERVER (GAIT2017_SD, GAIT2017_DPT or GAIT2017_GAIT_TRAJ)"
#endif

// optimization:
// [shell fix, sd] his sd server: <optimization_pkg/wrapper/pagmo_wrapper.hpp>, whose
// trajectory_optimization calls optProblem::sparse_gradient and gradient_sparsity, which his final
// in_grasp_gait.cpp has commented out: as committed, the sd server doesn't link. It is built with
// the wrapper his dpt and gait_traj servers include.
#include <optimization_pkg/wrapper/pagmo_wrapper_full.hpp>
#ifdef IN_GRASP_WITH_SNOPT
#include <pagmo_plugins_nonfree/snopt7.hpp>
#endif

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <chrono>
#include <stdexcept>

using namespace pagmo;

namespace gait2017
{
struct InGraspServer::Impl
{
  collisionChecker c_check;  // his: a global
  std::string urdf_file;
  std::string snopt_library;
  int snopt_minor_version = 5;
};

const char *InGraspServer::server_name()
{
#if GAIT2017_IN_GRASP_SERVER == GAIT2017_SD
  return "sd";
#elif GAIT2017_IN_GRASP_SERVER == GAIT2017_DPT
  return "dpt";
#else
  return "gait_traj";
#endif
}

InGraspServer::InGraspServer(const std::string &urdf_file, const std::string &hand_mesh_dir,
                             const std::vector<std::string> &reachable_hulls, const std::string &object_ply,
                             const std::string &snopt_library, int snopt_minor_version)
  : impl_(std::make_unique<Impl>())
{
  if (reachable_hulls.size() != 4)
    throw std::invalid_argument("reachable_hulls: one per finger (index, middle, ring, thumb)");
  impl_->urdf_file = urdf_file;  // his: "/home/bala/catkin_ws/src/in_grasp_manipulation/urdf/allegro.urdf" in in_grasp_call
  impl_->snopt_library = snopt_library;
  impl_->snopt_minor_version = snopt_minor_version;
  collisionChecker &c_check = impl_->c_check;
  c_check.min_env_size = 3;

  // Initialize collision checking:

  // Add object pointcloud:
  // his: tf listener and rviz publisher for the checker (ROS)
  string mesh_location = hand_mesh_dir;  // his: "/home/bala/catkin_ws/src/urlg_robots_description" + "/meshes/allegro/convex_hull/vertices/"
  if (!mesh_location.empty() && mesh_location.back() != '/')
    mesh_location.append("/");

  // robot mesh file names:
  vector<string> r_files = {"palm_link.ply",
                            "index_link_1.ply", "index_link_2.ply", "index_tip.ply",
                            "index_link_1.ply", "index_link_2.ply", "index_tip.ply",
                            "index_link_1.ply", "index_link_2.ply", "index_tip.ply",
                            "thumb_link_2.ply", "thumb_link_3.ply", "thumb_tip.ply"};
  for (int i = 0; i < r_files.size(); ++i)
  {
    r_files[i].insert(0, mesh_location);
  }
  // his: "reachable_cvx_index.ply","reachable_cvx_middle.ply", "reachable_cvx_ring.ply",
  //      "reachable_cvx_thumb.ply" in the same directory (lost; reconstructions are passed in)
  r_files.insert(r_files.end(), reachable_hulls.begin(), reachable_hulls.end());
  c_check.initialize_robot_state(r_files.size(), r_files);

  // sd, gait_traj: obj_file = "/home/bala/object_models/banana/google_16k/vertices.ply";
  // dpt: obj_file = "/home/bala/object_models/" + /obj_name + "/google_16k/vertices.ply"
  vector<double> pose;
  c_check.add_obj_cloud(object_ply, pose);
}

InGraspServer::~InGraspServer() = default;

// in_grasp_call() up to the solver.
struct Setup
{
  // Every copy of a robotKDL shares its FK/Jacobian solvers, which reference this one's chains, so it
  // must outlive the problem (his: a local of in_grasp_call, alive through the solve).
  std::unique_ptr<manipulator_kdl::robotKDL> allegro_kdl;
  problem prob;
  vector<double> joints_0;
  Eigen::MatrixXd obj_offset;
  int t_steps = 1;
};

static Setup setup(InGraspServer::Impl &impl, const InGraspRequest &req, const ShellFixes &fixes)
{
  if (req.init_joints.size() != 16)
    throw std::invalid_argument("init_joints must have 16 joint positions");
  collisionChecker &c_check = impl.c_check;

  // Load allegro kdl object:
  vector<string> ee_names = {"index_tip", "middle_tip", "ring_tip", "thumb_tip"};
  vector<string> base_names = {"palm_link", "palm_link", "palm_link", "palm_link"};
  vector<string> link_names = {"index_link_1", "index_link_2", "index_tip",
                               "middle_link_1", "middle_link_2", "middle_tip",
                               "ring_link_1", "ring_link_2", "ring_tip",
                               "thumb_link_2", "thumb_link_3", "thumb_tip"};

  vector<double> g_vec = {0.0, 0.0, 0.0};  // Gravity needed for dynamics

  auto allegro_kdl_ptr = std::make_unique<manipulator_kdl::robotKDL>(impl.urdf_file, base_names, ee_names, link_names, g_vec);
  manipulator_kdl::robotKDL &allegro_kdl = *allegro_kdl_ptr;
  allegro_kdl.urdfParser();

  // Getting parameters from service request:
  vector<double> joints_0;
  joints_0.resize(16);
  for (int i = 0; i < req.init_joints.size(); ++i)
  {
    joints_0[i] = req.init_joints[i];
  }

  vector<vector<double>> data_arr;

  // Get initial object to thumb frame:
  // his: tf::Pose init_pose; tf::poseMsgToTF(req.object_pose.pose,init_pose); (unused)
  // init_pose->4x4
  tf::Quaternion q(req.object_pose[3], req.object_pose[4], req.object_pose[5], req.object_pose[6]);
  tf::Matrix3x3 R(q);
  Eigen::MatrixXd obj_mat(4, 4);
  obj_mat.setIdentity();
  for (int i = 0; i < 3; ++i)
  {
    obj_mat(i, 0) = R[i].x();
    obj_mat(i, 1) = R[i].y();
    obj_mat(i, 2) = R[i].z();
  }
  obj_mat(0, 3) = req.object_pose[0];
  obj_mat(1, 3) = req.object_pose[1];
  obj_mat(2, 3) = req.object_pose[2];

  // Update object pose in collision checker:
  vector<double> obj_pose_q(req.object_pose.begin(), req.object_pose.end());
  c_check.update_env_pose(obj_pose_q);

  vector<double> thumb_joints;
  thumb_joints.push_back(joints_0[12]);
  thumb_joints.push_back(joints_0[13]);
  thumb_joints.push_back(joints_0[14]);
  thumb_joints.push_back(joints_0[15]);

  Eigen::MatrixXd thumb_mat = allegro_kdl.getFKEigen(3, thumb_joints);

  Eigen::MatrixXd obj_offset = thumb_mat.inverse() * obj_mat;

  // We do not have a desired object pose, we only have contact points:

  // Getting contact points and storiung in data_arr
  vector<vector<double>> d_cpts;
  for (int i = 0; i < req.des_contact_pts.size(); i++)
  {
    vector<double> pt(req.des_contact_pts[i].begin(), req.des_contact_pts[i].end());
    d_cpts.push_back(pt);
  }

  vector<int> fingers(begin(req.f_index), end(req.f_index));
  vector<double> fingers_d(fingers.begin(), fingers.end());
  vector<double> weights(begin(req.weights), end(req.weights));
  vector<double> r_fin;
  int r_f = 3;  // req.rigid_finger;

  r_fin.resize(1, r_f);

  vector<double> des_pose;
  des_pose.resize(6);
  des_pose[0] = req.desired_object_pose[0];
  des_pose[1] = req.desired_object_pose[1];
  des_pose[2] = req.desired_object_pose[2];

  // Get euler xyz from rotation matrix:
  tf::Quaternion q_1(req.desired_object_pose[3], req.desired_object_pose[4], req.desired_object_pose[5],
                     req.desired_object_pose[6]);
  tf::Matrix3x3 R_1(q_1);
  R_1.getRPY(des_pose[3], des_pose[4], des_pose[5]);

  data_arr.resize(4 + fingers.size() + fingers.size() + d_cpts.size() + 1);
  data_arr[0] = obj_pose_q;
  data_arr[4 + fingers.size() + fingers.size() + d_cpts.size()] = des_pose;
  data_arr[1] = weights;

  data_arr[2] = r_fin;
  data_arr[3] = fingers_d;
  for (int i = 0; i < d_cpts.size(); ++i)
  {
    data_arr[4 + fingers.size() + fingers.size() + i] = d_cpts[i];
  }

  vector<double> thumb_pose_arr = allegro_kdl.getFK(r_f, thumb_joints, true);
  Map<Eigen::VectorXd> thumb_pose(&thumb_pose_arr[0], thumb_pose_arr.size());
  for (int i = 0; i < fingers.size(); ++i)
  {
    int f = int(fingers_d[i]);
    vector<double> f_joints(&joints_0[f * 4], &joints_0[f * 4 + 4]);
    vector<double> f_pose_arr = allegro_kdl.getFK(f, f_joints, true);
    Map<Eigen::VectorXd> f_pose(&f_pose_arr[0], f_pose_arr.size());
    Eigen::VectorXd pose_diff = thumb_pose - f_pose;
    vector<double> position_offset;
    position_offset.resize(pose_diff.size());
    VectorXd::Map(&position_offset[0], pose_diff.size()) = pose_diff;

    vector<double> orient_offset;
    orient_offset.resize(pose_diff.size());
    VectorXd::Map(&orient_offset[0], pose_diff.size()) = pose_diff;

    // Computing position offset:
    data_arr[4 + i] = position_offset;
    data_arr[4 + i + fingers.size()] = orient_offset;
  }

  vector<double> vel_limits;
#if GAIT2017_IN_GRASP_SERVER == GAIT2017_GAIT_TRAJ
  vel_limits.resize(16, 0.01);
  int t_steps = req.T;
#else
  vel_limits.resize(0, 100.15);
  int t_steps = 1;
#endif
  // Creating opt problem instance:
#if GAIT2017_IN_GRASP_SERVER == GAIT2017_SD
  if (fixes.f_dof)
    allegro_kdl.f_dof = 4;  // [shell fix] his sd server leaves it unset
#else
  allegro_kdl.f_dof = 4;
#endif
  opt_problems::optProblem opt_problem(t_steps, allegro_kdl, c_check, data_arr, vel_limits, joints_0);
  problem prob{trajectory_optimization{opt_problem}};
#if GAIT2017_IN_GRASP_SERVER == GAIT2017_SD
  vector<double> tol(0, 1e-3);
  if (fixes.c_tol_size)
    tol.assign(prob.get_nc(), 1e-3);  // [shell fix] his: tol(0,1e-3)
#elif GAIT2017_IN_GRASP_SERVER == GAIT2017_DPT
  vector<double> tol(2, 1e-2);
  if (fixes.c_tol_size)
    tol.assign(prob.get_nc(), 1e-2);  // [shell fix] his: tol(2,1e-2)
#else
  vector<double> tol((t_steps - 1) * (1 + allegro_kdl.dof) + allegro_kdl.dof, 1e-5);
#endif

  prob.set_c_tol(tol);
  return {std::move(allegro_kdl_ptr), prob, joints_0, obj_offset, t_steps};
}

InGraspResult InGraspServer::plan(const InGraspRequest &req, std::optional<std::uint32_t> seed, const ShellFixes &fixes)
{
  Setup s = setup(*impl_, req, fixes);
  problem &prob = s.prob;
  const vector<double> &joints_0 = s.joints_0;
  manipulator_kdl::robotKDL &allegro_kdl = *s.allegro_kdl;
#ifdef IN_GRASP_WITH_SNOPT
  // his: pagmo::snopt7 (his pagmo_plugins_nonfree fork); library path "/usr/local/lib/"
#if GAIT2017_IN_GRASP_SERVER == GAIT2017_SD
  algorithm algo{ppnf::snopt7(false, impl_->snopt_library, impl_->snopt_minor_version)};
#elif GAIT2017_IN_GRASP_SERVER == GAIT2017_DPT
  ppnf::snopt7 sn_v(true, impl_->snopt_library, impl_->snopt_minor_version);
  algorithm algo{sn_v};
#else
  ppnf::snopt7 sn_v(false, impl_->snopt_library, impl_->snopt_minor_version);
  algorithm algo{sn_v};
#endif
#else
  throw std::runtime_error("built without SNOPT support (his in-grasp servers used SNOPT)");
#endif
  // his: population pop{prob,1u}; (one random individual, pagmo's random seed)
  population pop = seed ? population{prob, 1u, *seed} : population{prob, 1u};
  // Give initial seed:
#if GAIT2017_IN_GRASP_SERVER == GAIT2017_GAIT_TRAJ
  vector<double> x_in(160, 0.0);
  for (int i = 0; i < 10; ++i)
  {
    for (int j = 0; j < 16; ++j)
    {
      x_in[i * 16 + j] = joints_0[j];
    }
  }
  vector<double> f_in = prob.fitness(x_in);
  // pop.set_xf(0,x_in,f_in);
#else
  vector<double> x_in = joints_0;
  vector<double> f_in = prob.fitness(x_in);
#if GAIT2017_IN_GRASP_SERVER == GAIT2017_SD
  pop.set_xf(0, x_in, f_in);
#else
  // pop.set_xf(0,x_in,f_in);
#endif
#endif

  auto t0 = std::chrono::steady_clock::now();
  population pop_res = algo.evolve(pop);
  InGraspResult result;
  result.solve_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
#ifdef IN_GRASP_WITH_SNOPT
  result.solver_status = algo.extract<ppnf::snopt7>()->get_last_opt_result();
#endif
  result.champion_f = pop_res.champion_f();

  vector<double> j_best = pop_res.champion_x();

  vector<double> j_arr;

  j_arr.resize(16);
  for (int i = 0; i < j_best.size() / 16; i++)
  {
    for (int j = 0; j < 16; j++)
    {
      j_arr[j] = j_best[i * 16 + j];
    }
    result.joint_traj.push_back(j_arr);  // his: jt_pt.positions=j_arr; joint_traj.points.push_back(jt_pt);
  }
  result.n_js = j_arr;  // his: res.n_js (names set to the 16 joint names)

  // Update object pose:
  // Get initial object to thumb frame:
  // Get fk of current thumb joints:
  vector<double> thumb_joints;
  thumb_joints.push_back(j_arr[12]);
  thumb_joints.push_back(j_arr[13]);
  thumb_joints.push_back(j_arr[14]);
  thumb_joints.push_back(j_arr[15]);
  Eigen::MatrixXd thumb_mat = allegro_kdl.getFKEigen(3, thumb_joints);
  Eigen::MatrixXd n_object_pose = thumb_mat * s.obj_offset;
  vector<double> n_pose = allegro_kdl.frame_to_pose_(n_object_pose, false);
  for (int i = 0; i < 7; ++i)
    result.n_obj_pose[i] = n_pose[i];  // his: res.n_obj_pose (position x y z, orientation x y z w)
  return result;
}

vector<double> InGraspServer::evaluate(const InGraspRequest &req, const vector<double> &x, const ShellFixes &fixes)
{
  Setup s = setup(*impl_, req, fixes);
  return s.prob.fitness(x);
}
}  // namespace gait2017
