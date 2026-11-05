// Port of in_hand_manipulation/src/finger_gaiting_sd_server.cpp (Bala, 2017-10-18); see the header.
// Comments "his:" quote the original where the port differs; everything else follows it line by line.
#include "gait2017_relocation.hpp"

#include <optimization_pkg/wrapper/pagmo_wrapper_full.hpp>
#ifdef IN_GRASP_WITH_SNOPT
#include <pagmo_plugins_nonfree/snopt7.hpp>
#endif

#include <chrono>
#include <stdexcept>

using namespace pagmo;

namespace gait2017
{
struct RelocationServer::Impl
{
  collisionChecker c_check;  // his: a global
  std::string urdf_file;
  std::string snopt_library;
  int snopt_minor_version = 5;
};

RelocationServer::RelocationServer(const std::string &urdf_file, const std::string &hand_mesh_dir,
                                   const std::string &object_ply, const std::string &snopt_library,
                                   int snopt_minor_version)
  : impl_(std::make_unique<Impl>())
{
  impl_->urdf_file = urdf_file;
  impl_->snopt_library = snopt_library;
  impl_->snopt_minor_version = snopt_minor_version;
  collisionChecker &c_check = impl_->c_check;
  c_check.min_env_size = 3;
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
  c_check.initialize_robot_state(r_files.size(), r_files);
  // his: obj_file = "/home/bala/object_models/" + /obj_name + "/google_16k/vertices.ply"
  vector<double> pose;
  c_check.add_obj_cloud(object_ply, pose);
}

RelocationServer::~RelocationServer() = default;

// finger_gait_call() up to the solver: the problem for this request, and the finger's joint indices.
struct Setup
{
  // Every copy of a robotKDL shares its FK/Jacobian solvers, which reference this one's chains, so it
  // must outlive the problem (his: a local of finger_gait_call, alive through the solve).
  std::unique_ptr<manipulator_kdl::robotKDL> allegro_kdl;
  problem prob;
  vector<double> f_joints;
};

static Setup setup(RelocationServer::Impl &impl, const RelocationRequest &req)
{
  if (req.js.size() != 16)
    throw std::invalid_argument("js must have 16 joint positions");
  if (req.f_idx < 0 || req.f_idx > 3)
    throw std::invalid_argument("f_idx must be in 0..3");
  collisionChecker &c_check = impl.c_check;

  // Get data:
  vector<double> obj_pose_q(req.obj_pose.begin(), req.obj_pose.end());
  c_check.update_env_pose(obj_pose_q);
  vector<double> finger_des_pt(req.des_contact_pt.begin(), req.des_contact_pt.end());
  vector<double> finger;
  finger.push_back(req.f_idx);
  // Get joints for finger:
  vector<double> f_joints;
  f_joints.resize(4);  // dof per finger
  f_joints[0] = finger[0] * 4 + 0;
  f_joints[1] = finger[0] * 4 + 1;
  f_joints[2] = finger[0] * 4 + 2;
  f_joints[3] = finger[0] * 4 + 3;
  // Initial joint angles:
  vector<double> init_joints;
  init_joints.push_back(req.js[f_joints[0]]);
  init_joints.push_back(req.js[f_joints[1]]);
  init_joints.push_back(req.js[f_joints[2]]);
  init_joints.push_back(req.js[f_joints[3]]);
  vector<double> q(req.js.begin(), req.js.end());
  // Setup data_arr for optimzation:
  // data_arr=[finger_des_pt,finger,f_joints]
  vector<vector<double>> data_arr;
  data_arr.resize(5);
  data_arr[0] = finger_des_pt;
  data_arr[1] = finger;
  data_arr[2] = f_joints;
  vector<double> cpt_dist;
  cpt_dist.push_back(-0.005);
  cpt_dist.push_back(-0.001);
  data_arr[4] = cpt_dist;
  // Add contact points for stability computation:
  for (int i = 0; i < req.contact_pts.size(); ++i)
  {
    vector<double> cpt(req.contact_pts[i].begin(), req.contact_pts[i].end());
    data_arr.push_back(cpt);
  }
  // stability threshold:
  vector<double> st_th = {0.02, -1.0};
  data_arr.push_back(st_th);
  // Load allegro kdl object:
  vector<string> ee_names = {"index_tip", "middle_tip", "ring_tip", "thumb_tip"};
  vector<string> base_names = {"palm_link", "palm_link", "palm_link", "palm_link"};
  vector<string> link_names = {"index_link_1", "index_link_2", "index_tip",
                               "middle_link_1", "middle_link_2", "middle_tip",
                               "ring_link_1", "ring_link_2", "ring_tip",
                               "thumb_link_2", "thumb_link_3", "thumb_tip"};
  vector<double> g_vec = {0.0, 0.0, 0.0};  // Gravity needed for dynamics, lets assume we are in space.
  auto allegro_kdl_ptr = std::make_unique<manipulator_kdl::robotKDL>(impl.urdf_file, base_names, ee_names, link_names, g_vec);
  manipulator_kdl::robotKDL &allegro_kdl = *allegro_kdl_ptr;
  allegro_kdl.urdfParser();
  vector<int> link_idx = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
  vector<int> joint_idx_low = {0, 0, 0, 4, 4, 4, 8, 8, 8, 12, 12, 12};
  vector<int> joint_idx_up = {2, 3, 4, 6, 7, 8, 10, 11, 12, 15, 16, 16};
  vector<int> kdl_link_idx = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
  vector<vector<double>> l_poses;
  // Get finger link poses
  for (int i = 0; i < link_idx.size(); i++)
  {
    vector<double> f_q(&q[joint_idx_low[i]], &q[joint_idx_up[i]]);
    vector<double> l_pose_arr = allegro_kdl.getLinkPose(f_q, kdl_link_idx[i]);
    l_poses.push_back(l_pose_arr);
  }
  // Update link poses in collision checker:
  c_check.update_robot_state(l_poses, link_idx);
  // Setup optimization:
  int t_steps = 1;
  allegro_kdl.dof = 4;
  vector<double> vel_limits;
  vel_limits.resize(4, 100.15);
  opt_problems::optProblem opt_problem_(t_steps, allegro_kdl, c_check, data_arr, vel_limits, init_joints);
  problem prob{trajectory_optimization{opt_problem_}};
  vector<double> tol(4, 1e-2);
  prob.set_c_tol(tol);
  return {std::move(allegro_kdl_ptr), prob, f_joints};
}

RelocationResult RelocationServer::plan(const RelocationRequest &req, std::optional<std::uint32_t> seed)
{
  Setup s = setup(*impl_, req);
  problem &prob = s.prob;
  const vector<double> &f_joints = s.f_joints;
  int t_steps = 1;
#ifdef IN_GRASP_WITH_SNOPT
  ppnf::snopt7 sn_v(false, impl_->snopt_library, impl_->snopt_minor_version);  // his: pagmo::snopt7 sn_v(false,"/usr/local/lib/")
  sn_v.set_integer_option("Iterations limit", 100);
  sn_v.set_numeric_option("Linesearch tolerance", 0.1);
  algorithm algo{sn_v};
#else
  throw std::runtime_error("built without SNOPT support (his relocation server used SNOPT)");
#endif
  // his: population pop{prob,1u}; (one random individual, pagmo's random seed)
  population pop = seed ? population{prob, 1u, *seed} : population{prob, 1u};
  auto t0 = std::chrono::steady_clock::now();
  population pop_res = algo.evolve(pop);
  RelocationResult result;
  result.solve_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
#ifdef IN_GRASP_WITH_SNOPT
  result.solver_status = algo.extract<ppnf::snopt7>()->get_last_opt_result();
#endif
  result.champion_f = pop_res.champion_f();
  vector<double> j_best = pop_res.champion_x();
  // (his collision-refinement second solve was commented out)
  vector<double> j_arr;
  j_arr.resize(16);
  j_arr = req.js;
  for (int i = 0; i < t_steps; i++)
  {
    for (int j = 0; j < 4; j++)
    {
      j_arr[f_joints[j]] = j_best[i * 4 + j];
    }
  }
  result.n_js = j_arr;  // his: res.n_js (names set to the 16 joint names)
  return result;
}

vector<double> RelocationServer::evaluate(const RelocationRequest &req, const vector<double> &x)
{
  Setup s = setup(*impl_, req);
  return s.prob.fitness(x);
}
}  // namespace gait2017
