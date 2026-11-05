// Port of Bala's 2017 in-grasp gait service shells (MIGRATION.md M9 P2): his final committed
// in_grasp_manipulation/src/old/in_grasp_{sd,dpt,gait_traj}_server.cpp (2017-10-16), which serve
// in_hand/primitive/in_grasp_manipulation (in_grasp_manipulation/InGraspManipulationSd) for his
// gait loop. The three files differ in a few lines; gait2017_in_grasp.cpp ports them as one file,
// compiled once per server (GAIT2017_IN_GRASP_SERVER), each against the problem it linked:
//   sd, dpt:   problems/old/in_grasp_gait.cpp       (T = 1)
//   gait_traj: problems/old/in_grasp_gait_traj.cpp  (T = req.T)
// main() becomes the constructor, in_grasp_call() becomes plan().
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace gait2017
{
/// InGraspManipulationSd's request (unchanged 2017-09-08 .. HEAD).
struct InGraspRequest
{
  std::vector<double> init_joints;                       // 16 joint positions
  std::array<double, 7> object_pose{};                   // position, quaternion (x y z w)
  std::vector<std::array<double, 3>> des_contact_pts;    // desired contacts, palm frame
  std::vector<int> f_index;
  int T = 1;
  std::vector<double> weights;
  std::array<double, 7> desired_object_pose{};
};

struct InGraspResult
{
  std::vector<double> n_js;                    // res.n_js: the last trajectory point
  std::array<double, 7> n_obj_pose{};          // res.n_obj_pose: object carried by the rigid finger (thumb)
  std::vector<std::vector<double>> joint_traj; // res.joint_traj points
  std::vector<double> champion_f;              // cost, constraints (his servers printed them)
  int solver_status = 0;                       // SNOPT INFO
  double solve_time = 0.0;
};

/// Toggles for defects in his shells (off: as committed). They let a server run in the provenance
/// search; they never change his problems. (The sd server also needs a build-time fix to link at
/// all: gait2017_in_grasp.cpp.)
struct ShellFixes
{
  // sd, dpt: the c_tol vector has the wrong size for the problem (sd 0, dpt 2; the problem has
  // 1 constraint at T = 1), which pagmo rejects. On: his value, once per constraint.
  bool c_tol_size = false;
  // sd: robotKDL::f_dof is never set (it has no initialiser) and his gradient indexes with it.
  // On: 4, as his dpt and gait_traj servers set it.
  bool f_dof = false;
};

class InGraspServer
{
public:
  /// main(): the collision checker with his hand convex-hull meshes, the four reachable-workspace
  /// hulls (his urlg_robots_description/meshes/allegro/convex_hull/vertices/reachable_cvx_
  /// {index,middle,ring,thumb}.ply, lost) and the object's vertex cloud.
  InGraspServer(const std::string &urdf_file, const std::string &hand_mesh_dir,
                const std::vector<std::string> &reachable_hulls, const std::string &object_ply,
                const std::string &snopt_library, int snopt_minor_version = 5);
  ~InGraspServer();

  /// in_grasp_call(). sd seeds SNOPT with the current joints; dpt and gait_traj start from one
  /// random individual (pagmo's random seed), which ``seed`` fixes.
  InGraspResult plan(const InGraspRequest &req, std::optional<std::uint32_t> seed = std::nullopt,
                     const ShellFixes &fixes = {});

  /// His problem's fitness (cost, then constraints) for this request at ``x`` (16 * T joints).
  std::vector<double> evaluate(const InGraspRequest &req, const std::vector<double> &x,
                               const ShellFixes &fixes = {});

  /// "sd", "dpt" or "gait_traj".
  static const char *server_name();

  struct Impl;

private:
  std::unique_ptr<Impl> impl_;
};
}  // namespace gait2017
