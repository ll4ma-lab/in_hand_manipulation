// Port of Bala's 2017 finger relocation service shell (MIGRATION.md M9 P2):
// in_hand_manipulation/src/finger_gaiting_sd_server.cpp, his final committed version (2017-10-18),
// which serves regrasp_planner/relocate_finger (grasp_gaits/RelocateFingerKin) for his gait loop.
// The problem (finger_gaiting_fns_sd.cpp) is compiled unmodified; this file replaces the ROS shell:
// main() becomes the constructor, finger_gait_call() becomes plan().
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace gait2017
{
/// The fields of RelocateFingerKin's request (grasp_gaits/srv @ ddbda3c^) that his server reads.
struct RelocationRequest
{
  std::array<double, 7> obj_pose{};                // position, quaternion (x y z w)
  std::vector<std::array<double, 3>> contact_pts;  // current contacts (stability constraint)
  int f_idx = 0;
  std::array<double, 3> des_contact_pt{};
  std::vector<double> js;  // 16 joint positions
};

struct RelocationResult
{
  std::vector<double> n_js;          // 16; only finger f_idx changed (res.n_js)
  std::vector<double> champion_f;    // cost, constraints (his server printed them)
  int solver_status = 0;             // SNOPT INFO
  double solve_time = 0.0;
};

class RelocationServer
{
public:
  /// main(): the collision checker with his hand convex-hull meshes (urlg_robots_description
  /// meshes/allegro/convex_hull/vertices/) and the object's vertex cloud.
  RelocationServer(const std::string &urdf_file, const std::string &hand_mesh_dir, const std::string &object_ply,
                   const std::string &snopt_library, int snopt_minor_version = 5);
  ~RelocationServer();

  /// finger_gait_call(). His population was one random individual (pagmo's default random seed);
  /// ``seed`` fixes it for reproducible runs.
  RelocationResult plan(const RelocationRequest &req, std::optional<std::uint32_t> seed = std::nullopt);

  /// His problem's fitness (cost, then constraints) for this request at finger joints ``x`` (4),
  /// e.g. at his recorded solution.
  std::vector<double> evaluate(const RelocationRequest &req, const std::vector<double> &x);

  struct Impl;

private:
  std::unique_ptr<Impl> impl_;
};
}  // namespace gait2017
