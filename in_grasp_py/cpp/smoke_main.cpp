// C++ smoke test for the ROS-free planner (MIGRATION.md M2): plans goal #0 of
// in_grasp_manipulation/data/initial_data/goal_poses/relaxed-rigidity.csv (Apple, fingers 0,1,3)
// the way generate_in_grasp.py does: a T=1 solve, then T=10 seeded with its final joints.
//
//   in_grasp_smoke [urdf] [ipopt|snopt] [libsnopt7_c.so]
#include <cmath>
#include <cstdio>
#include <exception>
#include <string>

#include <Eigen/Geometry>

#include "planner.hpp"

namespace
{
// [x, y, z, roll, pitch, yaw] with static-XYZ Euler angles (tf.transformations / scipy "xyz").
Eigen::Matrix4d pose6(double x, double y, double z, double r, double p, double yaw)
{
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX())).toRotationMatrix();
  T.block<3, 1>(0, 3) << x, y, z;
  return T;
}

void pose_error(const Eigen::Matrix4d &Ta, const Eigen::Matrix4d &Tb, double &dp, double &dr)
{
  dp = (Ta.block<3, 1>(0, 3) - Tb.block<3, 1>(0, 3)).norm();
  dr = Eigen::AngleAxisd(Eigen::Matrix3d(Ta.block<3, 3>(0, 0).transpose() * Tb.block<3, 3>(0, 0))).angle();
}

void report(const char *stage, const in_grasp::Result &r)
{
  std::printf("%-6s %s status=%d feasible=%d cost %.4g -> %.4g  max_violation=%.2e  %d points  %.3f s\n",
              stage, r.solver.c_str(), r.solver_status, int(r.feasible), r.initial_cost, r.final_cost,
              r.max_constraint_violation, int(r.joint_traj.rows()), r.solve_time);
}
}  // namespace

int main(int argc, char **argv)
{
  try
  {
    in_grasp::Config config;
    config.urdf_path = argc > 1 ? argv[1] : IN_GRASP_DEFAULT_URDF;
    in_grasp::SolverOptions opts;
    if (argc > 2)
      opts.solver = argv[2];
    if (argc > 3)
      opts.snopt_library = argv[3];

    in_grasp::Planner planner(config);
    std::printf("variant=%s snopt=%d urdf=%s\n", in_grasp::Planner::variant(), int(in_grasp::Planner::has_snopt()),
                config.urdf_path.c_str());

    in_grasp::Request req;
    req.init_joints.resize(16);
    req.init_joints << 0.0, 0.1, 1.0, 1.4, 0.0, 0.1, 1.0, 1.4, 0.0, 0.0, 0.0, 0.0, 1.6, 0.0, 0.6, 1.1;
    req.object_pose = pose6(0.0565736608, 0.0442625065, 0.0518366411, 0.0, 0.0, -8.67361737988e-18);
    req.desired_object_pose = pose6(0.1024474138, 0.0450617257, 0.0158757105,
                                    -0.1002139316, 0.3597762554, -0.1055794574);
    req.fingers = {0, 1, 3};
    // generate_in_grasp.py presets; each benchmark method ran with its own ("rr" for the rr variants).
    const std::string variant = in_grasp::Planner::variant();
    const std::vector<double> preset = variant == "ik_rigid"        ? std::vector<double>{0.1, 0.1, 1.0, 0.0, 0.4}
                                       : variant == "point_contact" ? std::vector<double>{0.0, 0.05, 1.0, 0.0, 0.4}
                                                                    : std::vector<double>{0.001, 0.05, 1.0, 0.01, 0.4};

    // Stage 1: T=1, no smoothing term, loose velocity limit.
    req.weights = preset;
    req.weights[3] = 0.0;
    req.weights[4] = 10.5;
    req.T = 1;
    in_grasp::Result r1 = planner.plan(req, opts);
    report("T=1", r1);

    // Stage 2: T=10 seeded with the stage-1 final joints.
    req.weights = preset;
    req.T = 10;
    req.final_joints = r1.joint_traj.bottomRows<1>().transpose();
    in_grasp::Result r2 = planner.plan(req, opts);
    report("T=10", r2);

    double p0, r0, pf, rf;
    pose_error(r2.obj_traj.front(), req.desired_object_pose, p0, r0);
    pose_error(r2.final_object_pose, req.desired_object_pose, pf, rf);
    std::printf("object pose vs goal: %.1f mm, %.1f deg -> %.1f mm, %.1f deg\n", p0 * 1e3, r0 * 180.0 / M_PI,
                pf * 1e3, rf * 180.0 / M_PI);

    bool ok = r2.joint_traj.rows() == req.T + 1 && int(r2.obj_traj.size()) == req.T + 1 && r2.feasible &&
              r2.max_constraint_violation <= 1e-4 && pf < 0.5 * p0;
    std::printf("%s\n", ok ? "SMOKE OK" : "SMOKE FAILED");
    return ok ? 0 : 1;
  }
  catch (const std::exception &e)
  {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 2;
  }
}
