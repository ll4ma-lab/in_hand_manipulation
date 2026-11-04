// pybind11 module in_grasp._finger_gait (MIGRATION.md M8): Bala's finger-gaiting pieces, which are
// independent of the in-grasp method variants: his FCL collision layer (fcl_ccheck::handEnv, G1) and his
// 2018 finger relocation (FingerRelocator, G2), his gait-time contact-target in-grasp step
// (ContactInGraspPlanner, G3) and the kinematic relocation his recorded gait runs used
// (KinematicRelocator, G4).
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <tuple>

#include <in_hand_collision_lib/scene/hand_env.h>

#include "contact_in_grasp.hpp"
#include "finger_relocation.hpp"
#include "kinematic_relocation.hpp"
#include <pybind11/numpy.h>

namespace py = pybind11;

namespace
{
std::string read_text(const std::string &path)
{
  std::ifstream f(path);
  if (!f)
    throw std::invalid_argument("cannot read " + path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

// One coll_data as (signed distance, point on the link, point on the object), palm frame.
using ContactTuple = std::tuple<double, Eigen::Vector3d, Eigen::Vector3d>;

ContactTuple to_tuple(const coll_data &c) { return {c.distance, c.p1, c.p2}; }
}  // namespace

PYBIND11_MODULE(_finger_gait, m)
{
  m.doc() = "Bala's finger-gaiting pieces (collision layer, finger relocation); use in_grasp.collision";

  py::class_<fcl_ccheck::handEnv>(m, "HandEnv")
      .def(py::init([](const std::string &urdf_path, std::vector<std::string> link_names, float resolution) {
             auto env = std::make_unique<fcl_ccheck::handEnv>(resolution);
             std::string urdf = read_text(urdf_path);
             env->load_hand_links(link_names, urdf);
             return env;
           }),
           py::arg("urdf_path"), py::arg("link_names"), py::arg("octree_resolution") = 0.002f)
      // binvox file of the object mesh in its own frame (in_grasp.binvox)
      .def("load_obj", &fcl_ccheck::handEnv::load_obj, py::arg("binvox_path"))
      // [x y z qx qy qz qw] of the mesh frame in palm_link
      .def("update_grasp_obj_pose", [](fcl_ccheck::handEnv &env, std::vector<double> pose) {
             env.update_grasp_obj_pose(pose);
           }, py::arg("pose"))
      // Link poses [x y z qx qy qz qw] for every link in link_names; returns one contact per index.
      .def("check_contacts",
           [](fcl_ccheck::handEnv &env, std::vector<std::vector<double>> link_poses, std::vector<int> link_idx) {
             std::vector<coll_data> c_data;
             env.check_contacts(link_poses, c_data, link_idx);
             std::vector<ContactTuple> out;
             for (int i : link_idx)
               out.push_back(to_tuple(c_data[i]));
             return out;
           },
           py::arg("link_poses"), py::arg("link_idx"));

  using in_grasp::FingerRelocator;
  using in_grasp::RelocationRequest;
  using in_grasp::RelocationResult;
  using in_grasp::SolverOptions;

  // Same fields as in the variant modules (module_local there and here).
  py::class_<SolverOptions>(m, "SolverOptions", py::module_local())
      .def(py::init<>())
      .def_readwrite("solver", &SolverOptions::solver)
      .def_readwrite("snopt_library", &SolverOptions::snopt_library)
      .def_readwrite("snopt_minor_version", &SolverOptions::snopt_minor_version)
      .def_readwrite("time_limit", &SolverOptions::time_limit)
      .def_readwrite("max_iterations", &SolverOptions::max_iterations)
      .def_readwrite("seed", &SolverOptions::seed)
      .def_readwrite("verbosity", &SolverOptions::verbosity)
      .def_readwrite("shift_inequalities", &SolverOptions::shift_inequalities)
      .def_readwrite("integer_options", &SolverOptions::integer_options)
      .def_readwrite("numeric_options", &SolverOptions::numeric_options);

  py::class_<RelocationRequest>(m, "RelocationRequest", py::module_local())
      .def(py::init<>())
      .def_readwrite("init_joints", &RelocationRequest::init_joints)
      .def_readwrite("finger", &RelocationRequest::finger)
      .def_readwrite("target", &RelocationRequest::target)
      .def_readwrite("target_normal", &RelocationRequest::target_normal)
      .def_readwrite("target_joints", &RelocationRequest::target_joints)
      .def_readwrite("T", &RelocationRequest::T)
      .def_readwrite("initial_jtraj", &RelocationRequest::initial_jtraj);

  py::class_<RelocationResult>(m, "RelocationResult", py::module_local())
      .def_readonly("joint_traj", &RelocationResult::joint_traj)
      .def_readonly("final_tip", &RelocationResult::final_tip)
      .def_readonly("solve_time", &RelocationResult::solve_time)
      .def_readonly("initial_cost", &RelocationResult::initial_cost)
      .def_readonly("final_cost", &RelocationResult::final_cost)
      .def_readonly("max_constraint_violation", &RelocationResult::max_constraint_violation)
      .def_readonly("feasible", &RelocationResult::feasible)
      .def_readonly("solver_status", &RelocationResult::solver_status)
      .def_readonly("solver", &RelocationResult::solver);

  py::class_<FingerRelocator>(m, "FingerRelocator", py::module_local())
      .def(py::init<const std::string &, double>(), py::arg("urdf_path"), py::arg("octree_resolution") = 0.002)
      .def("set_object", &FingerRelocator::set_object, py::arg("binvox_path"), py::arg("pose"))
      .def("set_object_pose", &FingerRelocator::set_object_pose, py::arg("pose"))
      // The solve runs without the GIL; callers serialize solves (in_grasp.planner's lock).
      .def(
          "plan",
          [](FingerRelocator &self, const RelocationRequest &req, const SolverOptions &opts) {
            py::gil_scoped_release nogil;
            return self.plan(req, opts);
          },
          py::arg("request"), py::arg("options"))
      .def("fingertip", &FingerRelocator::fingertip, py::arg("q"), py::arg("finger"));

  using in_grasp::KinematicRelocationRequest;
  using in_grasp::KinematicRelocationResult;
  using in_grasp::KinematicRelocator;

  py::class_<KinematicRelocationRequest>(m, "KinematicRelocationRequest", py::module_local())
      .def(py::init<>())
      .def_readwrite("init_joints", &KinematicRelocationRequest::init_joints)
      .def_readwrite("finger", &KinematicRelocationRequest::finger)
      .def_readwrite("target", &KinematicRelocationRequest::target);

  py::class_<KinematicRelocationResult>(m, "KinematicRelocationResult", py::module_local())
      .def_readonly("joints", &KinematicRelocationResult::joints)
      .def_readonly("final_tip", &KinematicRelocationResult::final_tip)
      .def_readonly("stability", &KinematicRelocationResult::stability)
      .def_readonly("solve_time", &KinematicRelocationResult::solve_time)
      .def_readonly("initial_cost", &KinematicRelocationResult::initial_cost)
      .def_readonly("final_cost", &KinematicRelocationResult::final_cost)
      .def_readonly("max_constraint_violation", &KinematicRelocationResult::max_constraint_violation)
      .def_readonly("feasible", &KinematicRelocationResult::feasible)
      .def_readonly("solver_status", &KinematicRelocationResult::solver_status)
      .def_readonly("solver", &KinematicRelocationResult::solver);

  py::class_<KinematicRelocator>(m, "KinematicRelocator", py::module_local())
      .def(py::init<const std::string &>(), py::arg("urdf_path"))
      .def(
          "plan",
          [](KinematicRelocator &self, const KinematicRelocationRequest &req, const SolverOptions &opts) {
            py::gil_scoped_release nogil;
            return self.plan(req, opts);
          },
          py::arg("request"), py::arg("options"));

  using in_grasp::ContactInGraspPlanner;
  using in_grasp::ContactInGraspRequest;
  using in_grasp::ContactInGraspResult;
  using in_grasp::DistanceGrid;

  py::class_<DistanceGrid>(m, "DistanceGrid", py::module_local())
      .def(py::init([](Eigen::Vector3d origin, double pitch,
                       py::array_t<float, py::array::c_style | py::array::forcecast> values) {
             if (values.ndim() != 3)
               throw std::invalid_argument("values must be a 3-d array");
             DistanceGrid g;
             g.origin = origin;
             g.pitch = pitch;
             g.shape = {int(values.shape(0)), int(values.shape(1)), int(values.shape(2))};
             g.values.assign(values.data(), values.data() + values.size());
             return g;
           }),
           py::arg("origin"), py::arg("pitch"), py::arg("values"))
      .def("eval", [](const DistanceGrid &g, const Eigen::Vector3d &p) {
             Eigen::Vector3d grad;
             double d = g.eval(p, &grad);
             return std::make_tuple(d, grad);
           }, py::arg("point"));

  py::class_<ContactInGraspRequest>(m, "ContactInGraspRequest", py::module_local())
      .def(py::init<>())
      .def_readwrite("init_joints", &ContactInGraspRequest::init_joints)
      .def_readwrite("object_pose", &ContactInGraspRequest::object_pose)
      .def_readwrite("targets", &ContactInGraspRequest::targets)
      .def_readwrite("contacts", &ContactInGraspRequest::contacts)
      .def_readwrite("target_term", &ContactInGraspRequest::target_term)
      .def_readwrite("fingers", &ContactInGraspRequest::fingers)
      .def_readwrite("T", &ContactInGraspRequest::T)
      .def_readwrite("weights", &ContactInGraspRequest::weights);

  py::class_<ContactInGraspResult>(m, "ContactInGraspResult", py::module_local())
      .def_readonly("joint_traj", &ContactInGraspResult::joint_traj)
      .def_readonly("final_object_pose", &ContactInGraspResult::final_object_pose)
      .def_readonly("contact_distance_start", &ContactInGraspResult::contact_distance_start)
      .def_readonly("contact_distance_end", &ContactInGraspResult::contact_distance_end)
      .def_readonly("workspace_distance_start", &ContactInGraspResult::workspace_distance_start)
      .def_readonly("workspace_distance_end", &ContactInGraspResult::workspace_distance_end)
      .def_readonly("solve_time", &ContactInGraspResult::solve_time)
      .def_readonly("initial_cost", &ContactInGraspResult::initial_cost)
      .def_readonly("final_cost", &ContactInGraspResult::final_cost)
      .def_readonly("max_constraint_violation", &ContactInGraspResult::max_constraint_violation)
      .def_readonly("feasible", &ContactInGraspResult::feasible)
      .def_readonly("solver_status", &ContactInGraspResult::solver_status)
      .def_readonly("solver", &ContactInGraspResult::solver);

  py::class_<ContactInGraspPlanner>(m, "ContactInGraspPlanner", py::module_local())
      .def(py::init<const std::string &>(), py::arg("urdf_path"))
      .def("set_workspace", &ContactInGraspPlanner::set_workspace, py::arg("finger"), py::arg("grid"))
      .def(
          "plan",
          [](ContactInGraspPlanner &self, const ContactInGraspRequest &req, const SolverOptions &opts) {
            py::gil_scoped_release nogil;
            return self.plan(req, opts);
          },
          py::arg("request"), py::arg("options"));
}
