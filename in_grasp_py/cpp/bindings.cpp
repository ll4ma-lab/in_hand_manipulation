// pybind11 bindings for one method variant (MIGRATION.md M3). CMake compiles this file once per
// variant into the extension module in_grasp._<variant>; the public API is in_grasp/planner.py.
//
// Every variant binds the same C++ types, so they are registered module_local: each module keeps
// its own Python classes instead of clashing in pybind11's process-wide type registry.
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "planner.hpp"

#ifndef IN_GRASP_MODULE
#error "IN_GRASP_MODULE must be the extension module name (set by CMake)"
#endif

namespace py = pybind11;
using namespace in_grasp;

PYBIND11_MODULE(IN_GRASP_MODULE, m)
{
  m.doc() = "In-grasp planner compiled with one method variant (see VARIANT); use in_grasp.Planner";
  m.attr("VARIANT") = Planner::variant();
  m.attr("HAS_SNOPT") = Planner::has_snopt();

  py::class_<Config>(m, "Config", py::module_local())
      .def(py::init<>())
      .def_readwrite("urdf_path", &Config::urdf_path)
      .def_readwrite("base_frames", &Config::base_frames)
      .def_readwrite("ee_frames", &Config::ee_frames)
      .def_readwrite("joint_names", &Config::joint_names)
      .def_readwrite("link_names", &Config::link_names);

  py::class_<Request>(m, "Request", py::module_local())
      .def(py::init<>())
      .def_readwrite("init_joints", &Request::init_joints)
      .def_readwrite("object_pose", &Request::object_pose)
      .def_readwrite("desired_object_pose", &Request::desired_object_pose)
      .def_readwrite("weights", &Request::weights)
      .def_readwrite("fingers", &Request::fingers)
      .def_readwrite("rigid_finger", &Request::rigid_finger)
      .def_readwrite("T", &Request::T)
      .def_readwrite("initialize_opt", &Request::initialize_opt)
      .def_readwrite("final_joints", &Request::final_joints)
      .def_readwrite("initial_jtraj", &Request::initial_jtraj)
      .def_readwrite("legacy_finger_offsets", &Request::legacy_finger_offsets);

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

  py::class_<Result>(m, "Result", py::module_local())
      .def_readonly("joint_traj", &Result::joint_traj)
      .def_readonly("obj_traj", &Result::obj_traj)
      .def_readonly("final_object_pose", &Result::final_object_pose)
      .def_readonly("solve_time", &Result::solve_time)
      .def_readonly("initial_cost", &Result::initial_cost)
      .def_readonly("final_cost", &Result::final_cost)
      .def_readonly("max_constraint_violation", &Result::max_constraint_violation)
      .def_readonly("feasible", &Result::feasible)
      .def_readonly("solver_status", &Result::solver_status)
      .def_readonly("solver", &Result::solver);

  py::class_<Planner>(m, "Planner", py::module_local())
      .def(py::init<const Config &>(), py::arg("config"))
      // The solve runs without the GIL so a GUI thread keeps running; callers serialize solves.
      .def(
          "plan",
          [](const Planner &self, const Request &req, const SolverOptions &opts) {
            py::gil_scoped_release nogil;
            return self.plan(req, opts);
          },
          py::arg("request"), py::arg("options"))
      .def("fingertip_pose", &Planner::fingertip_pose, py::arg("q"), py::arg("finger"))
      .def_property_readonly("lower_limits", &Planner::lower_limits)
      .def_property_readonly("upper_limits", &Planner::upper_limits);

  m.def("validate", &Planner::validate, py::arg("request"), py::arg("options"),
        "Raises ValueError when the request can't be planned");
}
