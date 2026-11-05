// pybind11 modules in_grasp._gait2017_in_grasp_{sd,dpt,gait_traj}: Bala's 2017 in-grasp gait
// servers (MIGRATION.md M9 P2), one module per server (GAIT2017_MODULE). Use them through
// in_grasp.gait2017, which registers one as his in_hand/primitive/in_grasp_manipulation service.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "gait2017_in_grasp.hpp"

namespace py = pybind11;

PYBIND11_MODULE(GAIT2017_MODULE, m)
{
  using gait2017::InGraspRequest;
  using gait2017::InGraspResult;
  using gait2017::InGraspServer;
  using gait2017::ShellFixes;
  m.attr("SERVER") = InGraspServer::server_name();
  py::class_<InGraspRequest>(m, "InGraspRequest", py::module_local())
      .def(py::init<>())
      .def_readwrite("init_joints", &InGraspRequest::init_joints)
      .def_readwrite("object_pose", &InGraspRequest::object_pose)
      .def_readwrite("des_contact_pts", &InGraspRequest::des_contact_pts)
      .def_readwrite("f_index", &InGraspRequest::f_index)
      .def_readwrite("T", &InGraspRequest::T)
      .def_readwrite("weights", &InGraspRequest::weights)
      .def_readwrite("desired_object_pose", &InGraspRequest::desired_object_pose);
  py::class_<InGraspResult>(m, "InGraspResult", py::module_local())
      .def_readonly("n_js", &InGraspResult::n_js)
      .def_readonly("n_obj_pose", &InGraspResult::n_obj_pose)
      .def_readonly("joint_traj", &InGraspResult::joint_traj)
      .def_readonly("champion_f", &InGraspResult::champion_f)
      .def_readonly("solver_status", &InGraspResult::solver_status)
      .def_readonly("solve_time", &InGraspResult::solve_time);
  py::class_<ShellFixes>(m, "ShellFixes", py::module_local())
      .def(py::init([](bool c_tol_size, bool f_dof) { return ShellFixes{c_tol_size, f_dof}; }),
           py::arg("c_tol_size") = false, py::arg("f_dof") = false)
      .def_readwrite("c_tol_size", &ShellFixes::c_tol_size)
      .def_readwrite("f_dof", &ShellFixes::f_dof);
  py::class_<InGraspServer>(m, "InGraspServer", py::module_local())
      .def(py::init<const std::string &, const std::string &, const std::vector<std::string> &, const std::string &,
                    const std::string &, int>(),
           py::arg("urdf_file"), py::arg("hand_mesh_dir"), py::arg("reachable_hulls"), py::arg("object_ply"),
           py::arg("snopt_library"), py::arg("snopt_minor_version") = 5)
      .def(
          "plan",
          [](InGraspServer &self, const InGraspRequest &req, std::optional<std::uint32_t> seed, const ShellFixes &fixes) {
            py::gil_scoped_release nogil;
            return self.plan(req, seed, fixes);
          },
          py::arg("request"), py::arg("seed") = py::none(), py::arg("fixes") = ShellFixes{})
      .def("evaluate", &InGraspServer::evaluate, py::arg("request"), py::arg("x"), py::arg("fixes") = ShellFixes{});
}
