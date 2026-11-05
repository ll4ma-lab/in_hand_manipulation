// pybind11 module in_grasp._gait2017_relocation: Bala's 2017 finger relocation server (his
// finger_gaiting_fns_sd.cpp problem with the ported shell, MIGRATION.md M9 P2). Use it through
// in_grasp.gait2017, which registers it as his regrasp_planner/relocate_finger service.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "gait2017_relocation.hpp"

namespace py = pybind11;

PYBIND11_MODULE(_gait2017_relocation, m)
{
  using gait2017::RelocationRequest;
  using gait2017::RelocationResult;
  using gait2017::RelocationServer;
  py::class_<RelocationRequest>(m, "RelocationRequest", py::module_local())
      .def(py::init<>())
      .def_readwrite("obj_pose", &RelocationRequest::obj_pose)
      .def_readwrite("contact_pts", &RelocationRequest::contact_pts)
      .def_readwrite("f_idx", &RelocationRequest::f_idx)
      .def_readwrite("des_contact_pt", &RelocationRequest::des_contact_pt)
      .def_readwrite("js", &RelocationRequest::js);
  py::class_<RelocationResult>(m, "RelocationResult", py::module_local())
      .def_readonly("n_js", &RelocationResult::n_js)
      .def_readonly("champion_f", &RelocationResult::champion_f)
      .def_readonly("solver_status", &RelocationResult::solver_status)
      .def_readonly("solve_time", &RelocationResult::solve_time);
  py::class_<RelocationServer>(m, "RelocationServer", py::module_local())
      .def(py::init<const std::string &, const std::string &, const std::string &, const std::string &, int>(),
           py::arg("urdf_file"), py::arg("hand_mesh_dir"), py::arg("object_ply"), py::arg("snopt_library"),
           py::arg("snopt_minor_version") = 5)
      .def(
          "plan",
          [](RelocationServer &self, const RelocationRequest &req, std::optional<std::uint32_t> seed) {
            py::gil_scoped_release nogil;
            return self.plan(req, seed);
          },
          py::arg("request"), py::arg("seed") = py::none())
      .def("evaluate", &RelocationServer::evaluate, py::arg("request"), py::arg("x"));
}
