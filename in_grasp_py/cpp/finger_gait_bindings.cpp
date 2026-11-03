// pybind11 module in_grasp._finger_gait (MIGRATION.md M8): Bala's finger-gaiting pieces, which are
// independent of the in-grasp method variants. G1: his FCL collision layer (fcl_ccheck::handEnv).
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <tuple>

#include <in_hand_collision_lib/scene/hand_env.h>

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
}
