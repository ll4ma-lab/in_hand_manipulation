// Reduced stand-in for ll4ma_collision_wrapper@391e5e6 libs/pcl_add/pcl_eigen_conversion.h: only the
// binvox -> octomap loader (no PCL), which is all fcl_ccheck::handEnv::load_obj uses.
#pragma once

#include <iostream>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <octomap/octomap.h>

// As the original header (std) and the ROS/PCL headers it pulled in (Eigen) did for the checker:
using namespace std;
using namespace Eigen;

class pclEigen
{
public:
  void loadBinvoxOctree(const std::string &bvox_file, octomap::OcTree* tree);
};
