// ROS-free stand-in for ROS urdf's urdf::Model: the parts robot_kdl.cpp uses (initString, and
// initFile for the 2017 robot_kdl, plus the urdf::ModelInterface members), built directly on urdfdom.
#ifndef LL4MA_COMPAT_URDF_MODEL_HPP
#define LL4MA_COMPAT_URDF_MODEL_HPP

#include <fstream>
#include <sstream>
#include <string>

#include <urdf_model/model.h>
#if __has_include(<urdf_parser/urdf_parser.hpp>)
#include <urdf_parser/urdf_parser.hpp>
#else  // urdfdom < 4 (Ubuntu 22.04's 3.0)
#include <urdf_parser/urdf_parser.h>
#endif

namespace urdf
{
class Model : public ModelInterface
{
public:
  bool initString(const std::string &xml)
  {
    ModelInterfaceSharedPtr model = parseURDF(xml);
    if (!model)
      return false;
    static_cast<ModelInterface &>(*this) = *model;
    return true;
  }

  bool initFile(const std::string &filename)
  {
    std::ifstream f(filename);
    if (!f)
      return false;
    std::stringstream xml;
    xml << f.rdbuf();
    return initString(xml.str());
  }
};
}  // namespace urdf

#endif
