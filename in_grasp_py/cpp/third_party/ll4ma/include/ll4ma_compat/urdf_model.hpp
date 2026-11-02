// ROS-free stand-in for ROS urdf's urdf::Model: the parts robot_kdl.cpp uses (initString,
// plus the urdf::ModelInterface members), built directly on urdfdom.
#ifndef LL4MA_COMPAT_URDF_MODEL_HPP
#define LL4MA_COMPAT_URDF_MODEL_HPP

#include <string>

#include <urdf_model/model.h>
#include <urdf_parser/urdf_parser.hpp>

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
};
}  // namespace urdf

#endif
