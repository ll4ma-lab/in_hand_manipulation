# Fails if any header in the build's include closure comes from ROS.
#   cmake -DNINJA=<ninja> -DBUILD_DIR=<build dir> -P check_no_ros_headers.cmake
execute_process(COMMAND ${NINJA} -C ${BUILD_DIR} -t deps
  OUTPUT_VARIABLE deps RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "ninja -t deps failed (${rc})")
endif()
# Sanity: the log must cover the planner and the vendored KDL wrapper.
foreach(expected planner.cpp robot_kdl.h in_grasp_opt_problem.hpp)
  string(FIND "${deps}" "${expected}" pos)
  if(pos EQUAL -1)
    message(FATAL_ERROR "dependency log has no ${expected}; build first")
  endif()
endforeach()

string(REGEX MATCHALL
  "[^\n]*(/opt/ros/|/ros/[a-z_]+\\.h|/(tf|tf2|tf_conversions|eigen_conversions|geometry_msgs|sensor_msgs|trajectory_msgs|visualization_msgs|std_msgs|roscpp|urdf)/[^\n]*\\.h)[^\n]*"
  ros_lines "${deps}")
if(ros_lines)
  list(REMOVE_DUPLICATES ros_lines)
  string(REPLACE ";" "\n" ros_lines "${ros_lines}")
  message(FATAL_ERROR "ROS headers in the include closure:\n${ros_lines}")
endif()
message(STATUS "no ROS headers in the include closure")
