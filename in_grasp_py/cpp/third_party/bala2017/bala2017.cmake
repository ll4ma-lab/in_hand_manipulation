# Bala's 2017 gait servers (MIGRATION.md M9 P2): his final committed relocation and in-grasp gait
# problems, compiled unmodified from their original locations, against his 2017 dependencies
# vendored here (README.md). Included from in_grasp_py/CMakeLists.txt when PCL is found.
enable_language(C)
set(B17 ${CMAKE_CURRENT_LIST_DIR})
set(IHM_REPO ${CMAKE_CURRENT_SOURCE_DIR}/..)

# libccd as his install script built it: master of 2017-12, single precision (its default).
option(BALA2017_CCD_DOUBLE "Build his libccd in double precision (his build: single)" OFF)
if(BALA2017_CCD_DOUBLE)
  set(CCD_DOUBLE ON)
  set(CCD_SINGLE OFF)
else()
  set(CCD_SINGLE ON)
  set(CCD_DOUBLE OFF)
endif()
configure_file(${B17}/libccd/src/ccd/config.h.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/bala2017/ccd/config.h)
add_library(bala2017_ccd STATIC
  ${B17}/libccd/src/ccd.c ${B17}/libccd/src/mpr.c ${B17}/libccd/src/polytope.c
  ${B17}/libccd/src/support.c ${B17}/libccd/src/vec3.c)
# Hidden, static: never mixed with the env's libccd-double that FCL uses.
set_target_properties(bala2017_ccd PROPERTIES C_VISIBILITY_PRESET hidden)
target_include_directories(bala2017_ccd BEFORE PUBLIC ${CMAKE_CURRENT_BINARY_DIR}/bala2017 ${B17}/libccd/src)
target_compile_definitions(bala2017_ccd PUBLIC CCD_STATIC_DEFINE)
target_link_libraries(bala2017_ccd PUBLIC m)

# robot_kdl as of 2017-10 (with getFKEigen), and kdl_parser, ROS-free.
add_library(bala2017_kdl STATIC ${B17}/src/manipulator_kdl/robot_kdl.cpp ${LL4MA_DIR}/src/kdl_parser.cpp)
target_include_directories(bala2017_kdl BEFORE PUBLIC ${B17}/include)
target_include_directories(bala2017_kdl PUBLIC ${LL4MA_DIR}/include ${orocos_kdl_INCLUDE_DIRS})
target_link_libraries(bala2017_kdl PUBLIC
  ${orocos_kdl_LIBRARIES} urdfdom::urdfdom_model console_bridge::console_bridge Eigen3::Eigen Boost::headers)

# pcl_mesh_tools' libccd convex collision checker (2017-11), ROS-free.
add_library(bala2017_collision STATIC
  ${B17}/src/collision_checker/convex_collision_checker.cpp
  ${B17}/src/pcl_add/pcl_eigen_conversion.cpp
  ${B17}/src/pcl_add/convexdecomp.cpp
  ${B17}/src/pcl_add/sphere_sampling.cpp)
target_include_directories(bala2017_collision BEFORE PUBLIC ${B17}/include)
target_include_directories(bala2017_collision PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(bala2017_collision PUBLIC bala2017_ccd ${PCL_LIBRARIES} Eigen3::Eigen Boost::headers)

# His gait problems, unmodified (each defines opt_problems::optProblem, so each gets its own module).
#   relocation: in_hand_manipulation finger_gaiting_fns_sd.cpp (finger_gaiting_sd_server)
#   in-grasp:   in_grasp_manipulation problems/old/in_grasp_gait.cpp (in_grasp_sd_server and
#               in_grasp_dpt_server = in_grasp_reachable_server) and in_grasp_gait_traj.cpp
#               (in_grasp_gait_traj_server)
set(BALA2017_PROBLEMS
  relocation_sd ${IHM_REPO}/in_hand_manipulation/src/problems/finger_gaiting_fns_sd.cpp
  in_grasp_gait ${IHM_REPO}/in_grasp_manipulation/src/problems/old/in_grasp_gait.cpp
  in_grasp_gait_traj ${IHM_REPO}/in_grasp_manipulation/src/problems/old/in_grasp_gait_traj.cpp)
set(BALA2017_PROBLEM_TARGETS)
list(LENGTH BALA2017_PROBLEMS n)
math(EXPR last "${n} - 1")
foreach(i RANGE 0 ${last} 2)
  math(EXPR j "${i} + 1")
  list(GET BALA2017_PROBLEMS ${i} name)
  list(GET BALA2017_PROBLEMS ${j} src)
  add_library(bala2017_${name} STATIC ${src})
  target_link_libraries(bala2017_${name} PUBLIC bala2017_collision bala2017_kdl Pagmo::pagmo)
  if(pagmo_plugins_nonfree_FOUND)
    target_compile_definitions(bala2017_${name} PUBLIC IN_GRASP_WITH_SNOPT)
    target_link_libraries(bala2017_${name} PUBLIC Pagmo_plugins_nonfree::pagmo_plugins_nonfree)
  endif()
  list(APPEND BALA2017_PROBLEM_TARGETS bala2017_${name})
endforeach()
if(BALA2017_CCD_DOUBLE)
  set(_ccd_precision double)
else()
  set(_ccd_precision single)
endif()
message(STATUS "in_grasp: Bala's 2017 gait servers ON (PCL ${PCL_VERSION}, libccd ${_ccd_precision} precision)")

# The ported service shells (cpp/gait2017_*.cpp), one per problem.
add_library(gait2017_relocation STATIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp/gait2017_relocation.cpp)
target_include_directories(gait2017_relocation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp)
target_link_libraries(gait2017_relocation PUBLIC bala2017_relocation_sd)
# In-grasp: one shell source, compiled per server against the problem that server linked.
foreach(pair sd:in_grasp_gait dpt:in_grasp_gait gait_traj:in_grasp_gait_traj)
  string(REPLACE ":" ";" pair ${pair})
  list(GET pair 0 server)
  list(GET pair 1 problem)
  string(TOUPPER ${server} SERVER)
  add_library(gait2017_in_grasp_${server} STATIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp/gait2017_in_grasp.cpp)
  target_include_directories(gait2017_in_grasp_${server} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp)
  target_compile_definitions(gait2017_in_grasp_${server} PRIVATE GAIT2017_IN_GRASP_SERVER=GAIT2017_${SERVER})
  target_link_libraries(gait2017_in_grasp_${server} PUBLIC bala2017_${problem})
endforeach()
