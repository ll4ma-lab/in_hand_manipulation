cmake_minimum_required(VERSION 3.24)  # CMAKE_IGNORE_PREFIX_PATH, file(ARCHIVE_EXTRACT)
project(in_grasp LANGUAGES C CXX)  # C: libccd (bala2017) and MPI::MPI_C for Ubuntu's VTK

# ROS-free build of the relaxed-rigidity in-grasp planner (MIGRATION.md §3, M2) and its
# Python extension modules (M3). The method sources are compiled unmodified from
# ../in_grasp_manipulation.

set(CMAKE_CXX_STANDARD 17)  # pagmo >= 2.11 needs C++17; the originals were C++11
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
# Every variant defines the same classes; hidden symbols keep each extension module self-contained.
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The C++ libraries come from the system (apt; see README.md). Never mix in an active conda env or a
# ROS install (/opt/ros/<distro> ships its own octomap, urdfdom and KDL), and ignore CMake's package
# registry. Point CMAKE_PREFIX_PATH at other installs on purpose if needed.
if(DEFINED ENV{CONDA_PREFIX})
  list(APPEND CMAKE_IGNORE_PREFIX_PATH $ENV{CONDA_PREFIX})
endif()
file(GLOB _ig_ros_prefixes LIST_DIRECTORIES true /opt/ros/*)
list(APPEND CMAKE_IGNORE_PREFIX_PATH ${_ig_ros_prefixes})
set(CMAKE_FIND_USE_PACKAGE_REGISTRY OFF)

set(IHM_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../in_grasp_manipulation)
set(IHM_METHODS_DIR ${IHM_ROOT}/src/problems)
if(NOT EXISTS ${IHM_METHODS_DIR}/in_grasp_rr_const.cpp)
  message(FATAL_ERROR "Method sources not found under ${IHM_METHODS_DIR}; build from the in_hand_manipulation checkout")
endif()

option(IN_GRASP_BUILD_TOOLS "Build the C++ smoke test executable" ON)
option(IN_GRASP_BUILD_PYTHON "Build the pybind11 extension modules in_grasp._<variant>" ON)

# pagmo2 and the SNOPT plugin (pagmo_plugins_nonfree): not in apt, built here on the first configure.
include(cmake/deps.cmake)
# The extension modules find the bundled libpagmo / libpagmo_plugins_nonfree next to themselves.
set(CMAKE_INSTALL_RPATH "$ORIGIN")
set(CMAKE_BUILD_RPATH ${IN_GRASP_DEPS_PREFIX}/lib)

find_package(orocos_kdl REQUIRED)
find_package(urdfdom REQUIRED)
find_package(console_bridge REQUIRED)  # urdfdom's logger
# IPOPT's MUMPS uses OpenMP; planner.cpp limits its threads. Only the runtime is linked: -fopenmp
# would also switch on Eigen's own OpenMP paths in the method sources.
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(Eigen3 REQUIRED)
find_package(Boost CONFIG REQUIRED)  # BoostConfig.cmake (CMake removed FindBoost, CMP0167)

# Finger gaiting (M8): Bala's FCL + octomap collision layer. Without FCL the gait module is skipped.
find_package(fcl CONFIG QUIET)
find_package(octomap CONFIG QUIET)

# SNOPT goes through pagmo_plugins_nonfree (cmake/deps.cmake), which loads libsnopt7_c at runtime.
# Without the plugin (-DIN_GRASP_WITH_SNOPT_PLUGIN=OFF) the planner still builds, with IPOPT only.
if(pagmo_plugins_nonfree_FOUND)
  message(STATUS "in_grasp: SNOPT support ON (pagmo_plugins_nonfree ${pagmo_plugins_nonfree_VERSION})")
else()
  message(STATUS "in_grasp: SNOPT support OFF (pagmo_plugins_nonfree not built)")
endif()

# Vendored, ROS-stripped ll4ma pieces (see cpp/third_party/ll4ma/README.md).
set(LL4MA_DIR ${CMAKE_CURRENT_SOURCE_DIR}/cpp/third_party/ll4ma)
add_library(ll4ma_vendored STATIC
  ${LL4MA_DIR}/src/robot_kdl.cpp
  ${LL4MA_DIR}/src/kdl_parser.cpp
  ${LL4MA_DIR}/src/opt_problem_base.cpp
)
target_include_directories(ll4ma_vendored PUBLIC ${LL4MA_DIR}/include)
target_compile_definitions(ll4ma_vendored PUBLIC LL4MA_COLLISION_MODEL=false)
target_link_libraries(ll4ma_vendored PUBLIC
  Pagmo::pagmo
  ${orocos_kdl_LIBRARIES}
  urdfdom::urdfdom_model
  console_bridge::console_bridge
  Eigen3::Eigen
  Boost::headers
)
target_include_directories(ll4ma_vendored PUBLIC ${orocos_kdl_INCLUDE_DIRS})

if(fcl_FOUND AND octomap_FOUND)
  # Vendored ll4ma_collision_wrapper FCL checker + in_hand_collision_lib handEnv (see third_party README).
  add_library(ll4ma_collision STATIC
    ${LL4MA_DIR}/src/collision_checker.cpp
    ${LL4MA_DIR}/src/binvox_octree.cpp
    ${LL4MA_DIR}/src/hand_env.cpp
  )
  target_link_libraries(ll4ma_collision PUBLIC ll4ma_vendored fcl ${OCTOMAP_LIBRARIES})
  target_include_directories(ll4ma_collision PUBLIC ${OCTOMAP_INCLUDE_DIRS})
  message(STATUS "in_grasp: finger gaiting ON (fcl ${fcl_VERSION}, octomap ${octomap_VERSION})")

  # Bala's 2018 finger relocation problem (vendored, unmodified) + the ported service shell. It defines
  # its own opt_problems::optProblem, so it lives in its own module (in_grasp._finger_gait).
  add_library(finger_relocation STATIC
    ${LL4MA_DIR}/src/finger_gait.cpp
    ${LL4MA_DIR}/src/point_jacobian.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/cpp/finger_relocation.cpp
  )
  target_include_directories(finger_relocation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp)
  target_compile_definitions(finger_relocation PUBLIC SPARSE_GRADIENT=true)  # as his fg_server.cpp
  target_link_libraries(finger_relocation PUBLIC ll4ma_collision PRIVATE ${OpenMP_CXX_LIBRARIES})
  target_include_directories(finger_relocation PRIVATE ${OpenMP_CXX_INCLUDE_DIRS})
  if(pagmo_plugins_nonfree_FOUND)
    target_compile_definitions(finger_relocation PUBLIC IN_GRASP_WITH_SNOPT)
    target_link_libraries(finger_relocation PUBLIC Pagmo_plugins_nonfree::pagmo_plugins_nonfree)
  endif()
else()
  message(STATUS "in_grasp: finger gaiting OFF (fcl/octomap not found)")
endif()

# Bala's 2017 gait servers (M9 P2): his PCL + libccd collision checker and gait problems.
# Ubuntu's PCL pulls in VTK, whose exported targets link MPI::MPI_C without looking MPI up.
find_package(MPI QUIET COMPONENTS C)
find_package(PCL 1.10 QUIET COMPONENTS common io kdtree filters)
if(PCL_FOUND)
  include(cpp/third_party/bala2017/bala2017.cmake)
else()
  message(STATUS "in_grasp: Bala's 2017 gait servers OFF (PCL not found)")
endif()

# add_variant(<name> <method source>): the planner shell + one method, as a static library
# in_grasp_<name>. Every method defines opt_problems::optProblem, so variants never share a binary:
# each gets its own extension module in_grasp._<name>.
function(add_variant name method_src)
  set(target in_grasp_${name})
  add_library(${target} STATIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp/planner.cpp ${IHM_METHODS_DIR}/${method_src})
  target_include_directories(${target} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/cpp ${IHM_ROOT}/include)
  # The originals define SPARSE_GRADIENT on line 1 of each translation unit.
  target_compile_definitions(${target} PUBLIC SPARSE_GRADIENT=true PRIVATE IN_GRASP_VARIANT="${name}")
  target_link_libraries(${target} PUBLIC ll4ma_vendored)
  target_link_libraries(${target} PRIVATE ${OpenMP_CXX_LIBRARIES})
  target_include_directories(${target} PRIVATE ${OpenMP_CXX_INCLUDE_DIRS})
  if(pagmo_plugins_nonfree_FOUND)
    target_compile_definitions(${target} PUBLIC IN_GRASP_WITH_SNOPT)
    target_link_libraries(${target} PUBLIC Pagmo_plugins_nonfree::pagmo_plugins_nonfree)
  endif()
endfunction()

set(IN_GRASP_VARIANTS rr_const rr_cost ik_rigid point_contact)
add_variant(rr_const in_grasp_rr_const.cpp)                    # live method (in_grasp_server's default)
add_variant(rr_cost methods/in_grasp_rr_cost.cpp)              # used for the benchmark
add_variant(ik_rigid methods/in_grasp_ik_rigid.cpp)            # benchmark baseline "ik-rigid"
add_variant(point_contact methods/in_grasp_point_contact.cpp)  # benchmark baseline "point-contact"

if(IN_GRASP_BUILD_PYTHON)
  find_package(Python 3.10 REQUIRED COMPONENTS Interpreter Development.Module)
  find_package(pybind11 CONFIG REQUIRED)
  foreach(v IN LISTS IN_GRASP_VARIANTS)
    pybind11_add_module(_${v} MODULE cpp/bindings.cpp)
    target_link_libraries(_${v} PRIVATE in_grasp_${v})
    target_compile_definitions(_${v} PRIVATE IN_GRASP_MODULE=_${v})
    install(TARGETS _${v} LIBRARY DESTINATION in_grasp)
  endforeach()
  if(TARGET gait2017_relocation)
    pybind11_add_module(_gait2017_relocation MODULE cpp/gait2017_relocation_bindings.cpp)
    target_link_libraries(_gait2017_relocation PRIVATE gait2017_relocation)
    install(TARGETS _gait2017_relocation LIBRARY DESTINATION in_grasp)
    foreach(server sd dpt gait_traj)
      pybind11_add_module(_gait2017_in_grasp_${server} MODULE cpp/gait2017_in_grasp_bindings.cpp)
      target_link_libraries(_gait2017_in_grasp_${server} PRIVATE gait2017_in_grasp_${server})
      target_compile_definitions(_gait2017_in_grasp_${server} PRIVATE GAIT2017_MODULE=_gait2017_in_grasp_${server})
      install(TARGETS _gait2017_in_grasp_${server} LIBRARY DESTINATION in_grasp)
    endforeach()
  endif()
  if(TARGET ll4ma_collision)
    pybind11_add_module(_finger_gait MODULE cpp/finger_gait_bindings.cpp)
    target_link_libraries(_finger_gait PRIVATE finger_relocation)
    install(TARGETS _finger_gait LIBRARY DESTINATION in_grasp)
  endif()
endif()

if(IN_GRASP_BUILD_TOOLS)
  enable_testing()
  foreach(v IN LISTS IN_GRASP_VARIANTS)
    add_executable(in_grasp_smoke_${v} cpp/smoke_main.cpp)
    target_link_libraries(in_grasp_smoke_${v} PRIVATE in_grasp_${v})
    target_compile_definitions(in_grasp_smoke_${v} PRIVATE
      IN_GRASP_DEFAULT_URDF="${IHM_ROOT}/urdf/allegro.urdf")
    add_test(NAME smoke_${v} COMMAND in_grasp_smoke_${v})
    # With the SNOPT plugin and IN_GRASP_SNOPT_LIB set at configure time, also smoke-test SNOPT.
    if(pagmo_plugins_nonfree_FOUND AND DEFINED ENV{IN_GRASP_SNOPT_LIB})
      add_test(NAME smoke_snopt_${v}
        COMMAND in_grasp_smoke_${v} ${IHM_ROOT}/urdf/allegro.urdf snopt $ENV{IN_GRASP_SNOPT_LIB})
    endif()
  endforeach()
  # M2 acceptance: no ROS header anywhere in the include closure (reads Ninja's dependency log).
  if(CMAKE_GENERATOR MATCHES "Ninja")
    add_test(NAME no_ros_headers COMMAND ${CMAKE_COMMAND}
      -DNINJA=${CMAKE_MAKE_PROGRAM} -DBUILD_DIR=${CMAKE_BINARY_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cpp/tests/check_no_ros_headers.cmake)
  endif()
endif()
