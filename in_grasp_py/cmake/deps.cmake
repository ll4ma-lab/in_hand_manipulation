# Dependencies Ubuntu 22.04 doesn't package (or packages too old), downloaded at pinned versions and built
# into a private prefix in the build directory (IN_GRASP_DEPS_PREFIX) on the first configure; later
# configures reuse it:
#   - IPOPT 3.14.19, against Ubuntu's sequential MUMPS, when the system IPOPT is older than 3.14 (pagmo
#     2.20 and the planner's max_wall_time option need 3.14; Ubuntu 22.04 has 3.11);
#   - pagmo2 2.20.0 with IPOPT, unless an installed pagmo is found;
#   - pagmo_plugins_nonfree (the SNOPT plugin), unless installed or IN_GRASP_WITH_SNOPT_PLUGIN is OFF.
# They are the versions the conda env had. All three are shared libraries; the install step puts them next
# to the extension modules, which find them through $ORIGIN.

set(IN_GRASP_DEPS_PREFIX ${CMAKE_BINARY_DIR}/deps CACHE PATH "Where the bundled dependencies are built")
option(IN_GRASP_WITH_SNOPT_PLUGIN "Build pagmo_plugins_nonfree (SNOPT support) when it isn't installed" ON)
list(PREPEND CMAKE_PREFIX_PATH ${IN_GRASP_DEPS_PREFIX})

set(_IG_IPOPT_URL https://github.com/coin-or/Ipopt/archive/refs/tags/releases/3.14.19.tar.gz)
set(_IG_IPOPT_SHA256 b3eb84a23812b53a3325bcd2c599de2b0f5df45a18ed251f9e3c1cd893136287)
set(_IG_PAGMO_URL https://github.com/esa/pagmo2/archive/refs/tags/v2.20.0.tar.gz)
set(_IG_PAGMO_SHA256 8d684e9a3667dcccc844489083906c35aba7610594c5fce0f4eccce9c2264f4d)
# ppnf: v0.27 + 7 (build-system and C++ fixes), as the old scripts/install_ppnf.sh pinned it.
set(_IG_PPNF_URL https://github.com/esa/pagmo_plugins_nonfree/archive/687a4536418ffb66e212f08dbaadeb06934846cf.tar.gz)
set(_IG_PPNF_SHA256 598e21484677598c4b631e07b2987084542182763029a026762c4efce80d07b2)

# _ig_fetch(<name> <url> <sha256> <out_var>): sets <out_var> to the unpacked source directory, or to ""
# when <name> is already built from this URL (its stamp file holds the URL).
function(_ig_fetch name url sha256 out_var)
  set(${out_var} "" PARENT_SCOPE)
  set(stamp ${IN_GRASP_DEPS_PREFIX}/.${name}.stamp)
  if(EXISTS ${stamp})
    file(READ ${stamp} built_url)
    if(built_url STREQUAL url)
      return()
    endif()
  endif()
  set(work ${CMAKE_BINARY_DIR}/_deps/${name})
  file(REMOVE_RECURSE ${work})
  message(STATUS "in_grasp: building ${name} into ${IN_GRASP_DEPS_PREFIX} (first configure only; logs in ${work})")
  file(DOWNLOAD ${url} ${work}/src.tar.gz EXPECTED_HASH SHA256=${sha256} TLS_VERIFY ON STATUS st)
  list(GET st 0 rc)
  if(NOT rc EQUAL 0)
    message(FATAL_ERROR "in_grasp: downloading ${name} failed: ${st}")
  endif()
  file(ARCHIVE_EXTRACT INPUT ${work}/src.tar.gz DESTINATION ${work})
  file(GLOB src_dir LIST_DIRECTORIES true ${work}/*-*)
  set(${out_var} ${src_dir} PARENT_SCOPE)
endfunction()

function(_ig_run name step)
  set(work ${CMAKE_BINARY_DIR}/_deps/${name})
  execute_process(COMMAND ${ARGN} RESULT_VARIABLE rc OUTPUT_FILE ${work}/${step}.log ERROR_FILE ${work}/${step}.log)
  if(NOT rc EQUAL 0)
    message(FATAL_ERROR "in_grasp: ${step} of ${name} failed; see ${work}/${step}.log")
  endif()
endfunction()

function(_ig_done name url)
  file(WRITE ${IN_GRASP_DEPS_PREFIX}/.${name}.stamp ${url})
endfunction()

cmake_host_system_information(RESULT _ig_ncpu QUERY NUMBER_OF_LOGICAL_CORES)

# _ig_build_cmake_dep(<name> <url> <sha256> [cmake args...]): a CMake project, with this build's
# compiler and search rules (through an initial cache).
function(_ig_build_cmake_dep name url sha256)
  _ig_fetch(${name} ${url} ${sha256} src)
  if(NOT src)
    return()
  endif()
  if(COMMAND _ig_patch_${name})
    cmake_language(CALL _ig_patch_${name} ${src})
  endif()
  set(work ${CMAKE_BINARY_DIR}/_deps/${name})
  file(WRITE ${work}/init.cmake
    "set(CMAKE_BUILD_TYPE Release CACHE STRING \"\")\n"
    "set(CMAKE_INSTALL_PREFIX [[${IN_GRASP_DEPS_PREFIX}]] CACHE PATH \"\")\n"
    "set(CMAKE_INSTALL_LIBDIR lib CACHE PATH \"\")\n"
    "set(CMAKE_INSTALL_RPATH [[$ORIGIN]] CACHE STRING \"\")\n"  # find each other next to the extensions
    "set(CMAKE_PREFIX_PATH [[${IN_GRASP_DEPS_PREFIX}]] CACHE STRING \"\")\n"
    "set(CMAKE_IGNORE_PREFIX_PATH [[${CMAKE_IGNORE_PREFIX_PATH}]] CACHE STRING \"\")\n"
    "set(CMAKE_FIND_USE_PACKAGE_REGISTRY OFF CACHE BOOL \"\")\n"
    "set(CMAKE_CXX_COMPILER [[${CMAKE_CXX_COMPILER}]] CACHE FILEPATH \"\")\n"
    "set(CMAKE_MAKE_PROGRAM [[${CMAKE_MAKE_PROGRAM}]] CACHE FILEPATH \"\")\n")
  _ig_run(${name} configure ${CMAKE_COMMAND} -S ${src} -B ${work}/build -G ${CMAKE_GENERATOR} -C ${work}/init.cmake ${ARGN})
  _ig_run(${name} build ${CMAKE_COMMAND} --build ${work}/build --parallel ${_ig_ncpu})
  _ig_run(${name} install ${CMAKE_COMMAND} --install ${work}/build)
  _ig_done(${name} ${url})
endfunction()

# ppnf links Boost::system, which Boost >= 1.89 no longer has (header-only since 1.69); dropping it
# changes nothing on older Boost. It also calls boost::dll::import_symbol, the name Boost 1.76 gave
# boost::dll::import (same function); Ubuntu 22.04 has Boost 1.74, so use the old name there.
function(_ig_patch_ppnf src_dir)
  file(READ ${src_dir}/CMakeLists.txt txt)
  string(REGEX REPLACE "([ \t(])Boost::system([ \t)])" "\\1\\2" txt "${txt}")
  file(WRITE ${src_dir}/CMakeLists.txt "${txt}")
  find_package(Boost CONFIG REQUIRED)
  if(Boost_VERSION VERSION_LESS 1.76)
    foreach(f src/snopt7.cpp src/worhp.cpp)
      file(READ ${src_dir}/${f} txt)
      string(REPLACE "boost::dll::import_symbol<" "boost::dll::import<" txt "${txt}")
      file(WRITE ${src_dir}/${f} "${txt}")
    endforeach()
  endif()
endfunction()

# IPOPT: use the system's if it is 3.14 or newer.
find_path(_IG_IPOPT_CONFIG_DIR IpoptConfig.h PATH_SUFFIXES coin-or coin NO_CACHE)
set(_ig_ipopt_ok FALSE)
if(_IG_IPOPT_CONFIG_DIR)
  file(STRINGS ${_IG_IPOPT_CONFIG_DIR}/IpoptConfig.h _ig_ipopt_ver REGEX "#define IPOPT_VERSION \"")
  string(REGEX MATCH "[0-9]+\\.[0-9]+(\\.[0-9]+)?" _ig_ipopt_ver "${_ig_ipopt_ver}")
  if(_ig_ipopt_ver VERSION_GREATER_EQUAL 3.14)
    set(_ig_ipopt_ok TRUE)
  endif()
endif()
if(NOT _ig_ipopt_ok)
  # Against Ubuntu's sequential MUMPS (libmumps-seq-dev) and reference LAPACK, like conda-forge's ipopt.
  _ig_fetch(ipopt ${_IG_IPOPT_URL} ${_IG_IPOPT_SHA256} _ig_ipopt_src)
  if(_ig_ipopt_src)
    set(work ${CMAKE_BINARY_DIR}/_deps/ipopt)
    _ig_run(ipopt configure ${CMAKE_COMMAND} -E chdir ${_ig_ipopt_src}
      ./configure --prefix=${IN_GRASP_DEPS_PREFIX} --libdir=${IN_GRASP_DEPS_PREFIX}/lib
        --disable-static --disable-java --without-hsl --without-asl --without-spral
        "--with-mumps-cflags=-I/usr/include/mumps_seq -I/usr/include"
        "--with-mumps-lflags=-ldmumps_seq -lmumps_common_seq -lpord_seq -lmpiseq_seq"
        "--with-lapack-lflags=-llapack -lblas")
    _ig_run(ipopt build make -C ${_ig_ipopt_src} -j${_ig_ncpu})
    _ig_run(ipopt install make -C ${_ig_ipopt_src} install)
    _ig_done(ipopt ${_IG_IPOPT_URL})
  endif()
endif()

find_package(Pagmo QUIET CONFIG)
if(NOT Pagmo_FOUND)
  _ig_build_cmake_dep(pagmo ${_IG_PAGMO_URL} ${_IG_PAGMO_SHA256}
    -DPAGMO_WITH_IPOPT=ON -DPAGMO_WITH_EIGEN3=OFF -DPAGMO_WITH_NLOPT=OFF -DPAGMO_BUILD_TESTS=OFF)
  find_package(Pagmo REQUIRED CONFIG)
endif()

find_package(Boost CONFIG QUIET COMPONENTS filesystem serialization)  # ppnf's targets link these
find_package(pagmo_plugins_nonfree QUIET CONFIG)
if(NOT pagmo_plugins_nonfree_FOUND AND IN_GRASP_WITH_SNOPT_PLUGIN)
  _ig_build_cmake_dep(ppnf ${_IG_PPNF_URL} ${_IG_PPNF_SHA256} -DPPNF_BUILD_TESTS=OFF)
  find_package(pagmo_plugins_nonfree REQUIRED CONFIG)
endif()

# Ship the bundled shared libraries with the extension modules.
if(IN_GRASP_BUILD_PYTHON)
  file(GLOB _ig_dep_libs ${IN_GRASP_DEPS_PREFIX}/lib/libpagmo*.so* ${IN_GRASP_DEPS_PREFIX}/lib/libipopt*.so*)
  if(_ig_dep_libs)
    install(FILES ${_ig_dep_libs} DESTINATION in_grasp)
  endif()
endif()
