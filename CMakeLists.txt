cmake_minimum_required(VERSION 3.13...4.2.3 FATAL_ERROR)
project(ivpico VERSION 0.1.0 LANGUAGES CXX)

# Patch releases keep the ABI (enforced by scripts/abi_check.sh), so an ABI break needs a new
# minor version and with it a new SONAME
set(IVPICO_SOVERSION "${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}")

if(((NOT DEFINED CMAKE_CXX_STANDARD) OR ("${CMAKE_CXX_STANDARD}" STREQUAL "03") OR ("${CMAKE_CXX_STANDARD}" STREQUAL "11") OR ("${CMAKE_CXX_STANDARD}" STREQUAL "14")))
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  message(VERBOSE "Setting CMAKE_CXX_STANDARD to 17 as required by IvPico. If you wish to use a newer standard, set CMAKE_CXX_STANDARD directly")
endif()

set(CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/")

option(BUILD_SHARED_LIBS "Build shared libraries" ON)

include(GNUInstallDirs)
# installed programs find the libraries installed beside them, e.g. in build.sh's build/usr
set(CMAKE_INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")

find_package(Protobuf REQUIRED)
find_package(openocean_messages 0.0.1 REQUIRED COMPONENTS cpp)

# MOOS-IvP's helm libraries (IVP_BUILD_HELM_LIBS_ONLY); libivp-helm-dev installs them in a
# prefix of their own, apart from a full MOOS-IvP
find_package(IVP CONFIG REQUIRED HINTS /usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/ivp-helm)

find_package(GOBY 3.0 COMPONENTS zeromq OPTIONAL_COMPONENTS moos)
if(NOT GOBY_FOUND)
  message(STATUS "Goby3 not found: not building the Goby app")
elseif(GOBY_moos_FOUND)
  # goby_moos links MOOS::MOOS
  find_package(MOOS 10 QUIET)
endif()

# YAML behavior files (.bhv.yml); without it, behaviors come from .bhv files or the helm config
find_package(yaml-cpp QUIET)
option(enable_yaml "Read YAML behavior files (.bhv.yml)" ${yaml-cpp_FOUND})
if(enable_yaml AND NOT yaml-cpp_FOUND)
  message(FATAL_ERROR "enable_yaml is ON but yaml-cpp wasn't found (apt install libyaml-cpp-dev)")
endif()
message(STATUS "YAML behavior files (enable_yaml): ${enable_yaml}")

include(CTest)

add_subdirectory(src)
