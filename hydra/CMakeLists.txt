cmake_minimum_required(VERSION 3.22.1)
project(hydra VERSION 2.0.0)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  # from: https://www.kitware.com/cmake-and-the-default-build-type/
  message(STATUS "Setting build type to 'Release' as none was specified.")
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the type of build." FORCE)
endif()

option(BUILD_SHARED_LIBS "Build shared libs" ON)
option(CMAKE_INTERPROCEDURAL_OPTIMIZATION "Enable interprocedural optimization" ON)
option(HYDRA_ENABLE_GNN "Build GNN interface" OFF)
option(HYDRA_ENABLE_PYTHON "Build Hydra python bindings" OFF)
set(HYDRA_ENABLE_TEASER "AUTO" CACHE STRING "Build TEASER registration (AUTO, ON, OFF)")
set_property(CACHE HYDRA_ENABLE_TEASER PROPERTY STRINGS AUTO ON OFF)

# Colcon evaluates the manifest before invoking CMake.
if(DEFINED ENV{HYDRA_ENABLE_TEASER})
  set(HYDRA_ENABLE_TEASER "$ENV{HYDRA_ENABLE_TEASER}")
endif()

if(NOT HYDRA_ENABLE_TEASER MATCHES "^(AUTO|ON|OFF)$")
  message(FATAL_ERROR "HYDRA_ENABLE_TEASER must be AUTO, ON, or OFF")
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

find_package(Boost REQUIRED)
find_package(config_utilities REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)
find_package(spdlog 1.12 REQUIRED)
find_package(kimera_pgmo REQUIRED)
find_package(nanoflann REQUIRED)
find_package(spatial_hash REQUIRED)
find_package(spark_dsg REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d)
# we turn off PCL precompile internally to get around having vtk linked. Note: kdtree is
# REQUIRED to make sure we link against FLANN (used by euclidean extraction)
find_package(PCL REQUIRED COMPONENTS common kdtree)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBZIP REQUIRED IMPORTED_TARGET libzip)

set(HYDRA_USE_TEASER OFF)
if(HYDRA_ENABLE_TEASER STREQUAL "ON")
  find_package(teaserpp REQUIRED CONFIG)
elseif(HYDRA_ENABLE_TEASER STREQUAL "AUTO")
  find_package(teaserpp QUIET CONFIG)
endif()

if(NOT HYDRA_ENABLE_TEASER STREQUAL "OFF" AND TARGET teaserpp::teaser_registration)
  set(HYDRA_USE_TEASER ON)
elseif(HYDRA_ENABLE_TEASER STREQUAL "ON")
  message(FATAL_ERROR "teaserpp does not provide teaserpp::teaser_registration")
endif()

message(STATUS "Hydra TEASER registration: ${HYDRA_USE_TEASER} (${HYDRA_ENABLE_TEASER})")

include(HydraBuildConfig)
include(HydraSourceDependencies)

add_library(${PROJECT_NAME})
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(
  ${PROJECT_NAME}
  PUBLIC $<INSTALL_INTERFACE:include>
         $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> ${OpenCV_INCLUDE_DIRS}
  PRIVATE ${CMAKE_CURRENT_BINARY_DIR} ${PCL_INCLUDE_DIRS}
)
target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC config_utilities::config_utilities
         Eigen3::Eigen
         spdlog::spdlog
         gtsam
         kimera_pgmo::kimera_pgmo
         spark_dsg::spark_dsg
         spatial_hash::spatial_hash
         ${OpenCV_LIBRARIES}
  PRIVATE $<BUILD_INTERFACE:Boost::headers>
          nanoflann::nanoflann ${PCL_LIBRARIES} PkgConfig::LIBZIP
)
if(HYDRA_USE_TEASER)
  target_link_libraries(${PROJECT_NAME} PRIVATE teaserpp::teaser_registration)
endif()

set_property(TARGET ${PROJECT_NAME} PROPERTY POSITION_INDEPENDENT_CODE ON)
add_library(hydra::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

add_subdirectory(src)
if(HYDRA_ENABLE_GNN)
  add_subdirectory(src/gnn)
  target_link_libraries(${PROJECT_NAME} PRIVATE ort::ort)
endif()

include(GNUInstallDirs)
add_subdirectory(tools)

if(HYDRA_ENABLE_PYTHON)
  add_subdirectory(python)
endif()

include(CTest)
if(BUILD_TESTING)
  enable_testing()
  add_subdirectory(tests)
endif()

install(
  TARGETS ${PROJECT_NAME}
  EXPORT hydra-targets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT hydra-targets FILE hydraTargets.cmake NAMESPACE hydra::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/hydra
)

include(CMakePackageConfigHelpers)
configure_package_config_file(
  ${CMAKE_CURRENT_LIST_DIR}/cmake/hydraConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/hydraConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/hydra
)
write_basic_package_version_file(
  hydraConfigVersion.cmake VERSION ${PACKAGE_VERSION} COMPATIBILITY AnyNewerVersion
)
install(
  FILES ${CMAKE_CURRENT_BINARY_DIR}/hydraConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/hydraConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/hydra
)

find_package(ament_cmake_core QUIET)
if (${ament_cmake_core_FOUND})
  # NOTE(nathan) this will actually likely change once we drop ros1 support, but
  # for now this is a good proxy if we are in ros2 and need to install the config files
  # versus in ros1 (where installing them breaks things)
  install(DIRECTORY config DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})
  ament_package()
endif()
