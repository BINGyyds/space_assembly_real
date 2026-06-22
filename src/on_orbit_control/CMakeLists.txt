cmake_minimum_required(VERSION 3.0.2)
project(on_orbit_control)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS Debug Release RelWithDebInfo MinSizeRel)
message(STATUS "${PROJECT_NAME}: CMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}")

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  controller_interface
  franka_msgs
  franka_hw
  geometry_msgs
  hardware_interface
  on_orbit_msgs
  pluginlib
  realtime_tools
  roscpp
)

find_package(Eigen3 REQUIRED)
find_package(Franka REQUIRED)
find_package(pinocchio REQUIRED)
option(ON_ORBIT_BUILD_HQP_SOLVER "Build HQP solver shared library" ON)
option(ON_ORBIT_FETCH_DEPENDENCIES "Fetch missing optional dependencies with FetchContent" ON)

if(ON_ORBIT_BUILD_HQP_SOLVER)
  find_package(proxsuite QUIET)
  if(NOT TARGET proxsuite::proxsuite)
    if(NOT ON_ORBIT_FETCH_DEPENDENCIES)
      message(FATAL_ERROR "proxsuite not found. Enable ON_ORBIT_FETCH_DEPENDENCIES to download automatically.")
    endif()

    if(CMAKE_VERSION VERSION_LESS 3.11)
      message(FATAL_ERROR "FetchContent requires CMake >= 3.11 to fetch proxsuite.")
    endif()

    include(FetchContent)
    message(STATUS "proxsuite not found locally. Fetching via FetchContent.")
    FetchContent_Declare(
      proxsuite
      GIT_REPOSITORY https://github.com/Simple-Robotics/proxsuite.git
      GIT_TAG v0.6.6
      GIT_SHALLOW TRUE
    )
    set(PROXSUITE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(PROXSUITE_WITH_CUDA OFF CACHE BOOL "" FORCE)
    set(PROXSUITE_ENABLE_BENCHMARKS OFF CACHE BOOL "" FORCE)
    set(PROXSUITE_PYTHON_EXT OFF CACHE BOOL "" FORCE)
    set(PROXSUITE_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(PROXSUITE_DEV_MODE OFF CACHE BOOL "" FORCE)
    set(BUILD_WITH_VECTORIZATION_SUPPORT OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(proxsuite)
  endif()
endif()

if(TARGET proxsuite AND NOT TARGET proxsuite::proxsuite)
  add_library(proxsuite::proxsuite ALIAS proxsuite)
endif()

set(ON_ORBIT_CONTROL_EXPORTED_LIBS ${PROJECT_NAME}_controllers)
if(ON_ORBIT_BUILD_HQP_SOLVER AND TARGET proxsuite::proxsuite)
  list(APPEND ON_ORBIT_CONTROL_EXPORTED_LIBS ${PROJECT_NAME}_hqp_solver)
elseif(ON_ORBIT_BUILD_HQP_SOLVER)
  message(WARNING "proxsuite not found; ${PROJECT_NAME}_hqp_solver will not be built.")
endif()

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${ON_ORBIT_CONTROL_EXPORTED_LIBS}
  CATKIN_DEPENDS
    controller_interface
    franka_msgs
    franka_hw
    geometry_msgs
    hardware_interface
    on_orbit_msgs
    pluginlib
    realtime_tools
    roscpp
  DEPENDS Franka pinocchio
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}_controllers
  src/lib_class.cpp
  src/base_controller.cpp
  src/pinocchio_comparison_logger.cpp
  src/impedance_controller.cpp
  src/hqp_controller.cpp
)

add_dependencies(${PROJECT_NAME}_controllers ${catkin_EXPORTED_TARGETS})
set_target_properties(${PROJECT_NAME}_controllers PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED YES
  CXX_EXTENSIONS NO
)

target_link_libraries(${PROJECT_NAME}_controllers
  ${catkin_LIBRARIES}
  Franka::Franka
  pinocchio::pinocchio
)

if(ON_ORBIT_BUILD_HQP_SOLVER AND TARGET proxsuite::proxsuite)
  add_library(${PROJECT_NAME}_hqp_solver
    src/hqp_solver.cpp
  )

  add_dependencies(${PROJECT_NAME}_hqp_solver ${catkin_EXPORTED_TARGETS})
  set_target_properties(${PROJECT_NAME}_hqp_solver PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED YES
    CXX_EXTENSIONS NO
  )

  target_link_libraries(${PROJECT_NAME}_hqp_solver
    ${catkin_LIBRARIES}
    Eigen3::Eigen
    proxsuite::proxsuite
  )

  target_link_libraries(${PROJECT_NAME}_controllers
    ${PROJECT_NAME}_hqp_solver
  )
  target_compile_definitions(${PROJECT_NAME}_controllers PRIVATE ON_ORBIT_HAS_HQP_SOLVER=1)
endif()


add_executable(compare_franka_pinocchio
  src/compare_franka_pinocchio.cpp
)

add_dependencies(compare_franka_pinocchio ${catkin_EXPORTED_TARGETS})
set_target_properties(compare_franka_pinocchio PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED YES
  CXX_EXTENSIONS NO
)

target_link_libraries(compare_franka_pinocchio
  ${catkin_LIBRARIES}
  Eigen3::Eigen
  Franka::Franka
  pinocchio::pinocchio
)

install(TARGETS ${ON_ORBIT_CONTROL_EXPORTED_LIBS} compare_franka_pinocchio
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)

install(FILES franka_control_plugins.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
