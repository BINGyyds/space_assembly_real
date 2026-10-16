cmake_minimum_required(VERSION 3.16)
project(paper_registration_benchmark LANGUAGES CXX)
find_package(catkin REQUIRED COMPONENTS roscpp franka_msgs geometry_msgs xmlrpcpp)
find_package(Eigen3 REQUIRED)
find_package(ZLIB REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)
set(SOURCE_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/benchmark_source/src)
add_executable(benchmark_registration benchmark_registration.cpp
  ${SOURCE_ROOT}/space_assembly_estimation/src/npz_reader.cpp
  ${SOURCE_ROOT}/space_assembly_estimation/src/contact_field_model.cpp
  ${SOURCE_ROOT}/space_assembly_estimation/src/contact_field_registration.cpp
  ${SOURCE_ROOT}/space_assembly_estimation/src/symmetric_cmr.cpp
  ${SOURCE_ROOT}/space_assembly_common/src/geometry.cpp)
target_compile_features(benchmark_registration PRIVATE cxx_std_17)
target_compile_options(benchmark_registration PRIVATE -Wall -Wextra -Wpedantic -fPIC)
target_include_directories(benchmark_registration PRIVATE
  ${SOURCE_ROOT}/space_assembly_estimation/include
  ${SOURCE_ROOT}/space_assembly_common/include
  ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS} ${JSONCPP_INCLUDE_DIRS})
target_link_libraries(benchmark_registration PRIVATE ${catkin_LIBRARIES} ZLIB::ZLIB ${JSONCPP_LIBRARIES})
