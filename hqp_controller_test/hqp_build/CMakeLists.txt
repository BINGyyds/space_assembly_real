cmake_minimum_required(VERSION 3.14)
project(hqp_fast_solver LANGUAGES CXX)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)
option(HQP_FETCH_DEPENDENCIES "Download missing dependencies with FetchContent" ON)

# Eigen
find_package(Eigen3 QUIET)
if(NOT TARGET Eigen3::Eigen)
    if(NOT HQP_FETCH_DEPENDENCIES)
        message(FATAL_ERROR "Eigen3 not found. Enable HQP_FETCH_DEPENDENCIES to download automatically.")
    endif()

    message(STATUS "Eigen3 not found locally. Fetching via FetchContent.")
    FetchContent_Declare(
        eigen3
        GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
        GIT_TAG 3.4.0
        GIT_SHALLOW TRUE
    )
    set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
    set(EIGEN_BUILD_TESTING OFF CACHE BOOL "" FORCE)
    set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(eigen3)
endif()

# pybind11
find_package(pybind11 QUIET)
if(NOT TARGET pybind11::module)
    if(NOT HQP_FETCH_DEPENDENCIES)
        message(FATAL_ERROR "pybind11 not found. Enable HQP_FETCH_DEPENDENCIES to download automatically.")
    endif()

    message(STATUS "pybind11 not found locally. Fetching via FetchContent.")
    FetchContent_Declare(
        pybind11
        GIT_REPOSITORY https://github.com/pybind/pybind11.git
        GIT_TAG v2.11.1
        GIT_SHALLOW TRUE
    )
    set(PYBIND11_TEST OFF CACHE BOOL "" FORCE)
    set(PYBIND11_INSTALL OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(pybind11)
endif()

# proxsuite
find_package(proxsuite QUIET)
if(NOT TARGET proxsuite::proxsuite)
    if(NOT HQP_FETCH_DEPENDENCIES)
        message(FATAL_ERROR "proxsuite not found. Enable HQP_FETCH_DEPENDENCIES to download automatically.")
    endif()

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
    # Avoid SIMDe dependency in environments without it; can enable if available.
    set(BUILD_WITH_VECTORIZATION_SUPPORT OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(proxsuite)
endif()

# Provide an alias when building proxsuite from FetchContent (it exports 'proxsuite' target)
if(TARGET proxsuite AND NOT TARGET proxsuite::proxsuite)
    add_library(proxsuite::proxsuite ALIAS proxsuite)
endif()

# 查找库
set(SOURCES
    hqp_solver.cpp
    main.cpp
    pybind_wrapper.cpp
)

# 创建可执行文件
add_executable(hqp_test main.cpp hqp_solver.cpp)
target_link_libraries(hqp_test
    proxsuite::proxsuite
    Eigen3::Eigen
)

add_executable(osqp_demo osqp_demo.cpp)
target_link_libraries(osqp_demo
    proxsuite::proxsuite
    Eigen3::Eigen
)

pybind11_add_module(hqp_fast_solver hqp_solver.cpp pybind_wrapper.cpp)

target_link_libraries(hqp_fast_solver PRIVATE 
    proxsuite::proxsuite
    Eigen3::Eigen
)

if(PYBIND11_STUBGEN_EXECUTABLE)
    add_custom_command(
        TARGET hqp_fast_solver POST_BUILD
        COMMAND ${PYBIND11_STUBGEN_EXECUTABLE} -m hqp_fast_solver -o ${CMAKE_CURRENT_BINARY_DIR}
        COMMENT "Generating pybind11 stubs for hqp_fast_solver"
        VERBATIM
    )
    message(STATUS "pybind11-stubgen found, will generate .pyi file.")
else()
    message(WARNING "pybind11-stubgen not found. .pyi file will not be generated. Run 'pip install pybind11-stubgen'")
endif()

# Copy built Python module into a target directory (default: ../controller)
set(HQP_PY_COPY_DIR "${CMAKE_SOURCE_DIR}/../controller" CACHE PATH "Directory to copy hqp_fast_solver after build")
add_custom_command(
    TARGET hqp_fast_solver POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${HQP_PY_COPY_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:hqp_fast_solver>" "${HQP_PY_COPY_DIR}"
    COMMENT "Copying hqp_fast_solver to ${HQP_PY_COPY_DIR}"
)





# 链接库
# if(osqp_FOUND)
#     target_link_libraries(${PROJECT_NAME} osqp)
#     message(STATUS "找到osqp库")
# else()
#     # 手动链接
#     target_link_libraries(${PROJECT_NAME} osqp qdldl m)
#     message(STATUS "手动链接库")
# endif()
