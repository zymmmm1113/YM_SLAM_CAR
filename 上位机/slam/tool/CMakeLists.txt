cmake_minimum_required(VERSION 3.16)
project(slam_tools LANGUAGES CXX)

# 不指定时 CMAKE_BUILD_TYPE 为空，等价于 -O0，逐像素循环会慢 5 倍以上
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    message(STATUS "CMAKE_BUILD_TYPE not set, defaulting to Release")
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(SLAM_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

# 可执行文件统一输出到 tool/bin/exe
get_filename_component(SLAM_BIN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/bin/exe ABSOLUTE)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${SLAM_BIN_DIR})
foreach(cfg IN ITEMS DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${cfg} ${SLAM_BIN_DIR})
endforeach()

find_package(OpenCV REQUIRED)
message(STATUS "OpenCV ${OpenCV_VERSION} found at ${OpenCV_DIR}")

find_package(Threads REQUIRED)

# Sophus 内部用的是 <Eigen/Core>，必须把 eigen3 目录本身放进 include path
find_path(EIGEN3_INCLUDE_DIR Eigen/Core PATH_SUFFIXES eigen3)
if(NOT EIGEN3_INCLUDE_DIR)
    message(FATAL_ERROR "Eigen3 not found (expect Eigen/Core under .../eigen3)")
endif()

# ---------------------------------------------------------------------------
# 核心库：把 ../src 下的实现（Config / Camera / Tool / UD）编成静态库
# ---------------------------------------------------------------------------
file(GLOB SLAM_CORE_SOURCES CONFIGURE_DEPENDS ${SLAM_ROOT}/src/*.cpp)
add_library(slam_core STATIC ${SLAM_CORE_SOURCES})

target_include_directories(slam_core PUBLIC
    ${SLAM_ROOT}             # 支持 #include "include/xxx.hpp"
    ${SLAM_ROOT}/include     # 支持 #include "xxx.hpp"
    ${EIGEN3_INCLUDE_DIR}    # Sophus 需要 Eigen/Core
)

target_link_libraries(slam_core PUBLIC
    ${OpenCV_LIBS}
    Threads::Threads
)

# ---------------------------------------------------------------------------
# 工具程序：tool/ 下每个 .cpp 生成一个同名可执行文件
# ---------------------------------------------------------------------------
file(GLOB TOOL_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
if(NOT TOOL_SOURCES)
    message(WARNING "tool/ 目录下没有找到 .cpp 源文件")
endif()

foreach(src ${TOOL_SOURCES})
    get_filename_component(target_name ${src} NAME_WE)
    add_executable(${target_name} ${src})
    target_link_libraries(${target_name} PRIVATE slam_core)
endforeach()
