cmake_minimum_required(VERSION 3.16)
project(slam LANGUAGES CXX)

# 不指定时 CMAKE_BUILD_TYPE 为空，等价于 -O0，逐像素循环会慢 5 倍以上
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    message(STATUS "CMAKE_BUILD_TYPE not set, defaulting to Release")
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---------------------------------------------------------------------------
# 可执行文件统一输出到 build/ 目录（CMAKE_BINARY_DIR）
# ---------------------------------------------------------------------------
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
foreach(cfg IN ITEMS DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${cfg} ${CMAKE_BINARY_DIR})
endforeach()

# ---------------------------------------------------------------------------
# 依赖
# ---------------------------------------------------------------------------
find_package(OpenCV REQUIRED)
message(STATUS "OpenCV ${OpenCV_VERSION} found at ${OpenCV_DIR}")

find_package(Threads REQUIRED)

# Sophus 内部用的是 <Eigen/Core>，必须把 eigen3 目录本身放进 include path
find_path(EIGEN3_INCLUDE_DIR Eigen/Core PATH_SUFFIXES eigen3)
if(NOT EIGEN3_INCLUDE_DIR)
    message(FATAL_ERROR "Eigen3 not found (expect Eigen/Core under .../eigen3)")
endif()

# Pangolin 各版本导出的 target 名字不统一，逐个兼容
find_package(Pangolin REQUIRED)
if(TARGET Pangolin::pangolin)
    set(PANGOLIN_TARGET Pangolin::pangolin)
elseif(TARGET pangolin)
    set(PANGOLIN_TARGET pangolin)
else()
    set(PANGOLIN_TARGET ${Pangolin_LIBRARIES})
endif()
message(STATUS "Pangolin found at ${Pangolin_DIR}, target = ${PANGOLIN_TARGET}")

# ---------------------------------------------------------------------------
# libserial（串口）：Ubuntu 的 libserial-dev 1.0.0 只提供 pkg-config，
# 没有 libserialConfig.cmake，所以直接用 find_path/find_library 定位
# ---------------------------------------------------------------------------
find_path(LIBSERIAL_INCLUDE_DIR NAMES libserial/SerialStream.h libserial/SerialPort.h)
find_library(LIBSERIAL_LIBRARY NAMES serial libserial)
if(NOT LIBSERIAL_INCLUDE_DIR OR NOT LIBSERIAL_LIBRARY)
    message(FATAL_ERROR "libserial not found -> sudo apt install libserial-dev")
endif()
message(STATUS "libserial: ${LIBSERIAL_LIBRARY}")

# ---------------------------------------------------------------------------
# 核心库：src/ 下除 main.cpp 之外全部编成静态库
# ---------------------------------------------------------------------------
file(GLOB SLAM_CORE_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/src/*.cpp)
# main.cpp 自带 main 函数，单独编成可执行文件，不放进静态库
list(REMOVE_ITEM SLAM_CORE_SOURCES ${CMAKE_SOURCE_DIR}/src/main.cpp)

add_library(slam_core STATIC ${SLAM_CORE_SOURCES})

target_include_directories(slam_core PUBLIC
    ${CMAKE_SOURCE_DIR}          # 支持 #include "include/xxx.hpp"
    ${CMAKE_SOURCE_DIR}/include  # 支持 #include "xxx.hpp"
    ${EIGEN3_INCLUDE_DIR}        # Sophus 需要 Eigen/Core
    ${LIBSERIAL_INCLUDE_DIR}     # libserial/SerialStream.h
)

if(Pangolin_INCLUDE_DIRS)
    target_include_directories(slam_core PUBLIC ${Pangolin_INCLUDE_DIRS})
endif()

target_link_libraries(slam_core PUBLIC
    ${OpenCV_LIBS}
    Threads::Threads
    ${PANGOLIN_TARGET}
    ${LIBSERIAL_LIBRARY}         # src/serial_comm.cpp 需要
)

# ---------------------------------------------------------------------------
# 工具程序：tool/ 下每个 .cpp 生成一个同名可执行文件
# ---------------------------------------------------------------------------
file(GLOB TOOL_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/tool/*.cpp)
if(NOT TOOL_SOURCES)
    message(WARNING "tool/ 目录下没有找到 .cpp 源文件")
endif()

foreach(src ${TOOL_SOURCES})
    get_filename_component(target_name ${src} NAME_WE)
    add_executable(${target_name} ${src})
    target_link_libraries(${target_name} PRIVATE slam_core)
endforeach()

# ---------------------------------------------------------------------------
# 主程序
# ---------------------------------------------------------------------------
if(EXISTS ${CMAKE_SOURCE_DIR}/src/main.cpp)
    add_executable(slam_main ${CMAKE_SOURCE_DIR}/src/main.cpp)
    target_link_libraries(slam_main PRIVATE slam_core)
endif()
