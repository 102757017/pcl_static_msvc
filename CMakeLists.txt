cmake_minimum_required(VERSION 3.15)
project(pcl_bridge LANGUAGES CXX)

# 精简 PCL 桥接库（ADR 0111）：只链接滤波与最近邻搜索所需模块，
# 静态运行时 + 静态依赖，产物为单个自包含 DLL（不依赖 PCL/Boost/FLANN 运行库，
# 也不依赖 VC++ 再发行包）。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT MSVC)
    message(STATUS "Non-MSVC toolchain: building the probe/shared object path (Linux verification).")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2")
endif()

# Windows：静态 CRT（/MT），配合 vcpkg x64-windows-static 的静态 PCL 实现自包含
if(MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded\$<$<CONFIG:Debug>:Debug>")
    # 消费方必须与 vcpkg 静态 PCL 的 Eigen 对齐配置保持一致。
    # vcpkg x64-windows-static 的 PCL 1.15.0 未启用 AVX：pcl_config.h 里
    # PCL_USES_EIGEN_HANDMADE_ALIGNED_MALLOC=0（EIGEN_DEFAULT_ALIGN_BYTES=16，
    # 使用系统 malloc 的 16 字节对齐）。若这里加 /arch:AVX，Eigen 会切到
    # 32 字节对齐与 handmade_aligned_malloc，触发 pcl/memory.h 的 C1189
    # 编译期拒绝（跨库边界的对齐分配器不匹配）。
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /EHsc /W3")
endif()

# 只取所需组件：common（基础点类型）、filters（半径/统计滤波）、kdtree（KdTreeFLANN）；
# search / sample_consensus / octree 是 PCL filters 的传递依赖，由 find_package 一并解析。
find_package(PCL REQUIRED COMPONENTS common filters kdtree search sample_consensus octree)

# PCLConfig 会把 MSVC 的 OpenMP::OpenMP_CXX 作为 filters 的可选依赖加进 PCL_LIBRARIES，
# 即使 PCL 静态库已按 -DWITH_OPENMP=OFF 编译。MSVC 的 OpenMP 运行时只有动态
# vcomp140.dll，链接它会破坏 /MT 自包含目标，因此显式移除。
list(REMOVE_ITEM PCL_LIBRARIES OpenMP::OpenMP_CXX)

add_library(pcl_bridge SHARED pcl_bridge.cpp)
target_compile_definitions(pcl_bridge PRIVATE PCL_BRIDGE_BUILDING)
target_include_directories(pcl_bridge PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(pcl_bridge PRIVATE ${PCL_LIBRARIES})
target_include_directories(pcl_bridge SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})

# Linux 验证路径：语义探针（PROBE_ALL_OK），与 Windows DLL 共用同一份实现
option(PCL_BRIDGE_BUILD_PROBE "Build the semantic probe executable" OFF)
if(PCL_BRIDGE_BUILD_PROBE)
    add_executable(pcl_bridge_probe probe/pcl_bridge_probe.cpp)
    target_link_libraries(pcl_bridge_probe PRIVATE pcl_bridge)
endif()
