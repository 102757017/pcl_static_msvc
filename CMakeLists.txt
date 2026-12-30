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
    # 消费方必须与 vcpkg 静态 PCL 的 Eigen 对齐配置保持一致：
    # 自定义 triplet 已统一注入 /arch:AVX2，PCL 1.15.0 的 pcl_config.h 里
    # PCL_USES_EIGEN_HANDMADE_ALIGNED_MALLOC=1（Eigen 32 字节对齐 +
    # handmade_aligned_malloc）。这里同步 /arch:AVX2，否则 pcl/memory.h
    # 会因跨库边界对齐分配器不匹配而报 C1189。
    # 注意：产物要求目标 CPU 支持 AVX2。
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /EHsc /W3 /arch:AVX2")
    # 落盘实际生效的编译选项，供 CI Verify 步骤核对 AVX2 ABI 一致性
    file(WRITE "${CMAKE_BINARY_DIR}/pcl_bridge_cxx_flags.txt" "${CMAKE_CXX_FLAGS}")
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
