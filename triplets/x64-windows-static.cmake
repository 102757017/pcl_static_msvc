# 覆盖 vcpkg 内置 x64-windows-static triplet：
# 1) MSVC 的 OpenMP 运行时只有动态版 vcomp140.dll（属 VC++ 再发行包），
#    与 /MT 静态 CRT、单文件自包含 DLL 的目标冲突。注入 -DWITH_OPENMP=OFF
#    让 PCL 静态库不产生 _omp_* 外部引用。
# 2) 统一 /arch:AVX2：PCL 1.15.0 的 pcl_config.h 会根据 Eigen 对齐宏生成
#    PCL_USES_EIGEN_HANDMADE_ALIGNED_MALLOC；消费方必须与 PCL 静态库使用
#    同一指令集（32 字节 Eigen 对齐），否则 pcl/memory.h 报 C1189。
#    C/CXX 同时设置，保证 PCL 与全部静态依赖按同一 ABI 编译。
set(VCPKG_TARGET_ARCHITECTURE x64)
set(VCPKG_CRT_LINKAGE static)
set(VCPKG_LIBRARY_LINKAGE static)
set(VCPKG_CMAKE_CONFIGURE_OPTIONS "-DWITH_OPENMP=OFF")
set(VCPKG_C_FLAGS "${VCPKG_C_FLAGS} /arch:AVX2")
set(VCPKG_CXX_FLAGS "${VCPKG_CXX_FLAGS} /arch:AVX2")
