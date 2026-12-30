# 覆盖 vcpkg 内置 x64-windows-static triplet：
# MSVC 的 OpenMP 运行时只有动态版 vcomp140.dll（属 VC++ 再发行包），
# 与 /MT 静态 CRT、单文件自包含 DLL 的目标冲突。
# 通过 triplet 注入 -DWITH_OPENMP=OFF，让 PCL 静态库不产生 _omp_* 外部引用。
set(VCPKG_TARGET_ARCHITECTURE x64)
set(VCPKG_CRT_LINKAGE static)
set(VCPKG_LIBRARY_LINKAGE static)
set(VCPKG_CMAKE_CONFIGURE_OPTIONS "-DWITH_OPENMP=OFF")
