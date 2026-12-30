# pcl_static_msvc — pcl_bridge.dll CI 构建仓库

为 [Robot Vision++](https://gitee.com/sunny_ho/robot_vision)（gitee）的 97 号「点云滤波」
工具构建自包含的原生桥接库 `pcl_bridge.dll`（ADR 0111，工单 `.scratch/point-cloud-filter/`）。

本仓库只承担**构建**职责：源码与 gitee 侧 `libs/pcl-bridge/` 保持一致，
GitHub Actions（`build.yml`）在 Windows runner 上用 vcpkg 的静态 PCL
（`x64-windows-static`，/MT 静态 CRT）编译出单文件 DLL，
经 `dumpbin` 依赖检查（只许系统 DLL）后上传为 artifact，
由维护者取回发 Release 并推回 gitee 的 C# 工程。

## 产物验收标准（工作流自动执行）

- `dumpbin /dependents` 的 import 表**不含** `pcl_*` / `boost_*` / `flann` /
  `VCOMP` / `VCRUNTIME` / `MSVCP` / `CONCRT`（全部静态链接进 DLL）；
- `dumpbin /exports` 包含全部 15 个 `pb_*` C ABI 导出；
- Windows 上直接运行语义探针（`PROBE_ALL_OK`）与大数据量并行校验（`PARALLEL_CHECK_OK`）；
- 版本与库清单记录在 artifact 的 `versions.txt`。

## 自包含与并行策略

MSVC 的 OpenMP 运行时只有动态 `vcomp140.dll`，与 `/MT` 单文件自包含目标冲突。
因此通过 `triplets/x64-windows-static.cmake` 给 vcpkg 注入 `-DWITH_OPENMP=OFF`
重新编译 PCL，并在 CMake 侧移除 `OpenMP::OpenMP_CXX`；并行改由 `pcl_bridge.cpp`
用 C++17 `std::thread` 按块执行，覆盖半径滤波、统计滤波与批量 KD-Tree 查询，
只依赖 `KERNEL32.dll`。

同一 triplet 还为 C/CXX 统一注入 `/arch:AVX2`，`CMakeLists.txt` 同步开启，
使 PCL 1.15.0 的 `pcl_config.h` 生成
`PCL_USES_EIGEN_HANDMADE_ALIGNED_MALLOC=1`（Eigen 32 字节对齐），与消费方 ABI
一致；**产物要求目标 CPU 支持 AVX2**。CI 的 `Verify` 步骤会校验该一致性。

Actions 使用 vcpkg 已安装树 + 二进制包两层快照缓存，
仅 `vcpkg.json` / `triplets/**` 变化时才触发依赖重编。

## 文件说明

| 文件 | 说明 |
|---|---|
| `pcl_bridge.h` | 纯 C ABI 头文件（`PCL_BRIDGE_ABI_VERSION = 1`，与 gitee 侧托管声明同步） |
| `pcl_bridge.cpp` | 实现：指针视图、原生复用池、两段式滤波、KD-Tree 批量最近邻 |
| `probe/pcl_bridge_probe.cpp` | 语义探针（Linux 已实测 `PROBE_ALL_OK`，Windows 可选编译） |
| `CMakeLists.txt` | 静态运行时 + 只链所需 PCL 组件 + 移除 OpenMP 链接项 |
| `vcpkg.json` | manifest（builtin-baseline 固定 vcpkg 2025.06.13；PCL 解析为 1.15.x） |
| `triplets/x64-windows-static.cmake` | 自定义 triplet：静态 CRT + `/arch:AVX2` + `-DWITH_OPENMP=OFF` |
| `tests/parallel_check.cpp` | Windows CI 大数据量并行语义校验（暴力参考比对） |
| `.github/workflows/build.yml` | CI：快照恢复 → 安装静态 PCL → CMake 构建 → 语义校验 → dumpbin 验证 → artifact |

## 本地复跑（可选）

```powershell
.\vcpkg\vcpkg.exe install --triplet x64-windows-static `
  --overlay-triplets=.\triplets --x-manifest-root=. --x-install-root=.\vcpkg_installed
cmake -S . -B build -A x64 `
  -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake `
  -DVCPKG_TARGET_TRIPLET=x64-windows-static `
  -DVCPKG_MANIFEST_MODE=OFF `
  -DVCPKG_INSTALLED_DIR=<vcpkg_installed>
cmake --build build --config Release
```

依赖检查与导出检查命令见 `build.yml` 的 Verify 步骤。
