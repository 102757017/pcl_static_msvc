// pcl_bridge.h — 精简 PCL 原生桥接库（纯 C ABI）
//
// 对外只暴露指针视图与错误码：调用方传 OpenCV Mat.Data 的基址、行列数与行步长，
// 原生层按行读取并在内部完成有效点整理、PCL 滤波、保留索引与批量最近邻查询。
// 每次运行只有常数次入口调用，复制量与点数成线性、与接口调用次数无关。
//
// 有效点判定（与 C# 层 PointCloudData.IsValid 对齐的扩展口径）：
//   坐标 x/y/z 三个分量全部为有限值（非 NaN、非 Inf）才算有效；
//   任一分量非有限的点不进入滤波与打包，也不会出现在保留索引里。
//
// 实测语义（PCL 1.15.0，来源见 README.md「实测结论」）：
//   1. 半径滤波：邻点计数包含点自身（k ≥ 1），保留条件为 k > min_neighbors，
//      即「半径内其他邻点数 ≥ 最少邻点数」；恰好等于半径的距离计入邻域。
//   2. 统计滤波：每点平均距离是到最近 mean_k 个**其他**邻点的欧氏距离均值
//      （PCL 查询 mean_k+1 个再跳过查询点自身）；全局阈值 = 均值 + stddev_mul × 标准差
//      （样本方差，除以 n-1）；平均距离恰好等于阈值时保留（剔除条件是严格大于）。
//
// 线程安全：所有入口内部由同一把互斥锁串行化，可从多线程调用；
// 结果句柄 / 打包缓冲 / KD-Tree 归还内存池之前不得被并发使用。
//
// 部署：自包含 DLL，只依赖系统 DLL（见 README.md 依赖检查结果）；
// 客户端不需要安装 PCL、Boost、FLANN 或 VC++ 再发行包。

#ifndef PCL_BRIDGE_H
#define PCL_BRIDGE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ABI 版本：签名或结构布局变化时 +1。pb_abi_version() 返回值不等于本值时，调用方必须拒绝加载。
// 版本 2（2027-01-01，.scratch/point-cloud-geometry-detect）：新增平面 / 球 / 圆柱 RANSAC 拟合导出。
#define PCL_BRIDGE_ABI_VERSION 2

// 导出标记：构建 DLL 的翻译单元定义 PCL_BRIDGE_BUILDING；Windows 上显式导出，
// 其余平台靠默认可见性（链接时用 -fvisibility=hidden 的工程可自行加 default 属性）。
#if defined(_WIN32) && defined(PCL_BRIDGE_BUILDING)
#define PB_API __declspec(dllexport)
#else
#define PB_API
#endif

// 错误码。所有入口在失败时设置线程本地错误文本（pb_last_error 读取），并返回以下之一。
enum PclBridgeStatus
{
    PB_OK = 0,               // 成功
    PB_ERR_NULL_POINTER = 1, // 入参空指针
    PB_ERR_BAD_VIEW = 2,     // 视图不完整：行列数 ≤ 0、行步长小于列数×步进宽度、法线/颜色步长不匹配
    PB_ERR_BAD_PARAM = 3,    // 参数非法：半径 ≤ 0 或非有限、最少邻点数 < 1、邻域点数 < 2、标准差倍数 ≤ 0 等
    PB_ERR_TOO_LARGE = 4,    // 有效点数超过调用方声明的上限
    PB_ERR_EMPTY = 5,        // 输入视图里没有有效点（全部被 NaN/Inf 排除）
    PB_ERR_INTERNAL = 6      // 原生层内部异常（C++ 异常兜底，详见 pb_last_error 文本）
};

// 输入点云视图：只传指针与形状，不复制数据。
// coords 指向 CV_32FC3 行主序数据（x,y,z 三个 float 一组）；normals/colors 可以为 NULL。
// rows × cols = 总点数（有序 H×W 与无序 N×1 都用同一结构表达）；*_step_bytes 为每行字节数。
// 步长按字节给出：CV_32FC3 最小步长 = cols × 12，CV_8UC3 最小步长 = cols × 3。
typedef struct PclBridgeView
{
    const float* coords;         // 必填：坐标矩阵基址
    const float* normals;        // 可空：法线矩阵基址（无法线时置 NULL）
    const unsigned char* colors; // 可空：颜色矩阵基址（无颜色时置 NULL）
    int64_t rows;
    int64_t cols;
    int64_t coord_step_bytes;
    int64_t normal_step_bytes;   // normals 为 NULL 时填 0
    int64_t color_step_bytes;    // colors 为 NULL 时填 0
} PclBridgeView;

// 输出缓冲视图：滤波写回阶段由调用方按保留数量创建精确大小的矩阵后传入。
// 写回只占用前 retained_count 个点位置，保持原有效点的相对顺序。
typedef struct PclBridgeOutView
{
    float* coords;         // 必填：输出坐标矩阵基址（CV_32FC3，retained × 1）
    float* normals;        // 可空：输入视图带法线时必须提供
    unsigned char* colors; // 可空：输入视图带颜色时必须提供
    int64_t coord_step_bytes;
    int64_t normal_step_bytes; // normals 为 NULL 时填 0
    int64_t color_step_bytes;  // colors 为 NULL 时填 0
} PclBridgeOutView;

// ---- 版本与探测 ----

// 库版本：(ABI << 24) | (主版本 << 16) | (次版本 << 8) | 修订号。
PB_API int32_t pb_version(void);

// 当前 ABI 版本，应等于 PCL_BRIDGE_ABI_VERSION。
PB_API int32_t pb_abi_version(void);

// 可用性探测：加载成功且自检通过返回 1，否则返回 0。
PB_API int32_t pb_is_available(void);

// 读取最近一次失败的错误文本（线程本地，UTF-8）。
// 返回写入的字符数（不含结尾 0）；无失败记录时返回 0。buffer 可为 NULL（只取长度）。
PB_API int32_t pb_last_error(char* buffer, int32_t capacity);

// ---- 两段式滤波 ----
// 第一段：从输入视图整理有效点并执行 PCL 滤波，返回保留索引句柄与保留数量。
//         句柄内部只记录视图指针值与池化索引，不复制点数据——在 pb_result_release
//         之前，输入矩阵的内存必须保持有效且内容不得改写。
// 第二段：pb_result_write 按保留索引把坐标、法线、颜色写进调用方输出缓冲。
// max_valid_points：有效点数上限（必须为正数），超过时返回 PB_ERR_TOO_LARGE。
// retained_count 可为 NULL（调用方已知要用 pb_result_write 前必先取数量时可省，但建议总是取）。

// 半径滤波：半径内（含恰好等于半径的距离）其他邻点数 ≥ min_neighbors 的点保留。
PB_API int32_t pb_filter_radius(const PclBridgeView* view, double radius, int32_t min_neighbors,
                         int64_t max_valid_points, void** result, int64_t* retained_count);

// 统计滤波：每点取最近 mean_k 个其他邻点的平均距离，保留
// 平均距离 ≤ 全局均值 + stddev_mul × 标准差 的点。mean_k 必须小于输入有效点数。
PB_API int32_t pb_filter_statistical(const PclBridgeView* view, int32_t mean_k, double stddev_mul,
                              int64_t max_valid_points, void** result, int64_t* retained_count);

// 第二段写回：输入视图必须带法线/颜色时，输出视图的对应字段必须非空。
PB_API int32_t pb_result_write(const void* result, const PclBridgeOutView* out);

// 归还结果句柄（句柄可以是 NULL，空操作）。
PB_API void pb_result_release(void* result);

// ---- 配准复用：有效点紧凑缓冲 ----
// 把有效点的坐标/颜色整理成连续缓冲，指针可直接交给配准引擎的 P/Invoke。
// *ptr 指向的缓冲布局：
//   f32：每点 3 个 float（x,y,z 连续，共 3 × count 个 float）
//   f64：每点 3 个 double（共 3 × count 个 double）
//   u8 ：每点 3 个 byte（共 3 × count 个 byte）
// 返回的 buffer 句柄用 pb_buffer_release 归还；归还之前指针保持有效。
// max_valid_points 语义与滤波接口一致。

PB_API int32_t pb_pack_coords_f32(const PclBridgeView* view, int64_t max_valid_points,
                           const float** ptr, int64_t* count, void** buffer);
PB_API int32_t pb_pack_coords_f64(const PclBridgeView* view, int64_t max_valid_points,
                           const double** ptr, int64_t* count, void** buffer);
PB_API int32_t pb_pack_colors_u8(const PclBridgeView* view, int64_t max_valid_points,
                          const unsigned char** ptr, int64_t* count, void** buffer);

PB_API void pb_buffer_release(void* buffer);

// ---- 配准复用：KD-Tree 批量最近邻 ----
// 用连续 float 坐标缓冲（pb_pack_coords_f32 的输出）建 PCL KdTreeFLANN；
// tree 生命周期内 xyz 缓冲必须保持有效（原生层会在建树时复制布局，见 README）。
PB_API int32_t pb_kdtree_create(const float* xyz, int64_t count, void** tree);

// 批量最近邻查询：queries 指向 query_count × 3 个连续 float。
// out_indices / out_sqdist 必须能容纳 query_count × k 个元素；距离是平方距离。
// 查询点坐标含非有限分量时，该查询的下标写 -1、平方距离写 FLT_MAX。
PB_API int32_t pb_kdtree_query_batch(void* tree, const float* queries, int64_t query_count,
                              int32_t k, int32_t* out_indices, float* out_sqdist);

PB_API void pb_kdtree_release(void* tree);

// ---- RANSAC 拟合（ABI 2 新增）：平面 / 球 / 圆柱 ----
// 约定（三个入口一致）：
//   * 拟合用 pcl::RandomSampleConsensus + SampleConsensusModel*（sample_consensus 已在链接清单内），
//     纯 XYZ 拟合、不依赖输入法线：圆柱模型（SampleConsensusModelCylinder）在 PCL 里必须提供法线，
//     原生层用 KdTree 的 k 近邻 PCA 现算伪法线喂给它（对外接口仍只收坐标视图）。
//   * 随机种子固定（PCL SampleConsensus/Model 的 random=false 路径，种子 12345）：
//     同一输入与参数逐次结果可复现。
//   * RANSAC 选出内点后用模型系数优化做一次最小二乘精修（optimizeModelCoefficients）；
//     精修失败或结果含非有限值时保留 RANSAC 原始系数。
//   * 未检出不是错误：RANSAC 找不到模型 / 内点为 0 / 有效点数少于模型最小采样数时，
//     返回 PB_OK、*inlier_count 写 0、系数缓冲全 0——「内点数少于最少内点数判未检出」
//     由调用方按自己的最少内点数语义收场。
//   * 系数缓冲由调用方按各模型系数个数分配：平面与球各 4 个，圆柱 7 个。
//     distance_threshold / max_iterations / min_inliers / max_valid_points 语义与滤波一致，
//     非法时返回 PB_ERR_BAD_PARAM；输入没有有效点返回 PB_ERR_EMPTY；超上限返回 PB_ERR_TOO_LARGE。
//
// 平面：coefficients = [nx, ny, nz, d]，nx·x + ny·y + nz·z + d = 0（法线符号取 PCL 原样，
//       规范化「最大绝对值分量取正」由托管层做）。
PB_API int32_t pb_fit_plane(const PclBridgeView* view, double distance_threshold, int32_t max_iterations,
                     int32_t min_inliers, int64_t max_valid_points,
                     double* coefficients /*4*/, int64_t* inlier_count);

// 球：coefficients = [cx, cy, cz, r]。
PB_API int32_t pb_fit_sphere(const PclBridgeView* view, double distance_threshold, int32_t max_iterations,
                      int32_t min_inliers, int64_t max_valid_points,
                      double* coefficients /*4*/, int64_t* inlier_count);

// 圆柱：coefficients = [px, py, pz, dx, dy, dz, r]，轴点 (px,py,pz) 已调整为内点轴向范围的**中点**，
//       轴向 (dx,dy,dz) 单位化；height 输出内点沿轴向投影的极差（可为 NULL，不需要时传 NULL）。
PB_API int32_t pb_fit_cylinder(const PclBridgeView* view, double distance_threshold, int32_t max_iterations,
                        int32_t min_inliers, int64_t max_valid_points,
                        double* coefficients /*7*/, int64_t* inlier_count, double* height);

#ifdef __cplusplus
} // extern "C"
#endif

#endif // PCL_BRIDGE_H
