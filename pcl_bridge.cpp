// pcl_bridge.cpp — 精简 PCL 桥接库实现（配合 pcl_bridge.h 的纯 C ABI）
//
// 只使用 PCL 的滤波与最近邻模块：pcl_filters / pcl_kdtree（及其依赖 pcl_common /
// pcl_search / pcl_sample_consensus / pcl_octree）。不引入 IO、可视化（VTK）、
// 特征、配准、曲面、GPU 与设备采集模块。
//
// 内存模型：
//   * 所有入口由一把全局互斥锁串行化；池只复用容量（点云缓冲、有效点映射、
//     保留索引、工作区），不按输入指针缓存任何跨运行数据。
//   * 滤波结果句柄 / 打包缓冲 / KD-Tree 句柄都从池租借，用对应的 release 归还。
//   * 结果句柄内部记录输入视图的指针值（不复制点数据）；调用方必须在释放句柄前
//     保持输入矩阵内存有效。
//
// PCL 语义实测（1.15.0，见 README.md）：半径滤波邻点计数含自身、保留条件
// k > min_neighbors；统计滤波均值统计 mean_k 个其他邻点、阈值边界为「等于保留」。
// 并行化沿用 PCL 1.15.0 的算术与阈值边界逐位一致，点云 is_dense 恒为 true
// （无效点已在整理阶段剔除），因此半径滤波走 PCL 的最近邻路径。
//
// 并行策略：MSVC 的 OpenMP 运行时只有动态 vcomp140.dll，与 /MT 单文件自包含
// 目标冲突，故 PCL 以 -DWITH_OPENMP=OFF 编译；桥接层改用 C++17 std::thread
// 自行按块并行，既覆盖半径滤波，也覆盖 PCL 原生串行的统计滤波与批量 KD-Tree
// 查询，且静态 CRT 下只依赖 KERNEL32.dll。

#include "pcl_bridge.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_plane.h>
#include <pcl/sample_consensus/sac_model_sphere.h>
#include <pcl/sample_consensus/sac_model_cylinder.h>

#include <Eigen/Dense>

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <cfloat>
#include <cstring>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <vector>

namespace {

// ---------------------------------------------------------------------------
// 版本与错误文本
// ---------------------------------------------------------------------------

const int32_t kVersionMajor = 1;
const int32_t kVersionMinor = 0;
const int32_t kVersionPatch = 1;

thread_local std::string tls_last_error;

void SetError(const std::string& text)
{
    tls_last_error = text;
}

void ClearError()
{
    tls_last_error.clear();
}

// ---------------------------------------------------------------------------
// 有效点判定：任一分量非有限即无效（与 PointCloudData.IsValid 的扩展口径一致）
// ---------------------------------------------------------------------------

inline bool IsValidXYZ(float x, float y, float z)
{
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

// ---------------------------------------------------------------------------
// 视图读取：按行步长取第 pointIndex 个点（pointIndex = row * cols + col）
// ---------------------------------------------------------------------------

inline const float* CoordAt(const PclBridgeView& view, int64_t point_index)
{
    const int64_t row = point_index / view.cols;
    const int64_t col = point_index % view.cols;
    const float* base = view.coords + (row * (view.coord_step_bytes / 4)) + col * 3;
    return base;
}

inline const float* NormalAt(const PclBridgeView& view, int64_t point_index)
{
    const int64_t row = point_index / view.cols;
    const int64_t col = point_index % view.cols;
    return view.normals + (row * (view.normal_step_bytes / 4)) + col * 3;
}

inline const unsigned char* ColorAt(const PclBridgeView& view, int64_t point_index)
{
    const int64_t row = point_index / view.cols;
    const int64_t col = point_index % view.cols;
    return view.colors + (row * view.color_step_bytes) + col * 3;
}

// 视图完整性与参数兜底校验（C# 封装层校验之后的双保险）。
// 返回 PB_OK 或错误码；失败时已设置错误文本。
int32_t ValidateView(const PclBridgeView* view)
{
    if (view == nullptr || view->coords == nullptr)
    {
        SetError("点云视图为空（坐标基址或视图指针是 NULL）");
        return PB_ERR_NULL_POINTER;
    }
    if (view->rows <= 0 || view->cols <= 0)
    {
        SetError("点云视图形状非法（行列数必须为正）");
        return PB_ERR_BAD_VIEW;
    }
    if (view->coord_step_bytes < view->cols * 12)
    {
        SetError("点云视图行步长小于列数×12 字节（CV_32FC3 行主序）");
        return PB_ERR_BAD_VIEW;
    }
    if (view->normals != nullptr && view->normal_step_bytes < view->cols * 12)
    {
        SetError("法线行步长小于列数×12 字节（CV_32FC3）");
        return PB_ERR_BAD_VIEW;
    }
    if (view->colors != nullptr && view->color_step_bytes < view->cols * 3)
    {
        SetError("颜色行步长小于列数×3 字节（CV_8UC3）");
        return PB_ERR_BAD_VIEW;
    }
    return PB_OK;
}

// ---------------------------------------------------------------------------
// 对象池：点云 + 索引缓冲 + 工作区，只复用容量
// ---------------------------------------------------------------------------

struct FilterWorkspace
{
    pcl::PointCloud<pcl::PointXYZ> cloud;   // 有效点（is_dense = true，N×1）
    std::vector<int64_t> valid_index_map;   // 第 k 个有效点 → 输入视图扁平下标
    pcl::Indices retained;                  // PCL 滤波输出的有效点序号
    std::vector<int> nn_indices;            // 最近邻查询工作区
    std::vector<float> nn_distances;        // 最近邻查询工作区
};

struct FilterResult
{
    const PclBridgeView* view;              // 指向调用方传入的视图（只存指针值）
    FilterWorkspace* workspace;
    std::vector<int64_t> retained_flat;     // 保留点 → 输入视图扁平下标
    bool has_normals;
    bool has_colors;
};

struct PackBuffer
{
    std::vector<float> f32;
    std::vector<double> f64;
    std::vector<unsigned char> u8;
};

struct TreeHandle
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;   // 12→16 字节布局转换后的点云
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
};

std::mutex g_mutex;
std::vector<std::unique_ptr<FilterWorkspace>> g_filter_pool;
std::vector<std::unique_ptr<FilterWorkspace>> g_filter_in_use;
std::vector<std::unique_ptr<PackBuffer>> g_pack_pool;
std::vector<std::unique_ptr<PackBuffer>> g_pack_in_use;
std::vector<std::unique_ptr<TreeHandle>> g_tree_pool;
std::vector<std::unique_ptr<TreeHandle>> g_tree_in_use;

FilterWorkspace* AcquireWorkspace()
{
    if (!g_filter_pool.empty())
    {
        FilterWorkspace* item = g_filter_pool.back().get();
        g_filter_in_use.push_back(std::move(g_filter_pool.back()));
        g_filter_pool.pop_back();
        return item;
    }
    g_filter_in_use.push_back(std::make_unique<FilterWorkspace>());
    return g_filter_in_use.back().get();
}

void ReleaseWorkspace(FilterWorkspace* item)
{
    for (size_t i = 0; i < g_filter_in_use.size(); ++i)
    {
        if (g_filter_in_use[i].get() == item)
        {
            g_filter_pool.push_back(std::move(g_filter_in_use[i]));
            g_filter_in_use.erase(g_filter_in_use.begin() + static_cast<long>(i));
            return;
        }
    }
}

PackBuffer* AcquirePackBuffer()
{
    if (!g_pack_pool.empty())
    {
        PackBuffer* item = g_pack_pool.back().get();
        g_pack_in_use.push_back(std::move(g_pack_pool.back()));
        g_pack_pool.pop_back();
        return item;
    }
    g_pack_in_use.push_back(std::make_unique<PackBuffer>());
    return g_pack_in_use.back().get();
}

void ReleasePackBuffer(PackBuffer* item)
{
    for (size_t i = 0; i < g_pack_in_use.size(); ++i)
    {
        if (g_pack_in_use[i].get() == item)
        {
            g_pack_pool.push_back(std::move(g_pack_in_use[i]));
            g_pack_in_use.erase(g_pack_in_use.begin() + static_cast<long>(i));
            return;
        }
    }
}

TreeHandle* AcquireTree()
{
    if (!g_tree_pool.empty())
    {
        TreeHandle* item = g_tree_pool.back().get();
        g_tree_in_use.push_back(std::move(g_tree_pool.back()));
        g_tree_pool.pop_back();
        return item;
    }
    g_tree_in_use.push_back(std::make_unique<TreeHandle>());
    return g_tree_in_use.back().get();
}

void ReleaseTree(TreeHandle* item)
{
    for (size_t i = 0; i < g_tree_in_use.size(); ++i)
    {
        if (g_tree_in_use[i].get() == item)
        {
            g_tree_pool.push_back(std::move(g_tree_in_use[i]));
            g_tree_in_use.erase(g_tree_in_use.begin() + static_cast<long>(i));
            return;
        }
    }
}

// ---------------------------------------------------------------------------
// 从输入视图整理有效点：填充池化点云 + 有效点映射。
// 返回 PB_OK / PB_ERR_EMPTY（0 个有效点）。
// ---------------------------------------------------------------------------

int32_t GatherValidPoints(const PclBridgeView& view, FilterWorkspace& work)
{
    const int64_t total = view.rows * view.cols;
    work.valid_index_map.clear();
    work.valid_index_map.reserve(static_cast<size_t>(total));

    work.cloud.clear();
    work.cloud.is_dense = true; // 已剔除非有限点
    work.cloud.reserve(static_cast<size_t>(total));

    for (int64_t i = 0; i < total; ++i)
    {
        const float* p = CoordAt(view, i);
        if (!IsValidXYZ(p[0], p[1], p[2]))
            continue;
        pcl::PointXYZ point;
        point.x = p[0];
        point.y = p[1];
        point.z = p[2];
        work.cloud.push_back(point);
        work.valid_index_map.push_back(i);
    }

    work.cloud.width = static_cast<uint32_t>(work.cloud.size());
    work.cloud.height = 1;

    if (work.cloud.empty())
    {
        SetError("输入点云没有有效点（全部被 NaN/Inf 排除）");
        return PB_ERR_EMPTY;
    }
    return PB_OK;
}

// ---------------------------------------------------------------------------
// 两段式滤波的公共骨架：整理有效点 → 跑 PCL 滤波 → 保留索引映射回扁平下标
// ---------------------------------------------------------------------------

int32_t RunFilter(const PclBridgeView* view, int64_t max_valid_points,
                  const std::function<void(pcl::PointCloud<pcl::PointXYZ>&,
                                           pcl::Indices&)>& apply,
                  void** result, int64_t* retained_count,
                  const std::function<int32_t(const FilterWorkspace&)>& post_gather_check = nullptr)
{
    *result = nullptr;
    const int32_t check = ValidateView(view);
    if (check != PB_OK)
        return check;
    if (max_valid_points <= 0)
    {
        SetError("有效点数上限参数非法（必须为正数）");
        return PB_ERR_BAD_PARAM;
    }

    FilterWorkspace* work = AcquireWorkspace();
    const int32_t gathered = GatherValidPoints(*view, *work);
    if (gathered != PB_OK)
    {
        ReleaseWorkspace(work);
        return gathered;
    }

    if (static_cast<int64_t>(work->cloud.size()) > max_valid_points)
    {
        ReleaseWorkspace(work);
        SetError("有效点数超过上限，请先用 93 号「点云采样」下采样");
        return PB_ERR_TOO_LARGE;
    }

    if (post_gather_check != nullptr)
    {
        const int32_t post = post_gather_check(*work);
        if (post != PB_OK)
        {
            ReleaseWorkspace(work);
            return post;
        }
    }

    try
    {
        apply(work->cloud, work->retained);
    }
    catch (const std::exception& ex)
    {
        ReleaseWorkspace(work);
        SetError(std::string("PCL 滤波内部异常：") + ex.what());
        return PB_ERR_INTERNAL;
    }
    catch (...)
    {
        ReleaseWorkspace(work);
        SetError("PCL 滤波内部异常（未知错误）");
        return PB_ERR_INTERNAL;
    }

    FilterResult* handle = new (std::nothrow) FilterResult();
    if (handle == nullptr)
    {
        ReleaseWorkspace(work);
        SetError("结果句柄内存分配失败");
        return PB_ERR_INTERNAL;
    }
    handle->view = view;
    handle->workspace = work;
    handle->has_normals = view->normals != nullptr;
    handle->has_colors = view->colors != nullptr;

    const size_t kept = work->retained.size();
    handle->retained_flat.resize(kept);
    for (size_t i = 0; i < kept; ++i)
        handle->retained_flat[i] = work->valid_index_map[static_cast<size_t>(work->retained[i])];

    *result = handle;
    if (retained_count != nullptr)
        *retained_count = static_cast<int64_t>(kept);
    return PB_OK;
}

// ---------------------------------------------------------------------------
// 桥接层并行执行器（std::thread + 静态 CRT，不引入 vcomp140.dll）
// ---------------------------------------------------------------------------

constexpr int64_t kParallelMinPoints = 512;   // 低于此规模串行，避免建线程开销
constexpr int kParallelMaxThreads = 16;        // 防止高核数机器过度订阅

int ParallelThreadCount()
{
    const unsigned int hw = std::thread::hardware_concurrency();
    int n = hw > 0 ? static_cast<int>(hw) : 1;
    return std::min(n, kParallelMaxThreads);
}

// 把 [0, count) 按连续块分给若干工作线程；每块写各自不相交的输出区间，
// 因此输出顺序与串行版本完全一致。工作线程异常原样抛回调用线程。
void ParallelFor(int64_t count, const std::function<void(int64_t, int64_t)>& body)
{
    const int threads = std::min(ParallelThreadCount(),
                                 static_cast<int>((count + kParallelMinPoints - 1) / kParallelMinPoints));
    if (threads <= 1)
    {
        body(0, count);
        return;
    }
    std::vector<std::thread> workers;
    std::vector<std::exception_ptr> errors(static_cast<size_t>(threads));
    workers.reserve(static_cast<size_t>(threads));
    for (int t = 0; t < threads; ++t)
    {
        const int64_t begin = (count * t) / threads;
        const int64_t end = (count * (t + 1)) / threads;
        workers.emplace_back([&, t, begin, end]()
                             {
                                 try { body(begin, end); }
                                 catch (...) { errors[static_cast<size_t>(t)] = std::current_exception(); }
                             });
    }
    for (auto& worker : workers)
        worker.join();
    for (const auto& err : errors)
        if (err)
            std::rethrow_exception(err);
}

// 与 PCL 1.15.0 RadiusOutlierRemoval::applyFilterIndices 的 is_dense 分支等价：
// mean_k = min_neighbors + 1，nn_dists_max = radius²，保留条件 nn_dists[k-1] <= radius²。
void ParallelRadiusFilter(pcl::PointCloud<pcl::PointXYZ>& cloud, double radius,
                          int32_t min_neighbors, pcl::Indices& retained)
{
    const int64_t n = static_cast<int64_t>(cloud.size());
    const int mean_k = min_neighbors + 1;
    const double nn_dists_max = radius * radius;
    pcl::PointCloud<pcl::PointXYZ>::Ptr non_owning(&cloud,
                                                    [](pcl::PointCloud<pcl::PointXYZ>*) {});
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(non_owning);

    std::vector<uint8_t> to_keep(static_cast<size_t>(n), 1);
    ParallelFor(n, [&](int64_t begin, int64_t end)
                {
                    pcl::Indices nn_indices(static_cast<size_t>(mean_k));
                    std::vector<float> nn_dists(static_cast<size_t>(mean_k));
                    for (int64_t i = begin; i < end; ++i)
                    {
                        const int k = tree.nearestKSearch(static_cast<int>(i),
                                                          static_cast<unsigned int>(mean_k),
                                                          nn_indices, nn_dists);
                        if (k == mean_k && !(nn_dists_max < nn_dists[static_cast<size_t>(k - 1)]))
                            continue;
                        to_keep[static_cast<size_t>(i)] = 0;
                    }
                });

    retained.clear();
    for (int64_t i = 0; i < n; ++i)
        if (to_keep[static_cast<size_t>(i)] != 0)
            retained.push_back(static_cast<int>(i));
}

// 与 PCL 1.15.0 StatisticalOutlierRemoval::applyFilterIndices 算术逐位等价：
// 第一遍并行算每点 mean_k 个邻点的平均距离；全局均值/方差仍按原始下标顺序累加，
// 保证浮点归约结果与串行版完全一致；第二遍用 mean + stddev_mul * stddev 判定。
void ParallelStatisticalFilter(pcl::PointCloud<pcl::PointXYZ>& cloud, int32_t mean_k,
                               double stddev_mul, pcl::Indices& retained)
{
    const int64_t n = static_cast<int64_t>(cloud.size());
    const int searcher_k = mean_k + 1;  // 含查询点自身
    pcl::PointCloud<pcl::PointXYZ>::Ptr non_owning(&cloud,
                                                    [](pcl::PointCloud<pcl::PointXYZ>*) {});
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(non_owning);

    std::vector<float> distances(static_cast<size_t>(n), 0.0f);
    ParallelFor(n, [&](int64_t begin, int64_t end)
                {
                    pcl::Indices nn_indices(static_cast<size_t>(searcher_k));
                    std::vector<float> nn_dists(static_cast<size_t>(searcher_k));
                    for (int64_t i = begin; i < end; ++i)
                    {
                        const int found = tree.nearestKSearch(static_cast<int>(i),
                                                              static_cast<unsigned int>(searcher_k),
                                                              nn_indices, nn_dists);
                        if (found == 0)
                            continue;   // 与 PCL 一致：查询失败时 distances[i] = 0
                        double dist_sum = 0.0;
                        for (size_t k = 1; k < nn_dists.size(); ++k) // k=0 是查询点自身
                            dist_sum += std::sqrt(nn_dists[k]);
                        distances[static_cast<size_t>(i)] =
                            static_cast<float>(dist_sum / (nn_dists.size() - 1));
                    }
                });

    double sum = 0.0, sq_sum = 0.0;
    for (int64_t i = 0; i < n; ++i)
    {
        const float d = distances[static_cast<size_t>(i)];
        sum += d;
        sq_sum += d * d;
    }
    const double dn = static_cast<double>(n);
    const double mean = sum / dn;
    const double variance = (sq_sum - sum * sum / dn) / (dn - 1.0);
    const double threshold = mean + stddev_mul * std::sqrt(variance);

    retained.clear();
    for (int64_t i = 0; i < n; ++i)
        if (!(distances[static_cast<size_t>(i)] > threshold))
            retained.push_back(static_cast<int>(i));
}

// ---------------------------------------------------------------------------
// RANSAC 拟合（ABI 2）：平面 / 球 / 圆柱
// ---------------------------------------------------------------------------

// 伪法线的邻域大小（点数更少时取点数）。圆柱模型的 PCL 实现必须有法线，
// 桥接对外只收 XYZ，这里用 KdTree 的 k 近邻 PCA 求局部法线。
constexpr int kCylinderNormalKnn = 10;

// 非拥有点云指针：池化点云借给 PCL 模型用，池归还前模型不会存活
pcl::PointCloud<pcl::PointXYZ>::Ptr NonOwningCloud(pcl::PointCloud<pcl::PointXYZ>& cloud)
{
    return pcl::PointCloud<pcl::PointXYZ>::Ptr(&cloud, [](pcl::PointCloud<pcl::PointXYZ>*) {});
}

// 圆柱拟合的伪法线：KdTree 的 k 近邻做一次 PCA，取最小特征值对应的特征向量。
// 法线的**符号**不影响圆柱候选模型代数——computeModelCoefficients 用的是法线所在的
// 直线（p ± t·n），直线集合与 n 的符号无关，不必做全局取向一致化。
void EstimatePseudoNormals(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                           pcl::PointCloud<pcl::Normal>& normals)
{
    normals.clear();
    normals.resize(cloud.size());
    normals.is_dense = true;
    normals.width = static_cast<uint32_t>(cloud.size());
    normals.height = 1;
    if (cloud.empty())
        return;

    pcl::PointCloud<pcl::PointXYZ>::ConstPtr non_owning(
        &cloud, [](const pcl::PointCloud<pcl::PointXYZ>*) {});
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(non_owning);
    const int k = static_cast<int>(std::min<size_t>(static_cast<size_t>(kCylinderNormalKnn), cloud.size()));

    ParallelFor(static_cast<int64_t>(cloud.size()), [&](int64_t begin, int64_t end)
                {
                    std::vector<int> nn_indices(static_cast<size_t>(k), -1);
                    std::vector<float> nn_dists(static_cast<size_t>(k), 0.0f);
                    for (int64_t i = begin; i < end; ++i)
                    {
                        const int found = tree.nearestKSearch(static_cast<int>(i),
                                                              static_cast<unsigned int>(k),
                                                              nn_indices, nn_dists);
                        if (found < 3)
                        {
                            //近邻不足 3 个（孤立点簇）：给一个确定方向的伪法线，让 RANSAC 自行淘汰坏样本
                            normals[static_cast<size_t>(i)].normal[0] = 0.0f;
                            normals[static_cast<size_t>(i)].normal[1] = 0.0f;
                            normals[static_cast<size_t>(i)].normal[2] = 1.0f;
                            normals[static_cast<size_t>(i)].curvature = 0.0f;
                            continue;
                        }
                        Eigen::Vector4f mean = Eigen::Vector4f::Zero();
                        for (int j = 0; j < found; ++j)
                            mean += cloud[static_cast<size_t>(nn_indices[static_cast<size_t>(j)])].getVector4fMap();
                        mean /= static_cast<float>(found);
                        Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
                        for (int j = 0; j < found; ++j)
                        {
                            const Eigen::Vector4f d =
                                cloud[static_cast<size_t>(nn_indices[static_cast<size_t>(j)])].getVector4fMap() - mean;
                            covariance += d.head<3>() * d.head<3>().transpose();
                        }
                        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(covariance);
                        const Eigen::Vector3f axis = solver.eigenvectors().col(0);
                        normals[static_cast<size_t>(i)].normal[0] = axis[0];
                        normals[static_cast<size_t>(i)].normal[1] = axis[1];
                        normals[static_cast<size_t>(i)].normal[2] = axis[2];
                        normals[static_cast<size_t>(i)].curvature = 0.0f;
                    }
                });
}

// RANSAC 拟合的公共骨架：参数校验 → 整理有效点 → 建模型跑 RANSAC → 精修 → 写系数与内点数。
// make_model 按模型类型建模型（含圆柱的伪法线）；post_refine 在精修后调整系数（圆柱的轴点中点与高度）。
// 未检出（RANSAC 失败 / 0 内点 / 有效点不足最小采样数）不是错误：返回 PB_OK、系数清零、内点 0，
// 「内点数少于最少内点数判未检出」由调用方按自己的最少内点数语义收场。
int32_t RunFit(const PclBridgeView* view, int64_t max_valid_points,
               double distance_threshold, int32_t max_iterations, int32_t min_inliers,
               int64_t coefficient_count, double* coefficients, int64_t* inlier_count,
               const std::function<pcl::SampleConsensusModel<pcl::PointXYZ>::Ptr(
                   pcl::PointCloud<pcl::PointXYZ>&)>& make_model,
               const std::function<void(pcl::PointCloud<pcl::PointXYZ>&, const pcl::Indices&,
                                        Eigen::VectorXf&)>& post_refine = nullptr)
{
    for (int64_t i = 0; i < coefficient_count; ++i)
        coefficients[i] = 0.0;
    *inlier_count = 0;
    const int32_t check = ValidateView(view);
    if (check != PB_OK)
        return check;
    if (!(distance_threshold > 0.0) || !std::isfinite(distance_threshold))
    {
        SetError("距离阈值参数非法（必须大于 0 且为有限数）");
        return PB_ERR_BAD_PARAM;
    }
    if (max_iterations < 1)
    {
        SetError("最大迭代次数参数非法（至少为 1）");
        return PB_ERR_BAD_PARAM;
    }
    if (min_inliers < 1)
    {
        SetError("最少内点数参数非法（至少为 1）");
        return PB_ERR_BAD_PARAM;
    }
    if (max_valid_points <= 0)
    {
        SetError("有效点数上限参数非法（必须为正数）");
        return PB_ERR_BAD_PARAM;
    }

    FilterWorkspace* work = AcquireWorkspace();
    const int32_t gathered = GatherValidPoints(*view, *work);
    if (gathered != PB_OK)
    {
        ReleaseWorkspace(work);
        return gathered;
    }
    if (static_cast<int64_t>(work->cloud.size()) > max_valid_points)
    {
        ReleaseWorkspace(work);
        SetError("有效点数超过上限，请先用 93 号「点云采样」下采样");
        return PB_ERR_TOO_LARGE;
    }

    try
    {
        pcl::SampleConsensusModel<pcl::PointXYZ>::Ptr model = make_model(work->cloud);
        //固定随机种子：PCL 的 SampleConsensus 默认（random=false）用固定种子（12345），
        //同一输入与参数逐次结果可复现
        pcl::RandomSampleConsensus<pcl::PointXYZ> sac(model, distance_threshold);
        sac.setMaxIterations(max_iterations);
        if (!sac.computeModel())
        {
            ReleaseWorkspace(work);
            return PB_OK;
        }
        pcl::Indices inliers;
        sac.getInliers(inliers);
        if (inliers.empty())
        {
            ReleaseWorkspace(work);
            return PB_OK;
        }
        Eigen::VectorXf coefficient;
        sac.getModelCoefficients(coefficient);
        //最小二乘精修：PCL 1.15 的 optimizeModelCoefficients 无返回值，失败时把原始系数
        //原样拷进出参（等价于保留 RANSAC 原始系数）；精修结果含非有限值同样回落
        Eigen::VectorXf refined;
        model->optimizeModelCoefficients(inliers, coefficient, refined);
        bool refinedValid = refined.size() >= coefficient_count && refined.allFinite();
        if (refinedValid)
            coefficient = refined;
        //精修成功后按精修系数重选一次内点：内点数必须与发布的系数同口径
        //（RANSAC 的内点是围绕精修前的模型选的，早停时两者会差一截）。
        //重选为空（病态退化）时保留 RANSAC 内点
        if (refinedValid)
        {
            pcl::Indices refinedInliers;
            model->selectWithinDistance(coefficient, distance_threshold, refinedInliers);
            if (!refinedInliers.empty())
                inliers = refinedInliers;
        }
        if (!coefficient.allFinite() || coefficient.size() < coefficient_count)
        {
            //退化模型（如共面四点的球）PCL 可能给出非有限系数：按未检出收场
            ReleaseWorkspace(work);
            for (int64_t i = 0; i < coefficient_count; ++i)
                coefficients[i] = 0.0;
            return PB_OK;
        }
        if (post_refine != nullptr)
            post_refine(work->cloud, inliers, coefficient);
        for (int64_t i = 0; i < coefficient_count; ++i)
            coefficients[i] = static_cast<double>(coefficient[static_cast<Eigen::Index>(i)]);
        *inlier_count = static_cast<int64_t>(inliers.size());
        ReleaseWorkspace(work);
        return PB_OK;
    }
    catch (const std::exception& ex)
    {
        ReleaseWorkspace(work);
        SetError(std::string("PCL 拟合内部异常：") + ex.what());
        return PB_ERR_INTERNAL;
    }
    catch (...)
    {
        ReleaseWorkspace(work);
        SetError("PCL 拟合内部异常（未知错误）");
        return PB_ERR_INTERNAL;
    }
}

} // namespace

// ---------------------------------------------------------------------------
// 版本与探测
// ---------------------------------------------------------------------------

PB_API int32_t pb_version(void)
{
    return (PCL_BRIDGE_ABI_VERSION << 24) | (kVersionMajor << 16)
         | (kVersionMinor << 8) | kVersionPatch;
}

PB_API int32_t pb_abi_version(void)
{
    return PCL_BRIDGE_ABI_VERSION;
}

PB_API int32_t pb_is_available(void)
{
    return 1;
}

PB_API int32_t pb_last_error(char* buffer, int32_t capacity)
{
    const char* text = tls_last_error.c_str();
    const int32_t length = static_cast<int32_t>(tls_last_error.size());
    if (buffer != nullptr && capacity > 0)
    {
        const int32_t copy = capacity - 1 < length ? capacity - 1 : length;
        if (copy > 0)
            std::memcpy(buffer, text, static_cast<size_t>(copy));
        buffer[copy < 0 ? 0 : copy] = '\0';
    }
    return length;
}

// ---------------------------------------------------------------------------
// 两段式滤波
// ---------------------------------------------------------------------------

PB_API int32_t pb_filter_radius(const PclBridgeView* view, double radius, int32_t min_neighbors,
                                int64_t max_valid_points, void** result, int64_t* retained_count)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (!(radius > 0.0) || !std::isfinite(radius))
        {
            SetError("半径参数非法（必须大于 0 且为有限数）");
            return PB_ERR_BAD_PARAM;
        }
        if (min_neighbors < 1 || static_cast<int64_t>(min_neighbors) + 1 > INT32_MAX)
        {
            SetError("最少邻点数参数非法（至少为 1）");
            return PB_ERR_BAD_PARAM;
        }
        return RunFilter(view, max_valid_points,
                         [radius, min_neighbors](pcl::PointCloud<pcl::PointXYZ>& cloud,
                                                 pcl::Indices& retained)
                         {
                             ParallelRadiusFilter(cloud, radius, min_neighbors, retained);
                         },
                         result, retained_count);
    }
    catch (...)
    {
        SetError("半径滤波发生未知异常");
        return PB_ERR_INTERNAL;
    }
}

PB_API int32_t pb_filter_statistical(const PclBridgeView* view, int32_t mean_k, double stddev_mul,
                                     int64_t max_valid_points, void** result, int64_t* retained_count)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (mean_k < 2)
        {
            SetError("统计邻域点数参数非法（至少为 2）");
            return PB_ERR_BAD_PARAM;
        }
        if (!(stddev_mul > 0.0) || !std::isfinite(stddev_mul))
        {
            SetError("标准差倍数参数非法（必须大于 0 且为有限数）");
            return PB_ERR_BAD_PARAM;
        }
        const int32_t check = ValidateView(view);
        if (check != PB_OK)
            return check;
        if (max_valid_points <= 0)
        {
            SetError("有效点数上限参数非法（必须为正数）");
            return PB_ERR_BAD_PARAM;
        }
        // 邻域点数必须小于输入有效点数：PCL 查 mean_k+1 个最近邻（含查询点自身），
        // 点数不足时 nn_dists 长度会小于 mean_k+1，均值分母随之改变，语义就不再固定。
        // 校验放在 RunFilter 整理完有效点之后（post_gather_check），不做二次扫描
        auto post_check = [mean_k](const FilterWorkspace& work) -> int32_t {
            if (static_cast<int64_t>(work.cloud.size()) <= mean_k)
            {
                SetError("统计邻域点数必须小于输入有效点数（当前有效点数 "
                         + std::to_string(work.cloud.size()) + "）");
                return PB_ERR_BAD_PARAM;
            }
            return PB_OK;
        };

        return RunFilter(view, max_valid_points,
                         [mean_k, stddev_mul](pcl::PointCloud<pcl::PointXYZ>& cloud,
                                              pcl::Indices& retained)
                         {
                             ParallelStatisticalFilter(cloud, mean_k, stddev_mul, retained);
                         },
                         result, retained_count, post_check);
    }
    catch (...)
    {
        SetError("统计滤波发生未知异常");
        return PB_ERR_INTERNAL;
    }
}

PB_API int32_t pb_result_write(const void* result, const PclBridgeOutView* out)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (result == nullptr || out == nullptr || out->coords == nullptr)
        {
            SetError("写回接口的句柄或输出视图为空");
            return PB_ERR_NULL_POINTER;
        }
        const FilterResult* handle = static_cast<const FilterResult*>(result);
        const PclBridgeView& view = *handle->view;
        if (handle->has_normals && out->normals == nullptr)
        {
            SetError("输入点云带法线，输出缓冲必须提供法线矩阵");
            return PB_ERR_BAD_VIEW;
        }
        if (handle->has_colors && out->colors == nullptr)
        {
            SetError("输入点云带颜色，输出缓冲必须提供颜色矩阵");
            return PB_ERR_BAD_VIEW;
        }
        const int64_t count = static_cast<int64_t>(handle->retained_flat.size());
        // 输出契约：缓冲按点连续（N×1 的 Mat 连续分配时满足），写回占用前 count 个点位置；
        // step 字段按"每行一个点"的行步长传（CV_32FC3 = 12、CV_8UC3 = 3），只做下限防呆
        if (out->coord_step_bytes < 12
            || (out->normals != nullptr && out->normal_step_bytes < 12)
            || (out->colors != nullptr && out->color_step_bytes < 3))
        {
            SetError("输出缓冲的行步长小于单个点所需的字节数");
            return PB_ERR_BAD_VIEW;
        }

        float* dst_p = out->coords;
        float* dst_n = out->normals;
        unsigned char* dst_c = out->colors;
        for (int64_t i = 0; i < count; ++i)
        {
            const int64_t src = handle->retained_flat[static_cast<size_t>(i)];
            const float* p = CoordAt(view, src);
            const int64_t o = i * 3;
            dst_p[o] = p[0];
            dst_p[o + 1] = p[1];
            dst_p[o + 2] = p[2];
            if (dst_n != nullptr)
            {
                const float* n = NormalAt(view, src);
                dst_n[o] = n[0];
                dst_n[o + 1] = n[1];
                dst_n[o + 2] = n[2];
            }
            if (dst_c != nullptr)
            {
                const unsigned char* c = ColorAt(view, src);
                dst_c[o] = c[0];
                dst_c[o + 1] = c[1];
                dst_c[o + 2] = c[2];
            }
        }
        return PB_OK;
    }
    catch (...)
    {
        SetError("滤波结果写回发生未知异常");
        return PB_ERR_INTERNAL;
    }
}

PB_API void pb_result_release(void* result)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    if (result == nullptr)
        return;
    FilterResult* handle = static_cast<FilterResult*>(result);
    ReleaseWorkspace(handle->workspace);
    delete handle;
}

PB_API int32_t pb_pack_coords_f32(const PclBridgeView* view, int64_t max_valid_points,
                                  const float** ptr, int64_t* count, void** buffer)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (ptr == nullptr || count == nullptr || buffer == nullptr)
        {
            SetError("打包接口的出参指针为空");
            return PB_ERR_NULL_POINTER;
        }
        const int32_t check = ValidateView(view);
        if (check != PB_OK)
            return check;
        if (max_valid_points <= 0)
        {
            SetError("有效点数上限参数非法（必须为正数）");
            return PB_ERR_BAD_PARAM;
        }
        const int64_t total = view->rows * view->cols;
        const size_t reserve = static_cast<size_t>(total > max_valid_points ? max_valid_points : total);
        PackBuffer* pack = AcquirePackBuffer();
        pack->f32.clear();
        pack->f32.reserve(reserve * 3);
        int64_t valid = 0;
        for (int64_t i = 0; i < total; ++i)
        {
            const float* p = CoordAt(*view, i);
            if (!IsValidXYZ(p[0], p[1], p[2]))
                continue;
            if (valid >= max_valid_points)
            {
                ReleasePackBuffer(pack);
                SetError("有效点数超过上限，请先用 93 号「点云采样」下采样");
                return PB_ERR_TOO_LARGE;
            }
            pack->f32.push_back(p[0]);
            pack->f32.push_back(p[1]);
            pack->f32.push_back(p[2]);
            ++valid;
        }
        *ptr = pack->f32.data();
        *count = valid;
        *buffer = pack;
        return PB_OK;
    }
    catch (...)
    {
        SetError("坐标打包发生未知异常");
        return PB_ERR_INTERNAL;
    }
}

PB_API int32_t pb_pack_coords_f64(const PclBridgeView* view, int64_t max_valid_points,
                                  const double** ptr, int64_t* count, void** buffer)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (ptr == nullptr || count == nullptr || buffer == nullptr)
        {
            SetError("打包接口的出参指针为空");
            return PB_ERR_NULL_POINTER;
        }
        const int32_t check = ValidateView(view);
        if (check != PB_OK)
            return check;
        if (max_valid_points <= 0)
        {
            SetError("有效点数上限参数非法（必须为正数）");
            return PB_ERR_BAD_PARAM;
        }
        const int64_t total = view->rows * view->cols;
        const size_t reserve = static_cast<size_t>(total > max_valid_points ? max_valid_points : total);
        PackBuffer* pack = AcquirePackBuffer();
        pack->f64.clear();
        pack->f64.reserve(reserve * 3);
        int64_t valid = 0;
        for (int64_t i = 0; i < total; ++i)
        {
            const float* p = CoordAt(*view, i);
            if (!IsValidXYZ(p[0], p[1], p[2]))
                continue;
            if (valid >= max_valid_points)
            {
                ReleasePackBuffer(pack);
                SetError("有效点数超过上限，请先用 93 号「点云采样」下采样");
                return PB_ERR_TOO_LARGE;
            }
            pack->f64.push_back(static_cast<double>(p[0]));
            pack->f64.push_back(static_cast<double>(p[1]));
            pack->f64.push_back(static_cast<double>(p[2]));
            ++valid;
        }
        *ptr = pack->f64.data();
        *count = valid;
        *buffer = pack;
        return PB_OK;
    }
    catch (...)
    {
        SetError("坐标打包发生未知异常");
        return PB_ERR_INTERNAL;
    }
}

PB_API int32_t pb_pack_colors_u8(const PclBridgeView* view, int64_t max_valid_points,
                                 const unsigned char** ptr, int64_t* count, void** buffer)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (ptr == nullptr || count == nullptr || buffer == nullptr)
        {
            SetError("打包接口的出参指针为空");
            return PB_ERR_NULL_POINTER;
        }
        if (view->colors == nullptr)
        {
            SetError("点云视图不带颜色矩阵，无法打包颜色");
            return PB_ERR_BAD_VIEW;
        }
        const int32_t check = ValidateView(view);
        if (check != PB_OK)
            return check;
        if (max_valid_points <= 0)
        {
            SetError("有效点数上限参数非法（必须为正数）");
            return PB_ERR_BAD_PARAM;
        }
        const int64_t total = view->rows * view->cols;
        const size_t reserve = static_cast<size_t>(total > max_valid_points ? max_valid_points : total);
        PackBuffer* pack = AcquirePackBuffer();
        pack->u8.clear();
        pack->u8.reserve(reserve * 3);
        int64_t valid = 0;
        for (int64_t i = 0; i < total; ++i)
        {
            const float* p = CoordAt(*view, i);
            if (!IsValidXYZ(p[0], p[1], p[2]))
                continue;
            if (valid >= max_valid_points)
            {
                ReleasePackBuffer(pack);
                SetError("有效点数超过上限，请先用 93 号「点云采样」下采样");
                return PB_ERR_TOO_LARGE;
            }
            const unsigned char* c = ColorAt(*view, i);
            pack->u8.push_back(c[0]);
            pack->u8.push_back(c[1]);
            pack->u8.push_back(c[2]);
            ++valid;
        }
        *ptr = pack->u8.data();
        *count = valid;
        *buffer = pack;
        return PB_OK;
    }
    catch (...)
    {
        SetError("颜色打包发生未知异常");
        return PB_ERR_INTERNAL;
    }
}

PB_API void pb_buffer_release(void* buffer)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    if (buffer == nullptr)
        return;
    ReleasePackBuffer(static_cast<PackBuffer*>(buffer));
}

// ---------------------------------------------------------------------------
// KD-Tree 批量最近邻
// ---------------------------------------------------------------------------

PB_API int32_t pb_kdtree_create(const float* xyz, int64_t count, void** tree)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (xyz == nullptr || tree == nullptr)
        {
            SetError("KD-Tree 创建接口的入参为空");
            return PB_ERR_NULL_POINTER;
        }
        if (count <= 0)
        {
            SetError("KD-Tree 创建接口的点数非法（必须为正数）");
            return PB_ERR_BAD_PARAM;
        }
        TreeHandle* handle = AcquireTree();
        handle->cloud.reset(new pcl::PointCloud<pcl::PointXYZ>());
        handle->cloud->resize(static_cast<size_t>(count));
        handle->cloud->is_dense = true;
        handle->cloud->width = static_cast<uint32_t>(count);
        handle->cloud->height = 1;
        for (int64_t i = 0; i < count; ++i)
        {
            const int64_t o = i * 3;
            (*handle->cloud)[static_cast<size_t>(i)].x = xyz[o];
            (*handle->cloud)[static_cast<size_t>(i)].y = xyz[o + 1];
            (*handle->cloud)[static_cast<size_t>(i)].z = xyz[o + 2];
        }
        handle->tree.setInputCloud(handle->cloud);
        *tree = handle;
        return PB_OK;
    }
    catch (const std::exception& ex)
    {
        SetError(std::string("KD-Tree 构建失败：") + ex.what());
        return PB_ERR_INTERNAL;
    }
    catch (...)
    {
        SetError("KD-Tree 构建失败（未知错误）");
        return PB_ERR_INTERNAL;
    }
}

PB_API int32_t pb_kdtree_query_batch(void* tree, const float* queries, int64_t query_count,
                                     int32_t k, int32_t* out_indices, float* out_sqdist)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (tree == nullptr || queries == nullptr || out_indices == nullptr || out_sqdist == nullptr)
        {
            SetError("KD-Tree 查询接口的入参为空");
            return PB_ERR_NULL_POINTER;
        }
        if (query_count <= 0 || k <= 0)
        {
            SetError("KD-Tree 查询接口的点数或 k 非法（必须为正数）");
            return PB_ERR_BAD_PARAM;
        }
        TreeHandle* handle = static_cast<TreeHandle*>(tree);
        const int64_t slots = query_count * static_cast<int64_t>(k);
        // 查询结果先填满"未找到"哨兵，部分查询失败时剩余槽位保持哨兵
        for (int64_t i = 0; i < slots; ++i)
        {
            out_indices[i] = -1;
            out_sqdist[i] = FLT_MAX;
        }
        // 每个查询写入独立的 [i*k, (i+1)*k) 槽位，按块并行且顺序与串行版本一致。
        // KdTreeFLANN::nearestKSearch 为 const 只读查询，PCL 自身的 OpenMP 路径
        // 也是并行调用同一接口，线程安全由 PCL/FLANN 保证。
        ParallelFor(query_count, [&](int64_t begin, int64_t end)
                    {
                        std::vector<int> indices(static_cast<size_t>(k), -1);
                        std::vector<float> distances(static_cast<size_t>(k), 0.0f);
                        for (int64_t i = begin; i < end; ++i)
                        {
                            const int64_t o = i * 3;
                            const float qx = queries[o];
                            const float qy = queries[o + 1];
                            const float qz = queries[o + 2];
                            if (!IsValidXYZ(qx, qy, qz))
                                continue;   // 哨兵已填
                            pcl::PointXYZ query;
                            query.x = qx;
                            query.y = qy;
                            query.z = qz;
                            const size_t found = handle->tree.nearestKSearch(
                                query, static_cast<unsigned int>(k), indices, distances);
                            const int64_t slot = i * static_cast<int64_t>(k);
                            for (size_t j = 0; j < static_cast<size_t>(k); ++j)
                            {
                                out_indices[slot + static_cast<int64_t>(j)] =
                                    j < found ? indices[j] : -1;
                                out_sqdist[slot + static_cast<int64_t>(j)] =
                                    j < found ? distances[j] : FLT_MAX;
                            }
                        }
                    });
        return PB_OK;
    }
    catch (const std::exception& ex)
    {
        SetError(std::string("KD-Tree 批量查询失败：") + ex.what());
        return PB_ERR_INTERNAL;
    }
    catch (...)
    {
        SetError("KD-Tree 批量查询失败（未知错误）");
        return PB_ERR_INTERNAL;
    }
}

PB_API void pb_kdtree_release(void* tree)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    if (tree == nullptr)
        return;
    ReleaseTree(static_cast<TreeHandle*>(tree));
}

// ---------------------------------------------------------------------------
// RANSAC 拟合（ABI 2）
// ---------------------------------------------------------------------------

PB_API int32_t pb_fit_plane(const PclBridgeView* view, double distance_threshold, int32_t max_iterations,
                            int32_t min_inliers, int64_t max_valid_points,
                            double* coefficients, int64_t* inlier_count)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (coefficients == nullptr || inlier_count == nullptr)
        {
            SetError("平面拟合接口的出参指针为空");
            return PB_ERR_NULL_POINTER;
        }
        return RunFit(view, max_valid_points, distance_threshold, max_iterations, min_inliers,
                      4, coefficients, inlier_count,
                      [](pcl::PointCloud<pcl::PointXYZ>& cloud)
                          -> pcl::SampleConsensusModel<pcl::PointXYZ>::Ptr
                      {
                          pcl::SampleConsensusModelPlane<pcl::PointXYZ>::Ptr model(
                              new pcl::SampleConsensusModelPlane<pcl::PointXYZ>(NonOwningCloud(cloud), false));
                          return model;
                      });
    }
    catch (...)
    {
        SetError("平面拟合发生未知异常");
        return PB_ERR_INTERNAL;
    }
}

PB_API int32_t pb_fit_sphere(const PclBridgeView* view, double distance_threshold, int32_t max_iterations,
                             int32_t min_inliers, int64_t max_valid_points,
                             double* coefficients, int64_t* inlier_count)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (coefficients == nullptr || inlier_count == nullptr)
        {
            SetError("球拟合接口的出参指针为空");
            return PB_ERR_NULL_POINTER;
        }
        return RunFit(view, max_valid_points, distance_threshold, max_iterations, min_inliers,
                      4, coefficients, inlier_count,
                      [](pcl::PointCloud<pcl::PointXYZ>& cloud)
                          -> pcl::SampleConsensusModel<pcl::PointXYZ>::Ptr
                      {
                          pcl::SampleConsensusModelSphere<pcl::PointXYZ>::Ptr model(
                              new pcl::SampleConsensusModelSphere<pcl::PointXYZ>(NonOwningCloud(cloud), false));
                          return model;
                      });
    }
    catch (...)
    {
        SetError("球拟合发生未知异常");
        return PB_ERR_INTERNAL;
    }
}

PB_API int32_t pb_fit_cylinder(const PclBridgeView* view, double distance_threshold, int32_t max_iterations,
                               int32_t min_inliers, int64_t max_valid_points,
                               double* coefficients, int64_t* inlier_count, double* height)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ClearError();
    try
    {
        if (coefficients == nullptr || inlier_count == nullptr)
        {
            SetError("圆柱拟合接口的出参指针为空");
            return PB_ERR_NULL_POINTER;
        }
        double local_height = 0.0;
        int64_t local_count = 0;
        const int32_t code = RunFit(view, max_valid_points, distance_threshold, max_iterations, min_inliers,
                                    7, coefficients, &local_count,
                                    [](pcl::PointCloud<pcl::PointXYZ>& cloud)
                                        -> pcl::SampleConsensusModel<pcl::PointXYZ>::Ptr
                                    {
                                        //圆柱模型的 PCL 实现必须有法线：对外仍纯 XYZ，
                                        //邻域 PCA 现算伪法线喂给它（第一版不暴露半径上下限，保持 PCL 默认）
                                        pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());
                                        EstimatePseudoNormals(cloud, *normals);
                                        pcl::SampleConsensusModelCylinder<pcl::PointXYZ, pcl::Normal>::Ptr model(
                                            new pcl::SampleConsensusModelCylinder<pcl::PointXYZ, pcl::Normal>(
                                                NonOwningCloud(cloud), false));
                                        model->setInputNormals(normals);
                                        return model;
                                    },
                                    [&local_height](pcl::PointCloud<pcl::PointXYZ>& cloud,
                                                    const pcl::Indices& inliers,
                                                    Eigen::VectorXf& coefficient)
                                    {
                                        //轴向单位化；轴点移到内点轴向范围的中点，高度 = 内点轴向投影极差
                                        Eigen::Vector4f axis(coefficient[3], coefficient[4], coefficient[5], 0.0f);
                                        if (!axis.allFinite() || axis.head<3>().norm() < 1e-12f)
                                            return;
                                        axis.normalize();
                                        Eigen::Vector4f axis_point(coefficient[0], coefficient[1], coefficient[2], 0.0f);
                                        double t_min = 0.0, t_max = 0.0;
                                        bool any = false;
                                        for (const auto& index : inliers)
                                        {
                                            const Eigen::Vector4f p =
                                                cloud[static_cast<size_t>(index)].getVector4fMap();
                                            const double t = static_cast<double>((p - axis_point).dot(axis));
                                            if (!any)
                                            {
                                                t_min = t_max = t;
                                                any = true;
                                                continue;
                                            }
                                            if (t < t_min) t_min = t;
                                            if (t > t_max) t_max = t;
                                        }
                                        if (!any)
                                            return;
                                        axis_point += axis * static_cast<float>((t_min + t_max) / 2.0);
                                        coefficient[0] = axis_point[0];
                                        coefficient[1] = axis_point[1];
                                        coefficient[2] = axis_point[2];
                                        coefficient[3] = axis[0];
                                        coefficient[4] = axis[1];
                                        coefficient[5] = axis[2];
                                        local_height = t_max - t_min;
                                    });
        if (code != PB_OK)
            return code;
        *inlier_count = local_count;
        if (height != nullptr)
            *height = local_count > 0 ? local_height : 0.0;
        return PB_OK;
    }
    catch (...)
    {
        SetError("圆柱拟合发生未知异常");
        return PB_ERR_INTERNAL;
    }
}
