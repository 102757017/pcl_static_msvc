// parallel_check.cpp — 大数据量并行路径语义校验（仅 CI 使用）
//
// 构造 1500 点随机点云（超过桥接层并行阈值），用暴力参考实现核对
// pb_filter_radius / pb_filter_statistical / pb_kdtree_query_batch 的输出，
// 确保 std::thread 并行改写与 PCL 1.15.0 串行语义逐点一致。
// 全部通过输出 PARALLEL_CHECK_OK，否则返回 1。

#include "../pcl_bridge.h"

#include <algorithm>
#include <cmath>
#include <cfloat>
#include <cstdio>
#include <cstring>
#include <limits>
#include <thread>
#include <vector>

static int g_failures = 0;

#define CHECK(cond, msg)                                                       \
    do                                                                         \
    {                                                                          \
        if (!(cond))                                                           \
        {                                                                      \
            std::printf("FAIL: %s (line %d)\n", msg, __LINE__);                \
            ++g_failures;                                                      \
        }                                                                      \
    } while (0)

static const int kTotal = 1500;
static float g_coords[kTotal * 3];
static float g_out[kTotal * 3];

static uint32_t NextRand(uint32_t& state)
{
    state = state * 1664525u + 1013904223u;
    return state;
}

static float NextFloat(uint32_t& state)
{
    return static_cast<float>(NextRand(state) & 0xFFFFFFu) / static_cast<float>(0x1000000u);
}

static inline float SqDist(const float* a, const float* b)
{
    const float dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return dx * dx + dy * dy + dz * dz;
}

static std::vector<int> ValidIndices()
{
    std::vector<int> valid;
    for (int i = 0; i < kTotal; ++i)
    {
        const float* p = g_coords + i * 3;
        if (std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]))
            valid.push_back(i);
    }
    return valid;
}

// 参考：半径滤波（PCL is_dense 分支，mean_k = min_neighbors + 1，nn_dists 为平方距离）
static std::vector<int> RefRadius(const std::vector<int>& valid, double radius, int min_neighbors)
{
    const int mean_k = min_neighbors + 1;
    const float r2 = static_cast<float>(radius) * static_cast<float>(radius);
    std::vector<int> kept;
    for (int idx : valid)
    {
        std::vector<float> dists;
        dists.reserve(valid.size());
        for (int other : valid)
            dists.push_back(SqDist(g_coords + idx * 3, g_coords + other * 3));
        std::nth_element(dists.begin(), dists.begin() + (mean_k - 1), dists.end());
        if (!(r2 < dists[static_cast<size_t>(mean_k - 1)]))
            kept.push_back(idx);
    }
    return kept;
}

// 参考：统计滤波（PCL 算术：sqrt(平方距离) 以 double 累加，转 float；全局样本方差 n-1）
static std::vector<int> RefStatistical(const std::vector<int>& valid, int mean_k, double stddev_mul)
{
    const int searcher_k = mean_k + 1;
    std::vector<float> means(valid.size(), 0.0f);
    for (size_t a = 0; a < valid.size(); ++a)
    {
        std::vector<float> dists;
        dists.reserve(valid.size());
        for (int other : valid)
            dists.push_back(SqDist(g_coords + valid[a] * 3, g_coords + other * 3));
        std::nth_element(dists.begin(), dists.begin() + (searcher_k - 1), dists.end());
        double dist_sum = 0.0;
        for (int k = 1; k < searcher_k; ++k)
            dist_sum += std::sqrt(dists[static_cast<size_t>(k)]);
        means[a] = static_cast<float>(dist_sum / (searcher_k - 1));
    }
    double sum = 0.0, sq_sum = 0.0;
    for (float m : means)
    {
        sum += m;
        sq_sum += static_cast<double>(m) * m;
    }
    const double n = static_cast<double>(valid.size());
    const double mean = sum / n;
    const double variance = (sq_sum - sum * sum / n) / (n - 1.0);
    const double threshold = mean + stddev_mul * std::sqrt(variance);
    std::vector<int> kept;
    for (size_t a = 0; a < valid.size(); ++a)
        if (!(static_cast<double>(means[a]) > threshold))
            kept.push_back(valid[a]);
    return kept;
}

static PclBridgeView MakeView()
{
    PclBridgeView view;
    std::memset(&view, 0, sizeof(view));
    view.coords = g_coords;
    view.rows = kTotal;
    view.cols = 1;
    view.coord_step_bytes = 12;
    return view;
}

static std::vector<int> ReadBack(const void* result, int64_t count)
{
    PclBridgeOutView out;
    std::memset(&out, 0, sizeof(out));
    out.coords = g_out;
    out.coord_step_bytes = 12;
    CHECK(pb_result_write(result, &out) == PB_OK, "pb_result_write");
    std::vector<int> kept;
    for (int64_t i = 0; i < count; ++i)
    {
        const float* p = g_out + i * 3;
        int found = -1;
        for (int j = 0; j < kTotal; ++j)
        {
            const float* q = g_coords + j * 3;
            if (p[0] == q[0] && p[1] == q[1] && p[2] == q[2])
            {
                found = j;
                break;
            }
        }
        CHECK(found >= 0, "written point must match an input point");
        kept.push_back(found);
    }
    return kept;
}

int main()
{
    uint32_t state = 20261230u;
    for (int i = 0; i < kTotal; ++i)
    {
        if (i == 17 || i == 911)
        {
            g_coords[i * 3] = std::numeric_limits<float>::quiet_NaN();
            g_coords[i * 3 + 1] = 0.0f;
            g_coords[i * 3 + 2] = 0.0f;
            continue;
        }
        const float base = (i < kTotal - 60) ? 0.0f : 2.0f; // 末尾少量离群点
        g_coords[i * 3] = base + NextFloat(state) * 0.6f;
        g_coords[i * 3 + 1] = NextFloat(state) * 0.6f;
        g_coords[i * 3 + 2] = NextFloat(state) * 0.6f;
    }
    const std::vector<int> valid = ValidIndices();
    const PclBridgeView view = MakeView();

    // ---- 1. 半径滤波 ----
    {
        const double radius = 0.18;
        const int32_t min_neighbors = 4;
        void* res = nullptr;
        int64_t count = 0;
        CHECK(pb_filter_radius(&view, radius, min_neighbors, kTotal, &res, &count) == PB_OK,
              "pb_filter_radius");
        const std::vector<int> got = ReadBack(res, count);
        const std::vector<int> expected = RefRadius(valid, radius, min_neighbors);
        CHECK(got == expected, "radius filter kept indices must match reference");
        pb_result_release(res);
    }

    // ---- 2. 统计滤波 ----
    {
        const int32_t mean_k = 8;
        const double stddev_mul = 1.1;
        void* res = nullptr;
        int64_t count = 0;
        CHECK(pb_filter_statistical(&view, mean_k, stddev_mul, kTotal, &res, &count) == PB_OK,
              "pb_filter_statistical");
        const std::vector<int> got = ReadBack(res, count);
        const std::vector<int> expected = RefStatistical(valid, mean_k, stddev_mul);
        CHECK(got == expected, "statistical filter kept indices must match reference");
        pb_result_release(res);
    }

    // ---- 3. KD-Tree 批量查询（用打包后的有效点，与 C# 侧调用方式一致）----
    {
        const int32_t k = 5;
        const int64_t n = static_cast<int64_t>(valid.size());
        std::vector<float> packed(static_cast<size_t>(n) * 3);
        for (int64_t i = 0; i < n; ++i)
            std::memcpy(packed.data() + i * 3, g_coords + valid[static_cast<size_t>(i)] * 3, 12);

        void* tree = nullptr;
        CHECK(pb_kdtree_create(packed.data(), n, &tree) == PB_OK, "pb_kdtree_create");
        std::vector<int> out_idx(static_cast<size_t>(n) * static_cast<size_t>(k));
        std::vector<float> out_dist(static_cast<size_t>(n) * static_cast<size_t>(k));
        CHECK(pb_kdtree_query_batch(tree, packed.data(), n, k,
                                    out_idx.data(), out_dist.data()) == PB_OK,
              "pb_kdtree_query_batch");
        for (int64_t i = 0; i < n; ++i)
        {
            const float* q = packed.data() + i * 3;
            std::vector<std::pair<float, int>> dists;
            for (int64_t j = 0; j < n; ++j)
                dists.emplace_back(SqDist(q, packed.data() + j * 3), static_cast<int>(j));
            std::partial_sort(dists.begin(), dists.begin() + k, dists.end());
            for (int j = 0; j < k; ++j)
            {
                const size_t slot = static_cast<size_t>(i) * static_cast<size_t>(k) + static_cast<size_t>(j);
                CHECK(out_idx[slot] == dists[static_cast<size_t>(j)].second,
                      "kdtree neighbor index must match brute force");
                CHECK(std::fabs(out_dist[slot] - dists[static_cast<size_t>(j)].first) <= 1e-5f,
                      "kdtree neighbor distance must match brute force");
            }
        }
        pb_kdtree_release(tree);
    }


    // ---- 4. RANSAC 拟合（ABI 2）：多线程串行化下的结果一致与可复现 ----
    {
        const PclBridgeView v = MakeView();
        double coef_a[4] = { 0, 0, 0, 0 };
        int64_t inliers_a = -1;
        CHECK(pb_fit_plane(&v, 0.3, 1000, 10, kTotal, coef_a, &inliers_a) == PB_OK, "fit_plane single");

        // 并发拟合：桥接层全局互斥串行化——所有线程拿到与单线程一致的结果
        std::vector<std::thread> workers;
        std::vector<int> codes(4, -1);
        std::vector<std::vector<double>> thread_coef(4, std::vector<double>(4, 0.0));
        std::vector<int64_t> thread_inliers(4, -1);
        for (int t = 0; t < 4; ++t)
        {
            workers.emplace_back([&, t]()
            {
                codes[static_cast<size_t>(t)] = pb_fit_plane(&v, 0.3, 1000, 10, kTotal,
                                                             thread_coef[static_cast<size_t>(t)].data(),
                                                             &thread_inliers[static_cast<size_t>(t)]);
            });
        }
        for (auto& w : workers)
            w.join();
        for (int t = 0; t < 4; ++t)
        {
            CHECK(codes[static_cast<size_t>(t)] == PB_OK, "fit_plane concurrent ok");
            CHECK(thread_inliers[static_cast<size_t>(t)] == inliers_a,
                  "fit_plane concurrent inliers match single-thread");
            for (int c = 0; c < 4; ++c)
                CHECK(thread_coef[static_cast<size_t>(t)][static_cast<size_t>(c)] == coef_a[c],
                      "fit_plane concurrent coefficients match single-thread");
        }
    }

    if (g_failures == 0)
        std::printf("PARALLEL_CHECK_OK\n");
    return g_failures == 0 ? 0 : 1;
}
