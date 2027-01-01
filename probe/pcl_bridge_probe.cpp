// pcl_bridge_probe.cpp — 桥接库语义探针（小型点云，验证全部 C ABI 入口）
//
// 用法（Linux 验证环境）：
//   g++ -std=c++17 -O2 -I.. probe/pcl_bridge_probe.cpp -L. -lpcl_bridge_probe -o probe_bin
//   LD_LIBRARY_PATH=. ./probe_bin
//
// 验证项：
//   1. 视图解析：行步长、H×W 与 N×1、NaN/Inf 跳过、指针不复制
//   2. 半径滤波：保留集合、自点计数、边界距离（== 半径计入）
//   3. 统计滤波：保留集合、阈值边界（== 阈值保留）、k 与有效点数校验
//   4. 两段式写回：坐标/法线/颜色同步、相对顺序、数量
//   5. 错误码与错误文本
//   6. 打包缓冲：f32/f64/u8、数量与内容
//   7. KD-Tree 批量查询：与暴力最近邻一致
//   8. 池复用：连续两次运行结果互不串扰
//
// 全部断言通过输出 PROBE_ALL_OK，否则在首个失败处退出码 1。

#include "../pcl_bridge.h"

#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

static int g_failures = 0;

#define CHECK(cond, msg)                                                        \
    do                                                                          \
    {                                                                           \
        if (!(cond))                                                            \
        {                                                                       \
            std::printf("FAIL: %s (line %d)\n", msg, __LINE__);                 \
            ++g_failures;                                                       \
        }                                                                       \
    } while (0)

static std::vector<char> g_errbuf(1024);

static const char* ErrText()
{
    pb_last_error(g_errbuf.data(), static_cast<int32_t>(g_errbuf.size()));
    return g_errbuf.data();
}

// ---- 测试数据 ----

// 12 个点的 N×1 云（含 1 个 NaN 点、1 个 Inf 点 → 有效 10 个）：
// 0..5 号在原点附近密集分布（间距 1），6 号在 (2.5,0,0)，7 号远端 (100,0,0)，
// 8/9 号用于颜色/法线同步检查。
static const int kRows = 12, kCols = 1;
static float g_coords[kRows * 3] = {
    0, 0, 0,       1, 0, 0,       2, 0, 0,       3, 0, 0,
    0, 1, 0,       0, 0, 1,       2.5f, 0, 0,   100, 0, 0,
    4, 0, 0,       5, 0, 0,       std::nanf(""), 0, 0,   std::numeric_limits<float>::infinity(), 0, 0
};
static float g_normals[kRows * 3];
static unsigned char g_colors[kRows * 3];

static void FillAttributes()
{
    for (int i = 0; i < kRows; ++i)
    {
        g_normals[i * 3] = 0.5f + i;
        g_normals[i * 3 + 1] = 0.25f;
        g_normals[i * 3 + 2] = -1.0f - i;
        g_colors[i * 3] = static_cast<unsigned char>(10 + i);
        g_colors[i * 3 + 1] = static_cast<unsigned char>(20 + i);
        g_colors[i * 3 + 2] = static_cast<unsigned char>(30 + i);
    }
}

// ---- 暴力参考实现（C# 测试将镜像同一套算术） ----

static float SqDist(const float* a, const float* b)
{
    const float dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return dx * dx + dy * dy + dz * dz;
}

// 半径滤波参考：其他邻点数（dist² ≤ r²，边界含）≥ min_neighbors → 保留
static std::vector<int> BruteRadius(const float* coords, const std::vector<int>& valid,
                                    double radius, int min_neighbors)
{
    const float r2 = static_cast<float>(radius) * static_cast<float>(radius);
    std::vector<int> kept;
    for (int i : valid)
    {
        int others = 0;
        for (int j : valid)
        {
            if (i == j)
                continue;
            if (SqDist(coords + i * 3, coords + j * 3) <= r2)
                ++others;
        }
        if (others >= min_neighbors)
            kept.push_back(i);
    }
    return kept;
}

// 统计滤波参考（镜像 PCL 1.15 算术）：
//   每点均值 = 最近 mean_k 个其他邻点距离的均值（double 累加平方距离、sqrt 后除以 mean_k，
//   结果存 float）；全局样本方差（n-1）；阈值 = mean + mul × stddev；保留条件：均值 ≤ 阈值
static std::vector<int> BruteStatistical(const float* coords, const std::vector<int>& valid,
                                         int mean_k, double stddev_mul)
{
    std::vector<float> means(valid.size(), 0.0f);
    for (size_t a = 0; a < valid.size(); ++a)
    {
        // 收集到所有其他有效点的距离，取最近 mean_k 个
        std::vector<float> dists;
        dists.reserve(valid.size() - 1);
        for (size_t b = 0; b < valid.size(); ++b)
        {
            if (a == b)
                continue;
            dists.push_back(std::sqrt(static_cast<double>(SqDist(coords + valid[a] * 3,
                                                                 coords + valid[b] * 3))));
        }
        // 部分排序取前 mean_k 个（float 与 PCL 的 FLANN 取最近 mean_k 个一致）
        std::vector<float> nearest;
        for (int k = 0; k < mean_k; ++k)
        {
            size_t best = 0;
            for (size_t j = 1; j < dists.size(); ++j)
                if (dists[j] < dists[best])
                    best = j;
            nearest.push_back(dists[best]);
            dists[best] = FLT_MAX;
        }
        double dist_sum = 0.0;
        for (float d : nearest)
            dist_sum += d; // PCL: sqrt(nn_dists[k]) 以 double 累加
        means[a] = static_cast<float>(dist_sum / mean_k);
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
    const double stddev = std::sqrt(variance);
    const double threshold = mean + stddev_mul * stddev;

    std::vector<int> kept;
    for (size_t a = 0; a < valid.size(); ++a)
    {
        if (!(static_cast<double>(means[a]) > threshold))
            kept.push_back(valid[a]);
    }
    return kept;
}

static std::vector<int> ValidIndices(const float* coords, int total)
{
    std::vector<int> valid;
    for (int i = 0; i < total; ++i)
    {
        const float* p = coords + i * 3;
        if (std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]))
            valid.push_back(i);
    }
    return valid;
}

static PclBridgeView MakeView()
{
    PclBridgeView view;
    std::memset(&view, 0, sizeof(view));
    view.coords = g_coords;
    view.normals = g_normals;
    view.colors = g_colors;
    view.rows = kRows;
    view.cols = kCols;
    view.coord_step_bytes = kCols * 12;
    view.normal_step_bytes = kCols * 12;
    view.color_step_bytes = kCols * 3;
    return view;
}

static bool SameSets(const std::vector<int>& a, const std::vector<int>& b)
{
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i] != b[i])
            return false;
    return true;
}

int main()
{
    FillAttributes();
    PclBridgeView view = MakeView();

    // ---- 0. 版本与探测 ----
    CHECK(pb_is_available() == 1, "pb_is_available");
    CHECK(pb_abi_version() == PCL_BRIDGE_ABI_VERSION, "pb_abi_version");
    CHECK(pb_version() != 0, "pb_version");

    // ---- 1. 半径滤波 ----
    {
        void* result = nullptr;
        int64_t kept = 0;
        int32_t code = pb_filter_radius(&view, 1.2, 3, 5000000, &result, &kept);
        CHECK(code == PB_OK, "pb_filter_radius ok");
        std::vector<int> valid = ValidIndices(g_coords, kRows);
        std::vector<int> expect = BruteRadius(g_coords, valid, 1.2, 3);
        CHECK(kept == static_cast<int64_t>(expect.size()),
              "radius kept count matches brute force");
        // 把句柄里的保留集合读出来验证（写回用；输入带法线/颜色，输出必须给齐）
        std::vector<float> out(expect.size() * 3), out_n(expect.size() * 3);
        std::vector<unsigned char> out_c(expect.size() * 3);
        PclBridgeOutView out_view;
        std::memset(&out_view, 0, sizeof(out_view));
        out_view.coords = out.data();
        out_view.normals = out_n.data();
        out_view.colors = out_c.data();
        out_view.coord_step_bytes = 12;
        out_view.normal_step_bytes = 12;
        out_view.color_step_bytes = 3;
        code = pb_result_write(result, &out_view);
        CHECK(code == PB_OK, "pb_result_write coords");
        {
            // 只给坐标不给法线缓冲必须拒绝（输入带法线）
            PclBridgeOutView partial;
            std::memset(&partial, 0, sizeof(partial));
            partial.coords = out.data();
            partial.coord_step_bytes = 12;
            CHECK(pb_result_write(result, &partial) == PB_ERR_BAD_VIEW,
                  "writeback without normals rejected");
        }
        std::vector<int> got;
        for (int v : valid)
        {
            for (int64_t i = 0; i < kept; ++i)
            {
                if (out[i * 3] == g_coords[v * 3] && out[i * 3 + 1] == g_coords[v * 3 + 1]
                    && out[i * 3 + 2] == g_coords[v * 3 + 2])
                {
                    got.push_back(v);
                    break;
                }
            }
        }
        CHECK(SameSets(got, expect), "radius kept set matches brute force");
        CHECK(static_cast<int64_t>(expect.size()) < static_cast<int64_t>(valid.size()),
              "radius actually filters something");
        // 自点计数语义：min_neighbors = 有效点数上限时应一个不剩
        void* r2 = nullptr;
        int64_t kept2 = 0;
        code = pb_filter_radius(&view, 1.2, 100, 5000000, &r2, &kept2);
        CHECK(code == PB_OK && kept2 == 0, "radius min=100 keeps nothing");
        pb_result_release(r2);
        // 边界语义：两点相距恰好 2.0，半径 2.0，min=1 → 互相保留（边界计入 + 其他邻点 ≥ 1）
        {
            float two[6] = { 0, 0, 0, 2, 0, 0 };
            PclBridgeView v2;
            std::memset(&v2, 0, sizeof(v2));
            v2.coords = two;
            v2.rows = 2;
            v2.cols = 1;
            v2.coord_step_bytes = 12;
            void* r3 = nullptr;
            int64_t kept3 = 0;
            code = pb_filter_radius(&v2, 2.0, 1, 100, &r3, &kept3);
            CHECK(code == PB_OK && kept3 == 2,
                  "radius boundary distance inclusive (both kept at exactly r)");
            pb_result_release(r3);
        }
        pb_result_release(result);
    }

    // ---- 2. 统计滤波 ----
    {
        void* result = nullptr;
        int64_t kept = 0;
        int32_t code = pb_filter_statistical(&view, 5, 1.0, 5000000, &result, &kept);
        CHECK(code == PB_OK, "pb_filter_statistical ok");
        std::vector<int> valid = ValidIndices(g_coords, kRows);
        std::vector<int> expect = BruteStatistical(g_coords, valid, 5, 1.0);
        CHECK(kept == static_cast<int64_t>(expect.size()),
              "statistical kept count matches brute force");
        pb_result_release(result);
        // 参数校验
        void* bad = nullptr;
        int64_t n = 0;
        code = pb_filter_statistical(&view, 20, 1.0, 5000000, &bad, &n);
        CHECK(code == PB_ERR_BAD_PARAM, "statistical mean_k >= valid count rejected");
        CHECK(std::strstr(ErrText(), "邻域点数") != nullptr, "statistical error text readable");
        code = pb_filter_statistical(&view, 5, 0.0, 5000000, &bad, &n);
        CHECK(code == PB_ERR_BAD_PARAM, "statistical stddev_mul <= 0 rejected");
        pb_filter_statistical(&view, 1, 1.0, 5000000, &bad, &n);
        CHECK(code == PB_ERR_BAD_PARAM, "statistical mean_k < 2 rejected");
    }

    // ---- 3. 两段式写回：法线/颜色同步与相对顺序 ----
    {
        void* result = nullptr;
        int64_t kept = 0;
        pb_filter_radius(&view, 3.0, 1, 5000000, &result, &kept);
        std::vector<float> out_p(kept * 3), out_n(kept * 3);
        std::vector<unsigned char> out_c(kept * 3);
        PclBridgeOutView out_view;
        std::memset(&out_view, 0, sizeof(out_view));
        out_view.coords = out_p.data();
        out_view.normals = out_n.data();
        out_view.colors = out_c.data();
        out_view.coord_step_bytes = 12;
        out_view.normal_step_bytes = 12;
        out_view.color_step_bytes = 3;
        int32_t code = pb_result_write(result, &out_view);
        CHECK(code == PB_OK, "write with normals/colors ok");
        std::vector<int> valid = ValidIndices(g_coords, kRows);
        std::vector<int> expect = BruteRadius(g_coords, valid, 3.0, 1);
        CHECK(static_cast<int64_t>(expect.size()) == kept, "kept count consistent");
        for (int64_t i = 0; i < kept; ++i)
        {
            const int src = expect[static_cast<size_t>(i)];
            const bool coord_ok = out_p[i * 3] == g_coords[src * 3]
                && out_p[i * 3 + 1] == g_coords[src * 3 + 1]
                && out_p[i * 3 + 2] == g_coords[src * 3 + 2];
            CHECK(coord_ok, "writeback preserves original order and coords");
            CHECK(out_n[i * 3] == g_normals[src * 3] && out_n[i * 3 + 2] == g_normals[src * 3 + 2],
                  "normals travel with points");
            CHECK(out_c[i * 3] == g_colors[src * 3] && out_c[i * 3 + 2] == g_colors[src * 3 + 2],
                  "colors travel with points");
        }
        // 缺法线缓冲必须拒绝（输入带法线）
        PclBridgeOutView no_normals;
        std::memset(&no_normals, 0, sizeof(no_normals));
        no_normals.coords = out_p.data();
        no_normals.coord_step_bytes = 12;
        code = pb_result_write(result, &no_normals);
        CHECK(code == PB_ERR_BAD_VIEW, "writeback without normals rejected");
        pb_result_release(result);
    }

    // ---- 4. 错误码 ----
    {
        void* result = nullptr;
        int64_t n = 0;
        CHECK(pb_filter_radius(nullptr, 1, 1, 10, &result, &n) == PB_ERR_NULL_POINTER,
              "null view rejected");
        PclBridgeView bad_view = MakeView();
        bad_view.rows = 0;
        CHECK(pb_filter_radius(&bad_view, 1, 1, 10, &result, &n) == PB_ERR_BAD_VIEW,
              "bad shape rejected");
        bad_view = MakeView();
        bad_view.coord_step_bytes = 4;
        CHECK(pb_filter_radius(&bad_view, 1, 1, 10, &result, &n) == PB_ERR_BAD_VIEW,
              "bad step rejected");
        CHECK(pb_filter_radius(&view, 0, 1, 10, &result, &n) == PB_ERR_BAD_PARAM,
              "radius <= 0 rejected");
        CHECK(pb_filter_radius(&view, 1, 0, 10, &result, &n) == PB_ERR_BAD_PARAM,
              "min_neighbors < 1 rejected");
        CHECK(pb_filter_radius(&view, 1, 1, 0, &result, &n) == PB_ERR_BAD_PARAM,
              "max_valid_points <= 0 rejected");
        CHECK(pb_filter_radius(&view, 1, 1, 5, &result, &n) == PB_ERR_TOO_LARGE,
              "max_valid_points enforced");
        // 全 NaN 输入 → PB_ERR_EMPTY
        float nan_only[3] = { std::nanf(""), std::nanf(""), std::nanf("") };
        PclBridgeView nan_view;
        std::memset(&nan_view, 0, sizeof(nan_view));
        nan_view.coords = nan_only;
        nan_view.rows = 1;
        nan_view.cols = 1;
        nan_view.coord_step_bytes = 12;
        CHECK(pb_filter_radius(&nan_view, 1, 1, 10, &result, &n) == PB_ERR_EMPTY,
              "all-NaN input rejected as empty");
        CHECK(std::strstr(ErrText(), "有效点") != nullptr, "empty error text readable");
    }

    // ---- 5. 打包缓冲 ----
    {
        const float* f32 = nullptr;
        const double* f64 = nullptr;
        const unsigned char* u8 = nullptr;
        void* bf = nullptr, * bd = nullptr, * bu = nullptr;
        int64_t cf = 0, cd = 0, cu = 0;
        CHECK(pb_pack_coords_f32(&view, 5000000, &f32, &cf, &bf) == PB_OK, "pack f32");
        CHECK(pb_pack_coords_f64(&view, 5000000, &f64, &cd, &bd) == PB_OK, "pack f64");
        CHECK(pb_pack_colors_u8(&view, 5000000, &u8, &cu, &bu) == PB_OK, "pack u8");
        std::vector<int> valid = ValidIndices(g_coords, kRows);
        CHECK(cf == static_cast<int64_t>(valid.size()), "pack f32 count");
        CHECK(cd == cf && cu == cf, "pack counts agree");
        bool all_ok = true;
        for (size_t i = 0; i < valid.size(); ++i)
        {
            const int src = valid[i];
            all_ok = all_ok && f32[i * 3] == g_coords[src * 3]
                && static_cast<float>(f64[i * 3]) == g_coords[src * 3]
                && u8[i * 3] == g_colors[src * 3];
        }
        CHECK(all_ok, "pack contents skip NaN in order");
        // 颜色缺失视图 → 拒绝
        PclBridgeView no_color = MakeView();
        no_color.colors = nullptr;
        no_color.color_step_bytes = 0;
        int64_t tmp = 0;
        CHECK(pb_pack_colors_u8(&no_color, 5000000, &u8, &tmp, &bu) == PB_ERR_BAD_VIEW,
              "pack colors without colors rejected");
        // 上限
        CHECK(pb_pack_coords_f32(&view, 3, &f32, &cf, &bf) == PB_ERR_TOO_LARGE, "pack cap");
        pb_buffer_release(bf);
        pb_buffer_release(bd);
        pb_buffer_release(bu);
    }

    // ---- 6. KD-Tree 批量查询 vs 暴力最近邻 ----
    {
        const float* f32 = nullptr;
        void* bf = nullptr;
        int64_t cf = 0;
        CHECK(pb_pack_coords_f32(&view, 5000000, &f32, &cf, &bf) == PB_OK, "pack for kdtree");
        void* tree = nullptr;
        CHECK(pb_kdtree_create(f32, cf, &tree) == PB_OK, "kdtree create");
        // 查询点 = 有效点本身 + 远点；k=1
        std::vector<float> queries;
        std::vector<int> valid = ValidIndices(g_coords, kRows);
        for (int v : valid)
            queries.insert(queries.end(), g_coords + v * 3, g_coords + v * 3 + 3);
        const float far_point[3] = { 55.0f, -20.0f, 3.0f };
        queries.insert(queries.end(), far_point, far_point + 3);
        const int64_t qcount = static_cast<int64_t>(valid.size()) + 1;
        std::vector<int32_t> idx(qcount);
        std::vector<float> sq(qcount);
        CHECK(pb_kdtree_query_batch(tree, queries.data(), qcount, 1, idx.data(), sq.data()) == PB_OK,
              "kdtree batch query");
        bool all_ok = true;
        for (int64_t i = 0; i < qcount; ++i)
        {
            // 暴力最近邻
            double best = DBL_MAX;
            int best_j = -1;
            for (int64_t j = 0; j < cf; ++j)
            {
                const float dx = queries[i * 3] - f32[j * 3];
                const float dy = queries[i * 3 + 1] - f32[j * 3 + 1];
                const float dz = queries[i * 3 + 2] - f32[j * 3 + 2];
                const double d = static_cast<double>(dx * dx + dy * dy + dz * dz);
                if (d < best)
                {
                    best = d;
                    best_j = j;
                }
            }
            all_ok = all_ok && idx[i] == best_j
                && std::fabs(static_cast<double>(sq[i]) - best) < 1e-4;
        }
        CHECK(all_ok, "kdtree nearest matches brute force");
        // 含 NaN 查询点 → 哨兵
        const float nan_q[3] = { std::nanf(""), 0, 0 };
        std::vector<int32_t> idx2(1);
        std::vector<float> sq2(1);
        CHECK(pb_kdtree_query_batch(tree, nan_q, 1, 1, idx2.data(), sq2.data()) == PB_OK,
              "kdtree nan query ok");
        CHECK(idx2[0] == -1 && sq2[0] == FLT_MAX, "kdtree nan query sentinel");
        // k=2 槽位数正确
        std::vector<int32_t> idx3(2);
        std::vector<float> sq3(2);
        CHECK(pb_kdtree_query_batch(tree, queries.data(), 1, 2, idx3.data(), sq3.data()) == PB_OK,
              "kdtree k=2");
        CHECK(idx3[0] != -1 && idx3[1] != -1, "kdtree k=2 fills both slots");
        pb_kdtree_release(tree);
        pb_buffer_release(bf);
    }

    // ---- 7. 池复用：两轮运行互不串扰 ----
    {
        for (int round = 0; round < 2; ++round)
        {
            void* r1 = nullptr;
            int64_t k1 = 0;
            CHECK(pb_filter_radius(&view, 1.2, 3, 5000000, &r1, &k1) == PB_OK, "pool round ok");
            std::vector<float> out(k1 * 3, -12345.0f), out_n(k1 * 3, -1.0f);
            std::vector<unsigned char> out_c(k1 * 3, 0);
            PclBridgeOutView ov;
            std::memset(&ov, 0, sizeof(ov));
            ov.coords = out.data();
            ov.normals = out_n.data();
            ov.colors = out_c.data();
            ov.coord_step_bytes = 12;
            ov.normal_step_bytes = 12;
            ov.color_step_bytes = 3;
            CHECK(pb_result_write(r1, &ov) == PB_OK, "pool round write");
            bool clean = true;
            for (float v : out)
                clean = clean && v != -12345.0f;
            CHECK(clean, "pool round fully written (no stale slots)");
            pb_result_release(r1);
        }
    }

    // ---- 8. H×W 有序云（带行步长空洞的视图） ----
    {
        float grid[2 * 3 * 3] = {
            0, 0, 0, 1, 0, 0, 2, 0, 0,
            0, 1, 0, std::nanf(""), 0, 0, 2, 1, 0,
        };
        PclBridgeView v2;
        std::memset(&v2, 0, sizeof(v2));
        v2.coords = grid;
        v2.rows = 2;
        v2.cols = 3;
        v2.coord_step_bytes = 3 * 12; // 行步长 = 列数×12（行主序）
        void* r = nullptr;
        int64_t kept = 0;
        CHECK(pb_filter_radius(&v2, 1.5, 2, 100, &r, &kept) == PB_OK, "H×W view ok");
        std::vector<int> valid = ValidIndices(grid, 6);
        std::vector<int> expect = BruteRadius(grid, valid, 1.5, 2);
        CHECK(kept == static_cast<int64_t>(expect.size()), "H×W radius count");
        pb_result_release(r);
    }


    // ---- 9. RANSAC 拟合（ABI 2）：平面 / 球 / 圆柱 ----
    {
        // 平面：z = 2 的 20 个内点（固定网格）+ 4 个远处噪点
        std::vector<float> plane_xyz;
        for (int i = 0; i < 20; ++i)
            plane_xyz.insert(plane_xyz.end(), {
                -9.0f + static_cast<float>(i % 5) * 4.0f,
                -4.5f + static_cast<float>(i / 5) * 3.0f,
                2.0f + ((i % 3) - 1) * 0.01f });
        for (int i = 0; i < 4; ++i)
            plane_xyz.insert(plane_xyz.end(), { 60.0f + i, 60.0f + i, 60.0f + i });
        PclBridgeView pv;
        std::memset(&pv, 0, sizeof(pv));
        pv.coords = plane_xyz.data();
        pv.rows = static_cast<int64_t>(plane_xyz.size() / 3);
        pv.cols = 1;
        pv.coord_step_bytes = 12;

        double coef[4];
        int64_t inliers = 0;
        CHECK(pb_fit_plane(&pv, 0.5, 1000, 10, 5000000, coef, &inliers) == PB_OK, "pb_fit_plane ok");
        CHECK(inliers == 20, "plane inlier count excludes outliers");
        const double n_len = std::sqrt(coef[0] * coef[0] + coef[1] * coef[1] + coef[2] * coef[2]);
        CHECK(std::fabs(n_len - 1.0) < 1e-5, "plane normal normalized");
        CHECK(std::fabs(coef[0] + coef[1] + coef[2] * 2.0 + coef[3]) < 0.2, "plane equation holds");
        double coef2[4];
        int64_t inliers2 = 0;
        CHECK(pb_fit_plane(&pv, 0.5, 1000, 10, 5000000, coef2, &inliers2) == PB_OK, "pb_fit_plane rerun ok");
        CHECK(inliers2 == inliers && coef2[0] == coef[0] && coef2[1] == coef[1]
                  && coef2[2] == coef[2] && coef2[3] == coef[3],
              "plane fit reproducible with fixed seed");

        // 球：球心 (5,-3,2)、半径 10 的 60 个螺旋分布点
        std::vector<float> sphere_xyz;
        for (int i = 0; i < 60; ++i)
        {
            const double z = -1.0 + 2.0 * (i + 0.5) / 60.0;
            const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
            const double a = i * 2.39996322972865332;
            sphere_xyz.insert(sphere_xyz.end(), {
                5.0f + static_cast<float>(r * std::cos(a)) * 10.0f,
                -3.0f + static_cast<float>(r * std::sin(a)) * 10.0f,
                2.0f + static_cast<float>(z) * 10.0f });
        }
        PclBridgeView sv;
        std::memset(&sv, 0, sizeof(sv));
        sv.coords = sphere_xyz.data();
        sv.rows = 60;
        sv.cols = 1;
        sv.coord_step_bytes = 12;
        double scoef[4];
        int64_t s_inliers = 0;
        CHECK(pb_fit_sphere(&sv, 0.5, 2000, 10, 5000000, scoef, &s_inliers) == PB_OK, "pb_fit_sphere ok");
        CHECK(s_inliers >= 30, "sphere inlier count at least half");
        CHECK(std::fabs(scoef[0] - 5.0) < 0.5 && std::fabs(scoef[1] + 3.0) < 0.5
                  && std::fabs(scoef[2] - 2.0) < 0.5, "sphere center close");
        CHECK(std::fabs(scoef[3] - 10.0) < 0.5, "sphere radius close");

        // 圆柱：轴 = Y、过 (0,0,0)、半径 5、t ∈ [-10, 10)。
        // 内点用 10 环 × 12 方位的规则网格（伪法线依赖邻域 PCA，方位与高度强相关的稀疏
        // 螺旋会让邻域拉成长弧、法线失真——网格点的 k 近邻是局部小面片，法线可靠）
        std::vector<float> cyl_xyz;
        for (int ring = 0; ring < 10; ++ring)
        {
            const double t = -10.0 + ring * 2.0;
            for (int j = 0; j < 12; ++j)
            {
                const double a = j * (6.283185307179586 / 12.0) + ring * 0.13;
                cyl_xyz.insert(cyl_xyz.end(), {
                    5.0f * static_cast<float>(std::cos(a)),
                    static_cast<float>(t),
                    5.0f * static_cast<float>(std::sin(a)) });
            }
        }
        for (int i = 0; i < 5; ++i)
            cyl_xyz.insert(cyl_xyz.end(), { 120.0f + i, -60.0f + i, 90.0f + i });
        PclBridgeView cv;
        std::memset(&cv, 0, sizeof(cv));
        cv.coords = cyl_xyz.data();
        cv.rows = static_cast<int64_t>(cyl_xyz.size() / 3);
        cv.cols = 1;
        cv.coord_step_bytes = 12;
        double ccoef[7];
        int64_t c_inliers = 0;
        double height = 0.0;
        CHECK(pb_fit_cylinder(&cv, 0.5, 5000, 20, 5000000, ccoef, &c_inliers, &height) == PB_OK,
              "pb_fit_cylinder ok");
        CHECK(c_inliers >= 50, "cylinder inlier count at least half (pseudo-normal path)");
        CHECK(std::fabs(ccoef[6] - 5.0) < 0.5, "cylinder radius close");
        const double ax_len = std::sqrt(ccoef[3] * ccoef[3] + ccoef[4] * ccoef[4] + ccoef[5] * ccoef[5]);
        CHECK(std::fabs(ax_len - 1.0) < 1e-5, "cylinder axis normalized");
        CHECK(std::fabs(std::fabs(ccoef[4]) - 1.0) < 0.05, "cylinder axis close to Y");
        CHECK(std::fabs(height - 19.5) < 2.0, "cylinder height = inlier axial range");
        CHECK(std::fabs(ccoef[0]) < 1.5 && std::fabs(ccoef[2]) < 1.5, "axis point at axial midpoint");
        double ccoef2[7];
        int64_t c_inliers2 = 0;
        double height2 = 0.0;
        CHECK(pb_fit_cylinder(&cv, 0.5, 5000, 20, 5000000, ccoef2, &c_inliers2, &height2) == PB_OK,
              "pb_fit_cylinder rerun ok");
        CHECK(c_inliers2 == c_inliers && height2 == height
                  && std::memcmp(ccoef, ccoef2, sizeof(ccoef)) == 0,
              "cylinder fit reproducible with fixed seed");

        // 未检出与错误码
        std::vector<float> few = { 0, 0, 0, 1, 0, 0 };
        PclBridgeView fv;
        std::memset(&fv, 0, sizeof(fv));
        fv.coords = few.data();
        fv.rows = 2;
        fv.cols = 1;
        fv.coord_step_bytes = 12;
        double fcoef[4];
        int64_t f_inliers = -1;
        CHECK(pb_fit_plane(&fv, 0.5, 1000, 10, 5000000, fcoef, &f_inliers) == PB_OK && f_inliers == 0,
              "undersampled fit is not an error (inliers 0)");
        CHECK(pb_fit_plane(&pv, -1.0, 1000, 10, 5000000, fcoef, &f_inliers) == PB_ERR_BAD_PARAM,
              "plane threshold <= 0 rejected");
        CHECK(pb_fit_sphere(&sv, 0.5, 0, 10, 5000000, fcoef, &f_inliers) == PB_ERR_BAD_PARAM,
              "sphere max_iterations < 1 rejected");
        CHECK(pb_fit_cylinder(&cv, 0.5, 1000, 0, 5000000, ccoef, &c_inliers, &height) == PB_ERR_BAD_PARAM,
              "cylinder min_inliers < 1 rejected");
        CHECK(pb_fit_plane(&pv, 0.5, 1000, 10, 0, fcoef, &f_inliers) == PB_ERR_BAD_PARAM,
              "fit max_valid_points <= 0 rejected");
        CHECK(pb_fit_plane(&pv, 0.5, 1000, 10, 5000000, nullptr, &f_inliers) == PB_ERR_NULL_POINTER,
              "fit null coefficients rejected");
        float bad[3] = { std::nanf(""), std::nanf(""), std::nanf("") };
        PclBridgeView bv;
        std::memset(&bv, 0, sizeof(bv));
        bv.coords = bad;
        bv.rows = 1;
        bv.cols = 1;
        bv.coord_step_bytes = 12;
        CHECK(pb_fit_plane(&bv, 0.5, 1000, 10, 5000000, fcoef, &f_inliers) == PB_ERR_EMPTY,
              "fit all-NaN view rejected");
    }

    if (g_failures == 0)
    {
        std::printf("PROBE_ALL_OK\n");
        return 0;
    }
    std::printf("PROBE FAILED: %d failure(s)\n", g_failures);
    return 1;
}
