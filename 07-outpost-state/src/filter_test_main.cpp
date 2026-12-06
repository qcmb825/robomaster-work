// 距离滤波定量测试（题目第四节第 2 条）
//
// 序列：n=0..600，t=n/100；reference_m = 2.50 (n<200) / 3.00 (n>=200)
//       observed_m = reference + 0.02 sin(6*pi*t) + 0.01 sin(34*pi*t)
//       仅 n=150 额外 +0.40 m
//
// 指标：
//   ① 稳定段 MAE（n=0..99 与 n=300..399）分别低于原始
//   ② 异常点误差（n=150）低于原始
//   ③ 阶跃响应延迟 <= 0.25 s
//
// 用法：filter_test [--alpha A] [--median W]

#include "distance_filter.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

int main(int argc, char **argv) {
    filtering::DistanceFilter::Params params;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--alpha" && i + 1 < argc) params.alpha = std::atof(argv[++i]);
        else if (a == "--median" && i + 1 < argc) params.medianWindow = std::atoi(argv[++i]);
    }

    const int N = 601;
    std::vector<double> t(N), ref(N), obs(N), filt(N);

    filtering::DistanceFilter filter(params);

    for (int n = 0; n < N; ++n) {
        t[n] = n / 100.0;
        ref[n] = (n < 200) ? 2.50 : 3.00;
        obs[n] = ref[n] + 0.02 * std::sin(6.0 * kPi * t[n]) + 0.01 * std::sin(34.0 * kPi * t[n]);
        if (n == 150) obs[n] += 0.40;
        filt[n] = filter.update(t[n], obs[n], true);
    }

    // ---- 指标计算 ----
    auto mae = [&](int a, int b, const std::vector<double> &v) {
        double s = 0;
        for (int n = a; n <= b; ++n) s += std::abs(v[n] - ref[n]);
        return s / (b - a + 1);
    };

    const double maeRaw0 = mae(0, 99, obs);
    const double maeFlt0 = mae(0, 99, filt);
    const double maeRaw3 = mae(300, 399, obs);
    const double maeFlt3 = mae(300, 399, filt);
    const double errRaw150 = std::abs(obs[150] - ref[150]);
    const double errFlt150 = std::abs(filt[150] - ref[150]);

    // 阶跃响应延迟：从 n=200 起，第一个使 n,n+1,n+2 的 |filt-3.00| <= 0.05 的 n
    int delayN = -1;
    for (int n = 200; n + 2 < N; ++n) {
        if (std::abs(filt[n] - 3.00) <= 0.05 && std::abs(filt[n + 1] - 3.00) <= 0.05 &&
            std::abs(filt[n + 2] - 3.00) <= 0.05) {
            delayN = n;
            break;
        }
    }
    const double delaySec = (delayN >= 0) ? (delayN - 200) / 100.0 : -1.0;

    // ---- 输出 CSV ----
    std::ofstream f("output/filter_test.csv");
    f << "n,time_s,reference_m,observed_m,filtered_m\n";
    for (int n = 0; n < N; ++n) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "%d,%.2f,%.4f,%.6f,%.6f\n", n, t[n], ref[n], obs[n],
                      filt[n]);
        f << buf;
    }
    f.close();

    // ---- 报告 ----
    std::printf("参数: medianWindow=%d  alpha=%.3f\n", params.medianWindow, params.alpha);
    std::printf("\n指标           原始        滤波        结论\n");
    std::printf("MAE n=0..99    %.6f   %.6f   %s\n", maeRaw0, maeFlt0,
                maeFlt0 < maeRaw0 ? "达标" : "未达标");
    std::printf("MAE n=300..399 %.6f   %.6f   %s\n", maeRaw3, maeFlt3,
                maeFlt3 < maeRaw3 ? "达标" : "未达标");
    std::printf("异常点 n=150   %.6f   %.6f   %s\n", errRaw150, errFlt150,
                errFlt150 < errRaw150 ? "达标" : "未达标");
    if (delayN >= 0) {
        std::printf("阶跃延迟       -           %.2f s    %s (n=%d)\n", delaySec,
                    delaySec <= 0.25 ? "达标" : "未达标", delayN);
    } else {
        std::printf("阶跃延迟       -           未达到         未达标\n");
    }

    const bool pass = (maeFlt0 < maeRaw0) && (maeFlt3 < maeRaw3) &&
                      (errFlt150 < errRaw150) && (delayN >= 0) && (delaySec <= 0.25);
    std::printf("\n总体: %s\n", pass ? "全部达标" : "存在未达标项");
    std::printf("CSV: output/filter_test.csv\n");

    std::ofstream rep("output/filter_test_report.txt");
    rep << "medianWindow=" << params.medianWindow << " alpha=" << params.alpha << "\n";
    rep << "MAE_0_99 raw=" << maeRaw0 << " filtered=" << maeFlt0 << "\n";
    rep << "MAE_300_399 raw=" << maeRaw3 << " filtered=" << maeFlt3 << "\n";
    rep << "err_150 raw=" << errRaw150 << " filtered=" << errFlt150 << "\n";
    rep << "step_delay_s=" << delaySec << " (n=" << delayN << ")\n";
    rep << "pass=" << (pass ? 1 : 0) << "\n";
    rep.close();
    return pass ? 0 : 1;
}
