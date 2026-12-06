// 前哨站整体旋转状态估计与滤波（题目.md）主程序
//
// 一次运行输出两份 CSV：
//   output/observations.csv  每个装甲板候选一行（24 个字段，题目要求的最低字段）
//   output/states.csv        每个解码帧一行（13 个字段）
//
// 用法：
//   outpost_state                      正常运行
//   outpost_state --masked             屏蔽运行（1200<=frame_id<1260 无可用观测）
//   outpost_state --outdir out_masked  指定输出目录
//   outpost_state --video other.avi    指定视频
//
// 约束：处理第 k 帧时只使用第 k 帧及之前的观测（在线），不回填历史。

#include "armor_detector.h"
#include "pose.h"
#include "state_estimator.h"

#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

// 题目规定的屏蔽区间
constexpr int kMaskBegin = 1200;
constexpr int kMaskEnd = 1260; // 不含

struct Candidate {
    std::array<cv::Point2f, 4> corners;
    cv::Point2f center{0, 0};
    pose::PoseResult pr;
    int candidateId = 0;
};

std::string fmt(double v, int prec = 6) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return buf;
}

} // namespace

int main(int argc, char **argv) {
    std::string videoPath = "data/outpost.avi";
    std::string outDir = "output";
    bool maskedMode = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string { return (i + 1 < argc) ? argv[++i] : ""; };
        if (a == "--masked") maskedMode = true;
        else if (a == "--video") videoPath = next();
        else if (a == "--outdir") outDir = next();
    }

    cv::VideoCapture cap(videoPath);
    if (!cap.isOpened()) {
        std::cerr << "[错误] 打不开视频：" << videoPath << std::endl;
        return 1;
    }
    double fps = cap.get(cv::CAP_PROP_FPS);
    if (!(fps > 1.0)) {
        fps = 119.997728; // 读取不到时用题目给的参考帧率
        std::cout << "[提示] 视频未报告有效帧率，使用参考帧率 119.997728" << std::endl;
    }
    std::cout << "视频: " << videoPath << "  fps=" << fps
              << "  容器帧数=" << cap.get(cv::CAP_PROP_FRAME_COUNT)
              << (maskedMode ? "  [屏蔽运行]" : "  [正常运行]") << std::endl;

    std::error_code ec;
    fs::create_directories(outDir, ec);

    const pose::CameraCalib calib = pose::taskCamera();
    armor::DetectionParams det;
    // 视频上的检测参数（在第 6 阶段单帧参数基础上按视频标定：S/V 下限 90 -> 60，
    // 灯条最短 12 -> 8 px，倾角上限 30 -> 45 度，间距比放宽到 [0.8, 4.5]）
    det.redLow1.lower = cv::Scalar(0, 60, 60, 0);
    det.redLow2.lower = cv::Scalar(168, 60, 60, 0);
    det.blue.lower = cv::Scalar(95, 100, 100, 0);
    det.barMinLengthPx = 8.0f;
    det.barMinArea = 20.0;
    det.barMaxTiltDeg = 45.0f;
    det.pairMinGapRatio = 0.8f;
    det.pairMaxGapRatio = 4.5f;

    state::StateEstimator estimator;

    std::ofstream obsCsv(fs::path(outDir) / "observations.csv");
    std::ofstream stateCsv(fs::path(outDir) / "states.csv");
    obsCsv << "frame_id,time_s,candidate_id,corner0_u_px,corner0_v_px,corner1_u_px,"
              "corner1_v_px,corner2_u_px,corner2_v_px,corner3_u_px,corner3_v_px,center_u_px,"
              "center_v_px,plate_id,pnp_valid,tvec_x_m,tvec_y_m,tvec_z_m,"
              "reprojection_error_px,used_for_state,used_for_distance_filter,distance_raw_m,"
              "distance_filtered_m,reason\n";
    stateCsv << "frame_id,time_s,state_status,segment_id,primary_plate_id,"
                "rotation_center_x_m,rotation_center_y_m,rotation_center_z_m,axis_x,axis_y,"
                "axis_z,theta_rad,omega_rad_s\n";

    int frameId = 0, decoded = 0;
    int validStates = 0, maskedStates = 0, initStates = 0, noObs = 0, uncertain = 0;
    int totalCandidates = 0;
    int firstValidAfterMask = -1;
    int lastValidBeforeMask = -1;
    bool maskApplied = false;

    cv::Mat frame;
    while (cap.read(frame)) {
        if (frame.empty()) break;
        const double t = frameId / fps;
        const bool masked = maskedMode && frameId >= kMaskBegin && frameId < kMaskEnd;
        if (masked) maskApplied = true;

        std::vector<Candidate> cands;
        std::vector<state::Observation> obs;

        if (!masked) {
            // ---- 1. 检测 ----
            armor::FrameResult res = armor::detectArmorPlates(frame, det);
            for (const auto &pl : res.plates) {
                if (!pl.valid) continue;
                Candidate c;
                c.corners = pl.corners;
                c.center = pl.center;
                cands.push_back(c);
            }
            // 每帧内按 center_u 再 center_v 递增编号（题目要求）
            std::sort(cands.begin(), cands.end(), [](const Candidate &x, const Candidate &y) {
                if (std::abs(x.center.x - y.center.x) > 1e-6f) return x.center.x < y.center.x;
                return x.center.y < y.center.y;
            });

            // ---- 2. PnP + 组装观测 ----
            for (int k = 0; k < static_cast<int>(cands.size()); ++k) {
                cands[static_cast<std::size_t>(k)].candidateId = k;
                cands[static_cast<std::size_t>(k)].pr =
                    pose::solvePlatePose(cands[static_cast<std::size_t>(k)].corners, calib);
                state::Observation o;
                o.frameId = frameId;
                o.t = t;
                o.candidateId = k;
                o.reprojPx = cands[static_cast<std::size_t>(k)].pr.pnpValid
                                 ? cands[static_cast<std::size_t>(k)].pr.reprojPx
                                 : 1e9;
                if (cands[static_cast<std::size_t>(k)].pr.pnpValid) {
                    o.p = cands[static_cast<std::size_t>(k)].pr.tvec;
                }
                obs.push_back(o);
            }
            totalCandidates += static_cast<int>(cands.size());
        }

        // ---- 3. 状态估计（在线，只用当前与历史）----
        state::FrameOutput st = estimator.update(frameId, t, obs, masked);

        // ---- 4. 写 observations.csv（屏蔽帧不写候选）----
        if (!masked) {
            // 把状态估计回填的信息合并回 cands（按 candidateId）
            for (auto &c : cands) {
                std::string plateId = "unknown";
                bool usedState = false, usedDist = false, hasFilt = false;
                double filt = 0;
                for (const auto &o : obs) {
                    if (o.candidateId == c.candidateId) {
                        plateId = o.plateId;
                        usedState = o.usedForState;
                        usedDist = o.usedForDistance;
                        hasFilt = o.hasFiltered;
                        filt = o.distanceFiltered;
                        break;
                    }
                }
                std::string reason;
                if (!c.pr.pnpValid) {
                    reason = "pnp_invalid";
                } else if (c.pr.reprojPx > estimator.params().maxReprojPx) {
                    reason = "reprojection_too_large";
                } else {
                    const double d = cv::norm(c.pr.tvec);
                    if (d < estimator.params().minDistanceM || d > estimator.params().maxDistanceM) {
                        reason = "distance_out_of_range";
                    }
                }

                char line[512];
                std::snprintf(
                    line, sizeof(line),
                    "%d,%.6f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%d,%s,%s,%s,"
                    "%s,%d,%d,%s,%s,%s\n",
                    frameId, t, c.candidateId,
                    c.corners[0].x, c.corners[0].y, c.corners[1].x, c.corners[1].y,
                    c.corners[2].x, c.corners[2].y, c.corners[3].x, c.corners[3].y,
                    c.center.x, c.center.y, plateId.c_str(), c.pr.pnpValid ? 1 : 0,
                    c.pr.pnpValid ? fmt(c.pr.tvec[0]).c_str() : "",
                    c.pr.pnpValid ? fmt(c.pr.tvec[1]).c_str() : "",
                    c.pr.pnpValid ? fmt(c.pr.tvec[2]).c_str() : "",
                    c.pr.pnpValid ? fmt(c.pr.reprojPx, 4).c_str() : "",
                    usedState ? 1 : 0, usedDist ? 1 : 0,
                    c.pr.pnpValid ? fmt(c.pr.distanceRaw).c_str() : "",
                    (hasFilt ? fmt(filt).c_str() : ""), reason.c_str());
                obsCsv << line;
            }
        }

        // ---- 5. 写 states.csv（每帧一行）----
        {
            char line[512];
            const char *status = st.status.c_str();
            if (st.hasState) {
                std::snprintf(line, sizeof(line), "%d,%.6f,%s,%d,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                              frameId, t, status, st.segmentId, st.primaryPlate.c_str(), st.C[0],
                              st.C[1], st.C[2], st.axis[0], st.axis[1], st.axis[2], st.theta,
                              st.omega);
            } else {
                std::snprintf(line, sizeof(line), "%d,%.6f,%s,,,,,,,,,,\n", frameId, t, status);
            }
            stateCsv << line;
        }

        if (st.status == "valid") {
            ++validStates;
            if (maskedMode && maskApplied && frameId >= kMaskEnd && firstValidAfterMask < 0) {
                firstValidAfterMask = frameId;
            }
            if (maskedMode && frameId < kMaskBegin) lastValidBeforeMask = frameId;
        } else if (st.status == "masked") ++maskedStates;
        else if (st.status == "initializing") ++initStates;
        else if (st.status == "no_observation") ++noObs;
        else if (st.status == "association_uncertain") ++uncertain;

        ++frameId;
        ++decoded;
        if (decoded % 1000 == 0) {
            std::cout << "  ... " << decoded << " 帧, valid=" << validStates << std::endl;
        }
    }
    obsCsv.close();
    stateCsv.close();
    cap.release();

    // ---- 汇总 ----
    std::printf("\n========== 汇总 ==========\n");
    std::printf("解码总帧数        : %d\n", decoded);
    std::printf("状态有效帧数      : %d (%.2f%%)\n", validStates,
                100.0 * validStates / std::max(1, decoded));
    std::printf("initializing      : %d\n", initStates);
    std::printf("no_observation    : %d\n", noObs);
    std::printf("association_uncertain: %d\n", uncertain);
    if (maskedMode) {
        std::printf("masked            : %d\n", maskedStates);
        std::printf("屏蔽前最后有效帧  : %d\n", lastValidBeforeMask);
        std::printf("屏蔽后首个有效帧  : %s\n",
                    firstValidAfterMask >= 0 ? std::to_string(firstValidAfterMask).c_str()
                                             : "未恢复");
        if (firstValidAfterMask >= 0) {
            std::printf("恢复时长          : %.3f s\n",
                        (firstValidAfterMask - kMaskEnd) / fps);
        }
    }
    std::printf("装甲板候选总数    : %d\n", totalCandidates);
    std::printf("输出: %s/observations.csv, states.csv\n", outDir.c_str());

    // ---- 拟合报告（两种相位映射的 RMSE，题目要求列在说明中）----
    {
        const state::FitParams &f = estimator.firstFit();
        std::ofstream fr(fs::path(outDir) / "fit_report.txt");
        fr << "phase_mapping_A_minus_m120_plus_p120_rmse_m=" << f.rmseA << "\n";
        fr << "phase_mapping_B_minus_p120_plus_m120_rmse_m=" << f.rmseB << "\n";
        fr << "ratio=" << (std::min(f.rmseA, f.rmseB) / std::max(1e-9, std::max(f.rmseA, f.rmseB))) << "\n";
        fr << "chosen_mapping=" << (f.mapChoice == 0 ? "A" : "B") << "\n";
        fr << "observed_count=" << f.usedObs << "\n";
        fr << "rotation_center_m=" << f.C[0] << "," << f.C[1] << "," << f.C[2] << "\n";
        fr << "axis=" << f.axis[0] << "," << f.axis[1] << "," << f.axis[2] << "\n";
        fr << "theta0_rad=" << f.theta0 << "\n";
        fr << "omega_rad_s=" << f.omega << "\n";
        fr << "rmse_m=" << f.rmse << "\n";
        for (int l = 0; l < 3; ++l) {
            fr << "layer" << l << "_count=" << f.layerCount[l]
               << " phase_span_deg=" << f.phaseSpanDeg[l] << "\n";
        }
        fr.close();
        std::printf("\n首次拟合（初始化）:\n");
        std::printf("  映射A RMSE=%.1f mm   映射B RMSE=%.1f mm  -> 选 %s\n", f.rmseA * 1000,
                    f.rmseB * 1000, f.mapChoice == 0 ? "A" : "B");
        std::printf("  观测数=%d  RMSE=%.1f mm\n", f.usedObs, f.rmse * 1000);
        const double vals[3] = {f.C[0], f.C[1], f.C[2]};
        std::printf("  C=(%.4f, %.4f, %.4f) m\n", vals[0], vals[1], vals[2]);
        const double av[3] = {f.axis[0], f.axis[1], f.axis[2]};
        std::printf("  a=(%.4f, %.4f, %.4f)\n", av[0], av[1], av[2]);
        std::printf("  omega=%.4f rad/s\n", f.omega);
        for (int l = 0; l < 3; ++l) {
            std::printf("  layer%d: n=%d  phase_span=%.1f deg\n", l, f.layerCount[l],
                        f.phaseSpanDeg[l]);
        }
    }

    std::ofstream sum(fs::path(outDir) / "summary.txt");
    sum << "decoded=" << decoded << "\nvalid=" << validStates << "\nmasked_runs=" << (maskedMode ? 1 : 0)
        << "\nmasked_frames=" << maskedStates << "\nlast_valid_before_mask=" << lastValidBeforeMask
        << "\nfirst_valid_after_mask=" << firstValidAfterMask << "\n"
        << "recovery_seconds="
        << (firstValidAfterMask >= 0 ? (firstValidAfterMask - kMaskEnd) / fps : -1.0) << "\n"
        << "fps=" << fps << "\ncandidates=" << totalCandidates << "\n";
    sum.close();
    return 0;
}

