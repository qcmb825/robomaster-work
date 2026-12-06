// 探针 v2：用带时序约束的 PnP（消除平面目标的镜像解歧义），并统计歧义强度。
// 用法：probe [视频] [--limit N] [--sv V] [--minlen L] [--minarea A] [--tilt T]
//              [--gapmin G] [--gapmax G] [--csv name]

#include "armor_detector.h"
#include "pose.h"

#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

int main(int argc, char **argv) {
    std::string videoPath = "data/outpost.avi";
    std::string csvName = "output/probe.csv";
    int limit = std::numeric_limits<int>::max();
    int sv = 60;
    armor::DetectionParams params;
    params.barMinLengthPx = 8.0f;
    params.barMinArea = 20.0;
    params.barMaxTiltDeg = 45.0f;
    params.pairMinGapRatio = 0.8f;
    params.pairMaxGapRatio = 4.5f;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string { return (i + 1 < argc) ? argv[++i] : ""; };
        if (a == "--limit") limit = std::atoi(next().c_str());
        else if (a == "--sv") sv = std::atoi(next().c_str());
        else if (a == "--minlen") params.barMinLengthPx = (float)std::atof(next().c_str());
        else if (a == "--minarea") params.barMinArea = std::atof(next().c_str());
        else if (a == "--tilt") params.barMaxTiltDeg = (float)std::atof(next().c_str());
        else if (a == "--gapmin") params.pairMinGapRatio = (float)std::atof(next().c_str());
        else if (a == "--gapmax") params.pairMaxGapRatio = (float)std::atof(next().c_str());
        else if (a == "--csv") csvName = next();
        else if (!a.empty() && a[0] != '-') videoPath = a;
    }
    params.redLow1.lower = cv::Scalar(0, sv, sv, 0);
    params.redLow2.lower = cv::Scalar(168, sv, sv, 0);
    params.blue.lower = cv::Scalar(95, sv + 40, sv + 40, 0);

    cv::VideoCapture cap(videoPath);
    if (!cap.isOpened()) {
        std::cerr << "[错误] 打不开视频：" << videoPath << std::endl;
        return 1;
    }
    const double fps = cap.get(cv::CAP_PROP_FPS);
    const pose::CameraCalib calib = pose::taskCamera();

    std::ofstream csv(csvName);
    csv << "frame_id,time_s,cand,center_u,center_v,tx,ty,tz,reproj_px,distance_raw,"
           "sol_count,second_tvec_dist\n";

    int frameId = 0, decoded = 0;
    std::map<int, int> plateCount;
    std::vector<double> tzAll, repAll, ambAll;
    std::vector<int> detected;
    std::vector<cv::Vec3d> prevTvecs;

    cv::Mat frame;
    while (frameId < limit && cap.read(frame)) {
        if (frame.empty()) break;
        const double t = frameId / (fps > 1.0 ? fps : 119.997728);
        armor::FrameResult res = armor::detectArmorPlates(frame, params);

        std::vector<armor::ArmorPlate> plates = res.plates;
        std::sort(plates.begin(), plates.end(),
                  [](const armor::ArmorPlate &x, const armor::ArmorPlate &y) {
                      if (std::abs(x.center.x - y.center.x) > 1e-6f)
                          return x.center.x < y.center.x;
                      return x.center.y < y.center.y;
                  });

        std::vector<cv::Vec3d> curTvecs;
        int n = 0, candId = 0;
        for (const auto &pl : plates) {
            if (!pl.valid) continue;
            // 找上一帧最近的 tvec 作时序参考
            cv::Vec3d ref(0, 0, 0);
            bool hasRef = false;
            double bestD = 1e9;
            for (const auto &pv : prevTvecs) {
                const double d = cv::norm(pv - cv::Vec3d(pl.center.x, pl.center.y, 0));
                (void)d;
            }
            // 用图像位置预筛不行（量纲不同），这里直接用上一帧所有 tvec 里距离最近者
            for (const auto &pv : prevTvecs) {
                hasRef = true;
                break;
            }
            pose::PoseResult pr = pose::solvePlatePoseSequential(
                pl.corners, calib, hasRef ? prevTvecs.front() : ref, hasRef, 5.0);
            if (hasRef && !prevTvecs.empty()) {
                // 秒选：在所有上一帧 tvec 里找与本次解最近的，重解一次（更稳）
                pose::PoseResult tmp = pose::solvePlatePose(pl.corners, calib);
                if (tmp.pnpValid) {
                    double bd = 1e9;
                    cv::Vec3d br = prevTvecs.front();
                    for (const auto &pv : prevTvecs) {
                        const double d = cv::norm(pv - tmp.tvec);
                        if (d < bd) { bd = d; br = pv; }
                    }
                    pr = pose::solvePlatePoseSequential(pl.corners, calib, br, true, 5.0);
                }
            }
            if (!pr.pnpValid) continue;
            curTvecs.push_back(pr.tvec);
            tzAll.push_back(pr.tvec[2]);
            repAll.push_back(pr.reprojPx);
            if (pr.secondBestTvecDist >= 0) ambAll.push_back(pr.secondBestTvecDist);

            char buf[320];
            std::snprintf(buf, sizeof(buf),
                          "%d,%.6f,%d,%.2f,%.2f,%.6f,%.6f,%.6f,%.4f,%.6f,%d,%.4f\n", frameId, t,
                          candId, pl.center.x, pl.center.y, pr.tvec[0], pr.tvec[1], pr.tvec[2],
                          pr.reprojPx, pr.distanceRaw, pr.solutionCount, pr.secondBestTvecDist);
            csv << buf;
            ++candId;
            ++n;
        }
        if (n > 0) detected.push_back(frameId);
        plateCount[n]++;
        prevTvecs = curTvecs;
        ++frameId;
        ++decoded;
    }
    csv.close();
    cap.release();

    std::printf("decoded=%d detected=%d (%.1f%%)\n", decoded, (int)detected.size(),
                100.0 * detected.size() / std::max(1, decoded));
    for (auto &kv : plateCount) std::printf("  plates=%d frames=%d\n", kv.first, kv.second);
    auto stat = [](const char *name, std::vector<double> v) {
        if (v.empty()) { std::printf("%s: none\n", name); return; }
        std::sort(v.begin(), v.end());
        std::printf("%s: n=%zu min=%.3f p5=%.3f med=%.3f p95=%.3f max=%.3f\n", name, v.size(),
                    v[0], v[v.size() / 20], v[v.size() / 2], v[v.size() * 95 / 100], v[v.size() - 1]);
    };
    stat("tz", tzAll);
    stat("reproj_px", repAll);
    stat("second_tvec_dist", ambAll);
    return 0;
}
