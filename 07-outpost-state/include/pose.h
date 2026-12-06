#pragma once

// 装甲板 PnP 位姿解算
// 相机参数来自题目（参数.md），模型点顺序与检测器输出的四角点顺序一致：
//   corner0 左上 -> (-w/2, -h/2, 0)
//   corner1 右上 -> (+w/2, -h/2, 0)
//   corner2 右下 -> (+w/2, +h/2, 0)
//   corner3 左下 -> (-w/2, +h/2, 0)
//
// 注意：平面目标（4 点共面）用 IPPE 求解时通常有 2 个低重投影误差的解，其中一个
// 是"镜像翻转"位姿。若每帧独立取"重投影误差最小"的解，位姿会在两者之间来回跳，
// 表现为深度 tz 出现大跳变。所以这里提供带时序约束的接口。

#include <array>

#include <opencv2/core.hpp>

namespace pose {

struct CameraCalib {
    cv::Mat K;
    cv::Mat D;
};

CameraCalib taskCamera();

constexpr double kPlateWidth = 0.135;
constexpr double kPlateHeight = 0.056;

std::array<cv::Point3f, 4> plateModelPoints();

struct PoseResult {
    bool pnpValid = false;
    cv::Vec3d tvec{0, 0, 0};
    cv::Vec3d rvec{0, 0, 0};
    double reprojPx = 0.0;
    double distanceRaw = 0.0;
    int solutionCount = 0;      // IPPE 返回的解的个数
    double secondBestTvecDist = -1.0; // 次优解与最优解的 tvec 距离（判断歧义强度）
    const char *failReason = "";
};

// 不带时序约束（取重投影误差最小的解）
PoseResult solvePlatePose(const std::array<cv::Point2f, 4> &corners,
                          const CameraCalib &calib);

// 带时序约束：在 tz>0 的解中，优先选与 prevTvec 最接近的那个（且重投影误差可接受）
PoseResult solvePlatePoseSequential(const std::array<cv::Point2f, 4> &corners,
                                    const CameraCalib &calib, const cv::Vec3d &prevTvec,
                                    bool hasPrev, double maxReprojPx);

} // namespace pose
