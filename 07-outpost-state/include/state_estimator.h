#pragma once

// 前哨站旋转状态在线估计
//
// 关键设计（都是被数据逼出来的）：
//  1) 分层用 ty 三峰，而不是"在拟合轴上的投影"。项目里实测：三层装甲板在相机 Y 方向
//     分别稳定在 0.263 / 0.362 / 0.469 m（std 仅 14~24 mm），比"先用 PCA 轴再投影"更稳。
//  2) 相位展开必须给 omega 先验。视频里 35 s 要转 20+ 圈，稀疏分段观测上直接 unwrap 会
//     错圈；这里用相邻观测差分测得的 omega（三层一致）做先验。
//  3) 拟合用 Huber 加权的 IRLS：观测里约 10% 是外点（远处误检/角点抖动），不加权时
//     RMSE 会被拉到 400 mm 以上。
//  4) 半径 R 与层间距用题目给定值，不作为自由参数（题目明确"半径及轴向间隔使用题目给定值"）。

#include <array>
#include <deque>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "distance_filter.h"

namespace state {

// 一条通过质量检查的观测
struct Observation {
    int frameId = 0;
    double t = 0.0;
    cv::Vec3d p{0, 0, 0};   // 装甲板中心（相机坐标系，米）
    double reprojPx = 0.0;
    int layer = -1;         // 0=ty 最小, 1=中, 2=最大
    int candidateId = 0;

    // --- 以下由 StateEstimator::update 回填，供写 CSV 用 ---
    std::string plateId = "unknown";  // minus / middle / plus / unknown
    bool usedForState = false;
    bool usedForDistance = false;
    double distanceFiltered = 0.0;    // 有效时才有意义
    bool hasFiltered = false;
};

// 一次拟合的结果
struct FitParams {
    bool ok = false;
    cv::Vec3d C{0, 0, 0};    // 旋转中心
    cv::Vec3d axis{0, 0, 0}; // 旋转轴单位向量
    double theta0 = 0.0;     // t0 时刻的相位
    double omega = 0.0;      // rad/s
    double t0 = 0.0;         // 拟合窗口起始时刻
    double rmse = 0.0;       // 位置残差 RMSE（米）
    double rmseA = 0.0;      // 映射 A 的 RMSE
    double rmseB = 0.0;      // 映射 B 的 RMSE
    int mapChoice = -1;      // 0 = A(minus=-120,plus=+120), 1 = B
    int usedObs = 0;
    // layer（按 ty 从小到大排 0/1/2）-> 物理板（0=minus,1=middle,2=plus）
    // 题目要求 plate_id 由"候选在拟合轴上的投影相对中间层级的位置"决定，所以这个映射
    // 必须由 s=(p-C)·a 的符号定，不能假定 layer0 就是 minus。
    std::array<int, 3> layerToPlate{{0, 1, 2}};
    std::array<double, 3> phaseSpanDeg{0, 0, 0}; // 每层展开后的相位跨度
    std::array<int, 3> layerCount{0, 0, 0};
};

// 每帧输出（对应 states.csv 一行）
struct FrameOutput {
    std::string status = "no_observation";
    int segmentId = -1;
    std::string primaryPlate;
    bool hasState = false;
    cv::Vec3d C{0, 0, 0};
    cv::Vec3d axis{0, 0, 0};
    cv::Vec3d e0{0, 0, 0}, e90{0, 0, 0};
    double theta = 0.0;
    double omega = 0.0;
};

struct Params {
    // 题目给定的几何常量
    double R = 0.275;
    double hMinus = -0.102;
    double hMiddle = 0.0;
    double hPlus = 0.102;

    // 质量筛选
    double maxReprojPx = 5.0;   // 超过此重投影误差的候选不参与状态估计
    double minDistanceM = 2.0;  // 前哨站在 2.5~3.1 m，超出范围视为误检
    double maxDistanceM = 3.4;

    // 分层（ty 三峰）
    double layerSplitM = 0.05;  // 相邻层 ty 中点距离小于此值视为同一层

    // 初始化门槛（题目要求）
    int minObsPerLayer = 10;
    double minPhaseSpanDeg = 90.0;
    double minTimeSpanSec = 0.5;

    // 拟合
    double omegaPrior = 4.05;   // 相位展开的角速度先验（rad/s，由相邻差分测得）
    int windowFrames = 500;     // 滑窗长度（帧）
    int refitIntervalFrames = 20;
    int irlsRounds = 5;
};

class StateEstimator {
public:
    explicit StateEstimator(const Params &p = Params());

    // 每帧调用一次。obs 为本帧通过 PnP 与质量检查的候选（可能为空）。
    // update 内部会把 obs 里的 layer / plateId / usedForState / usedForDistance /
    // distanceFiltered 回填，调用方据此写 observations.csv。
    FrameOutput update(int frameId, double t, std::vector<Observation> &obs, bool masked);

    const FitParams &lastFit() const { return fit_; }
    const FitParams &firstFit() const { return firstFit_; }
    const Params &params() const { return p_; }

    // 由轴向量按题目规则构造 e0 / e90（含正负号固定规则）
    static void axisBasis(const cv::Vec3d &a, cv::Vec3d &e0, cv::Vec3d &e90);
    // 轴的正负号按题目规则固定
    static cv::Vec3d canonicalAxis(cv::Vec3d a);

private:
    Params p_;
    std::deque<Observation> window_;
    FitParams fit_;
    FitParams firstFit_; // 首次初始化时的拟合（用于报告两种相位映射的 RMSE）
    std::array<double, 3> layerCenterTy_{-1, -1, -1};
    int layerCount_ = 0;
    int segmentId_ = -1;
    bool initialized_ = false;
    int lastRefitFrame_ = -100000;
    double lastThetaUnwrapped_ = 0.0;
    double lastThetaFrameT_ = 0.0;

    // 按物理板分别维护的距离滤波状态
    std::array<filtering::DistanceFilter, 3> distFilters_;

    // 上一帧各板（minus/middle/plus）被观测到的 3D 位置，用于 plate_id 的时序一致性
    std::array<cv::Vec3d, 3> prevPlatePos_{};
    std::array<bool, 3> prevPlateValid_{{false, false, false}};

    void assignLayers(std::vector<Observation> &obs);
    void resolveLayerToPlate(const std::vector<cv::Vec3d> &P, const std::vector<int> &L,
                             const cv::Vec3d &C, const cv::Vec3d &a);
    void pruneWindow(int frameId);
    bool checkInitCondition(const std::vector<Observation> &obs) const;
    FitParams fitWindow();
    double layerHeight(int layer) const;
    double layerDelta(int layer, int mapChoice) const;
};

} // namespace state

