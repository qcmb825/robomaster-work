#pragma once

// 装甲板静态检测：数据结构与单帧接口
//
// 流程：彩色图 -> 颜色 mask（红/蓝）-> 灯条候选 -> 灯条配对 -> 装甲板候选
// 每个阶段都有独立的中间结果，便于逐级检查。
//
// 约定：本文件里的函数只依赖传入的图像，不使用任何全局图像或写死的坐标。

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace armor {

// 目标颜色。颜色信息在整条流程里都要保留（配对时要求两根灯条同色）。
enum class TargetColor { Red = 0, Blue = 1 };

inline const char *colorName(TargetColor c) {
    return c == TargetColor::Red ? "red" : "blue";
}

// HSV 区间（OpenCV 中 H 为 0~179，S/V 为 0~255）
struct HsvRange {
    cv::Scalar lower;
    cv::Scalar upper;
};

// 一个灯条候选
struct LightBar {
    TargetColor color = TargetColor::Red;
    cv::RotatedRect rect;      // 最小外接旋转矩形
    cv::Point2f center{0, 0};  // 形心
    float length = 0.0f;       // 长边（灯条长度）
    float width = 0.0f;        // 短边（灯条宽度）
    float tiltDeg = 0.0f;      // 长边相对"竖直方向"的偏离角度，绝对值越小越竖直
    double area = 0.0;         // 轮廓面积
    int contourId = -1;        // 轮廓序号，画图时用来对应
};

// 一个装甲板候选（由左右两根灯条组成）
struct ArmorPlate {
    TargetColor color = TargetColor::Red;
    cv::Rect bbox;                          // 轴对齐外接框
    cv::Point2f center{0, 0};               // 中心（四角点平均）
    std::array<cv::Point2f, 4> corners{};   // 固定顺序：左上, 右上, 右下, 左下
    bool valid = false;                     // 是否通过全部几何检查
    int leftBarId = -1;                     // 左灯条在 bars 中的下标
    int rightBarId = -1;                    // 右灯条在 bars 中的下标
    float barLengthAvg = 0.0f;              // 两灯条平均长度
    float gapRatio = 0.0f;                  // 灯条间距 / 平均灯条长度
    std::string reject;                     // 被拒绝的原因（valid=false 时）
};

// 可调参数：全部集中在这里，方便对比实验和现场调整
struct DetectionParams {
    // ---- 颜色分割 ----
    // 红色在 HSV 里跨 0 度，必须两段分别 inRange 再合并
    HsvRange redLow1{{0, 90, 90, 0}, {12, 255, 255, 0}};
    HsvRange redLow2{{168, 90, 90, 0}, {180, 255, 255, 0}};
    HsvRange blue{{95, 130, 130, 0}, {130, 255, 255, 0}};
    int blurKernel = 0;          // 高斯核（奇数），0 表示不滤波
    // 闭运算：把灯条内部的暗斑补上，避免一根灯条被拆成两截
    int morphCloseKernel = 3;
    // 开运算：默认 0（关闭）。本图灯条只有 4~6 px 宽，3x3 开运算会把灯条
    // 直接侵蚀掉（实测面积从 190 px² 掉到 60 px²、长度从 38 px 掉到 24 px），
    // 所以去噪改用"面积下限 + 长宽比"，而不是形态学开运算。
    int morphOpenKernel = 0;
    bool detectBlue = true;      // 是否同时检测蓝色（本图无蓝色目标时 mask 为空）

    // ---- 灯条筛选（用相对量，不用绝对像素） ----
    double barMinArea = 30.0;        // 轮廓最小面积（px^2）
    float barMinLengthPx = 12.0f;    // 灯条最短长度（px），太小的一定是噪点
    float barMinAspect = 1.5f;       // 长宽比下限（灯条是细长的）
    float barMaxAspect = 20.0f;      // 长宽比上限（太细可能是杂线）
    float barMaxTiltDeg = 30.0f;     // 灯条与竖直方向最大允许偏角

    // ---- 灯条配对（同样用比例） ----
    float pairMaxLengthRatio = 0.45f;  // |L1-L2| / max(L1,L2) 的上限，越小要求越"等长"
    float pairMaxTiltDiffDeg = 10.0f;  // 两灯条倾斜角差上限
    float pairMaxDyRatio = 0.60f;      // 中心高度差 / 平均长度 的上限
    float pairMinGapRatio = 1.00f;     // 间距 / 平均长度 的下限
    float pairMaxGapRatio = 3.50f;     // 间距 / 平均长度 的上限

    // ---- 装甲板整体比例检查 ----
    float plateMinAspect = 1.2f;  // 板宽 / 灯条长 的下限
    float plateMaxAspect = 3.6f;  // 板宽 / 灯条长 的上限
};

// 单帧检测结果（含调试用的中间图像）
struct FrameResult {
    std::vector<LightBar> bars;      // 所有通过的灯条候选
    std::vector<ArmorPlate> plates;  // 所有装甲板候选（含被比例检查拒绝的，用 valid 区分）
    cv::Mat maskRed;                 // 红色 mask（白=保留）
    cv::Mat maskBlue;                // 蓝色 mask（白=保留）
};

// 单帧检测接口：输入一张 BGR 彩色图，输出候选与调试 mask。
// 只依赖传入图像；换成另一张同尺寸图时同样按流程返回 0~N 个候选。
FrameResult detectArmorPlates(const cv::Mat &bgr, const DetectionParams &params = {});

// 画图工具：把中间结果画在传入的图像副本上（不修改原图）
cv::Mat drawBars(const cv::Mat &bgr, const std::vector<LightBar> &bars);
cv::Mat drawPlates(const cv::Mat &bgr, const std::vector<ArmorPlate> &plates);

} // namespace armor
