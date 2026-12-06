#include "armor_detector.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace armor {

namespace {

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// 1. 颜色分割
// ---------------------------------------------------------------------------
cv::Mat makeColorMask(const cv::Mat &blurredBgr, const DetectionParams &p, TargetColor color) {
    cv::Mat hsv;
    cv::cvtColor(blurredBgr, hsv, cv::COLOR_BGR2HSV);

    cv::Mat mask;
    if (color == TargetColor::Red) {
        // 红色在 HSV 中跨 0 度：0~12 与 168~180 两段分别取，再或起来
        cv::Mat m1, m2;
        cv::inRange(hsv, p.redLow1.lower, p.redLow1.upper, m1);
        cv::inRange(hsv, p.redLow2.lower, p.redLow2.upper, m2);
        cv::bitwise_or(m1, m2, mask);
    } else {
        cv::inRange(hsv, p.blue.lower, p.blue.upper, mask);
    }

    // 闭运算：把灯条内部的暗斑/断点补上，避免一根灯条被拆成两截。
    // 核用矩形而不是椭圆，保证竖直方向的连接效果最好。
    if (p.morphCloseKernel > 1) {
        const cv::Mat k = cv::getStructuringElement(
            cv::MORPH_RECT, cv::Size(p.morphCloseKernel, p.morphCloseKernel));
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, k);
    }
    // 开运算默认关闭：灯条只有 4~6 px 宽，开运算会把它侵蚀到不满足长宽比。
    // 需要时可以把 morphOpenKernel 设成 3 现场对比（会看到灯条"变瘦变短"）。
    if (p.morphOpenKernel > 1) {
        const cv::Mat k = cv::getStructuringElement(
            cv::MORPH_RECT, cv::Size(p.morphOpenKernel, p.morphOpenKernel));
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, k);
    }
    return mask;
}

// ---------------------------------------------------------------------------
// 2. 从 mask 提取灯条候选
// ---------------------------------------------------------------------------

// 求某根灯条"外侧长边"的上/下角点。
//
// 为什么要区分左右侧：题目给的装甲板模型四角点是板的外角 (±w/2, ±h/2)，而灯条
// 贴在板的左右两侧。若取灯条中心线的端点，两灯条之间的横向跨度就变成"灯条中心距"
// （≈110 mm），比板宽 135 mm 小约 19%，PnP 会解出系统性偏小的尺度。
//
// 实现要点：不能按 x 排序取两侧顶点（倾斜时会取错），而是先找出旋转矩形的两条
// "长边"（灯条是细长的，长边连上下），再按两条长边中点的 x 选外侧那条。
void barSidePoints(const cv::RotatedRect &rect, bool leftSide, cv::Point2f &upper,
                   cv::Point2f &lower) {
    cv::Point2f pts[4];
    rect.points(pts);

    double edgeLen[4];
    for (int i = 0; i < 4; ++i) {
        edgeLen[i] = cv::norm(pts[(i + 1) % 4] - pts[i]);
    }
    // 相邻边成对：若 len[0]>len[1]，长边是 (0,1) 与 (2,3)，否则是 (1,2) 与 (3,0)
    const int e1 = (edgeLen[0] > edgeLen[1]) ? 0 : 1;
    const int e2 = (e1 + 2) % 4;

    const cv::Point2f m1 = (pts[e1] + pts[(e1 + 1) % 4]) * 0.5f;
    const cv::Point2f m2 = (pts[e2] + pts[(e2 + 1) % 4]) * 0.5f;

    int outer;
    if (leftSide) {
        outer = (m1.x < m2.x) ? e1 : e2; // 左灯条取更靠左的那条长边
    } else {
        outer = (m1.x > m2.x) ? e1 : e2; // 右灯条取更靠右的那条长边
    }

    const cv::Point2f p0 = pts[outer];
    const cv::Point2f p1 = pts[(outer + 1) % 4];
    upper = (p0.y < p1.y) ? p0 : p1;
    lower = (p0.y < p1.y) ? p1 : p0;
}

// 长边相对竖直方向的偏角（度，0~90）。0 表示完全竖直。
float barTiltDeg(const cv::RotatedRect &rect) {
    cv::Point2f pts[4];
    rect.points(pts);
    const cv::Point2f d01 = pts[1] - pts[0];
    const cv::Point2f d12 = pts[2] - pts[1];
    // 长边方向向量
    const cv::Point2f dir = (cv::norm(d01) >= cv::norm(d12)) ? d01 : d12;
    // 与 y 轴的夹角：atan2(水平分量, 竖直分量)
    return static_cast<float>(std::atan2(std::abs(dir.x), std::abs(dir.y)) * 180.0 / kPi);
}

std::vector<LightBar> extractBars(const cv::Mat &mask, TargetColor color,
                                  const DetectionParams &p) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<LightBar> bars;
    bars.reserve(contours.size());

    for (std::size_t i = 0; i < contours.size(); ++i) {
        const double area = cv::contourArea(contours[i]);
        if (area < p.barMinArea) {
            continue; // 噪点
        }

        const cv::RotatedRect rect = cv::minAreaRect(contours[i]);
        const float length = std::max(rect.size.width, rect.size.height);
        const float width = std::min(rect.size.width, rect.size.height);

        if (length < p.barMinLengthPx) {
            continue; // 太短，不可能是灯条
        }
        if (width < 1.0f) {
            continue; // 防止后面除零
        }

        const float aspect = length / width;
        if (aspect < p.barMinAspect || aspect > p.barMaxAspect) {
            continue; // 不够细长 / 太细像杂线
        }

        const float tilt = barTiltDeg(rect);
        if (tilt > p.barMaxTiltDeg) {
            continue; // 方向明显不像竖直灯条
        }

        LightBar bar;
        bar.color = color;
        bar.rect = rect;
        bar.center = rect.center;
        bar.length = length;
        bar.width = width;
        bar.tiltDeg = tilt;
        bar.area = area;
        bar.contourId = static_cast<int>(i);
        bars.push_back(bar);
    }

    // 按中心 x 排序，方便调试时从左到右看
    std::sort(bars.begin(), bars.end(),
              [](const LightBar &a, const LightBar &b) { return a.center.x < b.center.x; });
    return bars;
}

// ---------------------------------------------------------------------------
// 3. 灯条配对 + 装甲板整体检查
// ---------------------------------------------------------------------------

// 计算配对的两个"像不像一块板"的代价，越小越像。用于排序而不是硬性判定。
float pairCost(const LightBar &a, const LightBar &b, float gapRatio, float dyRatio) {
    // 真实小装甲板：灯条中心距 / 灯条长 约 2.2
    constexpr float kIdealGap = 2.2f;
    return std::abs(gapRatio - kIdealGap) * 2.0f + dyRatio * 3.0f +
           std::abs(a.tiltDeg - b.tiltDeg) * 0.02f;
}

std::vector<ArmorPlate> pairBars(const std::vector<LightBar> &bars,
                                 const DetectionParams &p) {
    struct Candidate {
        int i;
        int j;
        float cost;
        ArmorPlate plate;
    };
    std::vector<Candidate> cands;

    for (std::size_t i = 0; i < bars.size(); ++i) {
        for (std::size_t j = i + 1; j < bars.size(); ++j) {
            const LightBar &a = bars[i];
            const LightBar &b = bars[j];

            if (a.color != b.color) {
                continue; // 必须同色
            }

            const float maxLen = std::max(a.length, b.length);
            const float minLen = std::min(a.length, b.length);
            if (maxLen <= 0.0f) {
                continue;
            }
            const float lenRatio = (maxLen - minLen) / maxLen;
            if (lenRatio > p.pairMaxLengthRatio) {
                continue; // 长度差太多
            }

            if (std::abs(a.tiltDeg - b.tiltDeg) > p.pairMaxTiltDiffDeg) {
                continue; // 倾斜角不协调
            }

            const float avgLen = (a.length + b.length) * 0.5f;
            const float dx = std::abs(a.center.x - b.center.x);
            const float dy = std::abs(a.center.y - b.center.y);

            const float dyRatio = dy / avgLen;
            if (dyRatio > p.pairMaxDyRatio) {
                continue; // 上下错开太多
            }

            const float gapRatio = dx / avgLen;
            if (gapRatio < p.pairMinGapRatio || gapRatio > p.pairMaxGapRatio) {
                continue; // 间距不像一块板
            }

            // 顺序：左灯条、右灯条
            const LightBar &left = (a.center.x <= b.center.x) ? a : b;
            const LightBar &right = (a.center.x <= b.center.x) ? b : a;
            const int leftId = (a.center.x <= b.center.x) ? static_cast<int>(i)
                                                         : static_cast<int>(j);
            const int rightId = (a.center.x <= b.center.x) ? static_cast<int>(j)
                                                          : static_cast<int>(i);

            // 四角点用灯条外缘（对应装甲板外角，符合题目模型定义）
            cv::Point2f lt, lb, rt, rb;
            barSidePoints(left.rect, /*leftSide=*/true, lt, lb);
            barSidePoints(right.rect, /*leftSide=*/false, rt, rb);

            ArmorPlate plate;
            plate.color = a.color;
            // 固定顺序：左上 -> 右上 -> 右下 -> 左下
            plate.corners = {lt, rt, rb, lb};
            plate.center = (lt + rt + rb + lb) * 0.25f;
            plate.leftBarId = leftId;
            plate.rightBarId = rightId;
            plate.barLengthAvg = avgLen;
            plate.gapRatio = gapRatio;

            std::vector<cv::Point> pts;
            pts.reserve(4);
            for (const auto &pt : plate.corners) {
                pts.emplace_back(cv::Point(cvRound(pt.x), cvRound(pt.y)));
            }
            plate.bbox = cv::boundingRect(pts);

            // 整体比例检查：板宽 / 灯条长
            const float plateAspect =
                static_cast<float>(plate.bbox.width) / std::max(avgLen, 1.0f);
            if (plateAspect < p.plateMinAspect || plateAspect > p.plateMaxAspect) {
                plate.valid = false;
                char buf[96];
                std::snprintf(buf, sizeof(buf), "plate_aspect=%.2f out of [%.2f,%.2f]",
                              plateAspect, p.plateMinAspect, p.plateMaxAspect);
                plate.reject = buf;
            } else {
                plate.valid = true;
            }

            cands.push_back({leftId, rightId, pairCost(a, b, gapRatio, dyRatio), plate});
        }
    }

    // 代价小的优先；同一根灯条只能参与一块板，避免一块板被重复输出
    std::stable_sort(cands.begin(), cands.end(),
                     [](const Candidate &x, const Candidate &y) { return x.cost < y.cost; });

    std::vector<bool> used(bars.size(), false);
    std::vector<ArmorPlate> plates;
    for (const auto &c : cands) {
        if (used[static_cast<std::size_t>(c.i)] || used[static_cast<std::size_t>(c.j)]) {
            continue;
        }
        used[static_cast<std::size_t>(c.i)] = true;
        used[static_cast<std::size_t>(c.j)] = true;
        plates.push_back(c.plate);
    }
    return plates;
}

} // namespace

// ---------------------------------------------------------------------------
// 单帧检测主流程
// ---------------------------------------------------------------------------
FrameResult detectArmorPlates(const cv::Mat &bgr, const DetectionParams &params) {
    FrameResult result;
    if (bgr.empty()) {
        return result; // 空图直接返回空结果，不调用任何 OpenCV 函数
    }

    // 前置滤波：高斯模糊抑制传感器噪点，让 inRange 的 mask 更连续。
    // 注意核不能太大，否则细灯条会被糊掉。
    cv::Mat blurred = bgr;
    if (params.blurKernel > 0) {
        const int k = (params.blurKernel % 2 == 0) ? params.blurKernel + 1 : params.blurKernel;
        cv::GaussianBlur(bgr, blurred, cv::Size(k, k), 0);
    }

    result.maskRed = makeColorMask(blurred, params, TargetColor::Red);

    std::vector<LightBar> bars = extractBars(result.maskRed, TargetColor::Red, params);

    if (params.detectBlue) {
        result.maskBlue = makeColorMask(blurred, params, TargetColor::Blue);
        std::vector<LightBar> blueBars =
            extractBars(result.maskBlue, TargetColor::Blue, params);
        bars.insert(bars.end(), blueBars.begin(), blueBars.end());
        // 合并后重排，保证下标与 bars 一致
        std::sort(bars.begin(), bars.end(),
                  [](const LightBar &a, const LightBar &b) { return a.center.x < b.center.x; });
    } else {
        result.maskBlue = cv::Mat::zeros(bgr.size(), CV_8UC1);
    }

    result.bars = std::move(bars);
    result.plates = pairBars(result.bars, params);

    return result;
}

// ---------------------------------------------------------------------------
// 画图
// ---------------------------------------------------------------------------
cv::Mat drawBars(const cv::Mat &bgr, const std::vector<LightBar> &bars) {
    cv::Mat canvas = bgr.clone();
    for (std::size_t i = 0; i < bars.size(); ++i) {
        const LightBar &bar = bars[i];
        cv::Point2f pts[4];
        bar.rect.points(pts);
        for (int k = 0; k < 4; ++k) {
            cv::line(canvas, pts[k], pts[(k + 1) % 4], cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
        }
        cv::circle(canvas, bar.center, 3, cv::Scalar(0, 255, 255), cv::FILLED);

        char label[32];
        std::snprintf(label, sizeof(label), "#%d", static_cast<int>(i));
        cv::putText(canvas, label, bar.center + cv::Point2f(4, -4), cv::FONT_HERSHEY_SIMPLEX,
                    0.45, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);

        char info[64];
        std::snprintf(info, sizeof(info), "L=%.0f W=%.0f t=%.0f", bar.length, bar.width,
                      bar.tiltDeg);
        cv::putText(canvas, info, bar.center + cv::Point2f(4, 12), cv::FONT_HERSHEY_SIMPLEX,
                    0.35, cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
    }
    cv::putText(canvas, "light bars: " + std::to_string(bars.size()), cv::Point(20, 30),
                cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    return canvas;
}

cv::Mat drawPlates(const cv::Mat &bgr, const std::vector<ArmorPlate> &plates) {
    cv::Mat canvas = bgr.clone();
    int shown = 0;

    for (std::size_t i = 0; i < plates.size(); ++i) {
        const ArmorPlate &plate = plates[i];
        // 无效的用灰色画，说明"配上了但整体比例不过关"，便于检查
        const cv::Scalar color =
            plate.valid ? cv::Scalar(0, 255, 0) : cv::Scalar(160, 160, 160);

        cv::rectangle(canvas, plate.bbox, color, plate.valid ? 2 : 1);

        // 四个角点按 0,1,2,3 = 左上,右上,右下,左下 标号。
        // 编号写在"角点相对中心的外侧方向上"，避免四个编号挤在框内互相遮挡。
        for (int k = 0; k < 4; ++k) {
            const cv::Point2f &cp = plate.corners[k];
            cv::Point2f dir = cp - plate.center;
            const float len = std::sqrt(dir.x * dir.x + dir.y * dir.y);
            if (len > 1e-3f) {
                dir *= (20.0f / len);
            }
            const cv::Point p(cvRound(cp.x), cvRound(cp.y));
            cv::circle(canvas, p, 3, cv::Scalar(0, 0, 255), cv::FILLED);
            cv::circle(canvas, p, 3, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
            char num[8];
            std::snprintf(num, sizeof(num), "%d", k);
            const cv::Point textPos(cvRound(cp.x + dir.x) - 5, cvRound(cp.y + dir.y) + 5);
            cv::putText(canvas, num, textPos, cv::FONT_HERSHEY_SIMPLEX, 0.65,
                        cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
        }

        // 中心点画成十字
        const cv::Point c(cvRound(plate.center.x), cvRound(plate.center.y));
        cv::drawMarker(canvas, c, cv::Scalar(255, 0, 255), cv::MARKER_CROSS, 14, 2);

        if (plate.valid) {
            char label[96];
            std::snprintf(label, sizeof(label), "%s gap=%.2f", colorName(plate.color),
                          plate.gapRatio);
            // 标签放在框的下方，避免压住右上角点处标号 "1"
            cv::putText(canvas, label, plate.bbox.br() + cv::Point(-plate.bbox.width, 22),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2,
                        cv::LINE_AA);
            ++shown;
        }
    }

    cv::putText(canvas, "plates: " + std::to_string(shown) + " valid / " +
                            std::to_string(plates.size()) + " pairs",
                cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2,
                cv::LINE_AA);
    return canvas;
}

} // namespace armor
