// 第 5 周任务（10.5-10.11）：圆形目标计数器
//
// 流程：读图 -> 灰度化 -> 中值滤波 -> 阈值分割得 mask -> 形态学去噪
//       -> findContours -> 面积过滤 -> 形状过滤（只留圆）-> 画框/圆心 -> 统计数量
//
// 输入：images/coins.png（自建测试图，真值 12 个圆 + 1 个矩形 + 1 个三角形）
// 输出：output/mask.png（二值 mask）、output/result.png（标注结果）
//
// 用法：circle_count [图片路径]

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;

// ---- 所有可调参数集中在这里 ----
const char *kDefaultImage = "images/coins.png";
const char *kOutputDir = "output";

const int kMedianKernel = 5;      // 中值滤波核（奇数）
const double kThreshold = 175.0;  // 固定阈值：硬币比背景亮，用 THRESH_BINARY
const int kOpenKernel = 3;        // 开运算去小噪点
const int kCloseKernel = 5;       // 闭运算补外缘的暗环

const double kMinArea = 200.0;      // 面积下限，滤掉噪点
const double kMinFillRatio = 0.80;  // 填充率下限：面积 / 最小外接圆面积

struct Target {
    int index = 0;
    double area = 0.0;
    cv::Point2f center{0, 0};   // 由 moments 求得的形心
    cv::Point2f circleCenter{0, 0};
    float radius = 0.0f;
    double fillRatio = 0.0;     // 面积 / 最小外接圆面积
    double circularity = 0.0;   // 4*pi*A / P^2
};

bool saveImage(const fs::path &path, const cv::Mat &image) {
    if (image.empty() || !cv::imwrite(path.string(), image)) {
        std::cerr << "[错误] 保存失败：" << path.string() << std::endl;
        return false;
    }
    std::cout << "[保存] " << path.string() << std::endl;
    return true;
}

} // namespace

int main(int argc, char **argv) {
    const std::string inputPath = (argc > 1) ? argv[1] : kDefaultImage;

    // ---------- 1. 读取并检查 ----------
    const cv::Mat src = cv::imread(inputPath, cv::IMREAD_COLOR);
    if (src.empty()) {
        std::cerr << "[错误] 图片读取失败：" << inputPath << "\n"
                  << "        用法：circle_count <图片路径>" << std::endl;
        return 1;
    }
    std::cout << "图片读取成功：" << inputPath << "  " << src.cols << "x" << src.rows
              << "  ch=" << src.channels() << std::endl;

    std::error_code ec;
    fs::create_directories(kOutputDir, ec);
    if (ec) {
        std::cerr << "[错误] 无法创建输出目录：" << ec.message() << std::endl;
        return 1;
    }

    // ---------- 2. 灰度化 ----------
    cv::Mat gray;
    cv::cvtColor(src, gray, cv::COLOR_BGR2GRAY);

    // ---------- 3. 中值滤波 ----------
    // 中值滤波对"椒盐噪声/孤立亮点"最有效，而且不会像高斯模糊那样把边缘糊开，
    // 后面要算长度/面积/圆度，边缘保真比平滑更重要。
    cv::Mat blurred;
    cv::medianBlur(gray, blurred, kMedianKernel);

    // ---------- 4. 阈值分割 ----------
    // 目标比背景亮，所以用 THRESH_BINARY（亮 -> 白）。
    // 阈值固定为 175：背景亮度上限约 150（含噪声），硬币主体 220、内圈 185。
    cv::Mat mask;
    cv::threshold(blurred, mask, kThreshold, 255, cv::THRESH_BINARY);

    // ---------- 5. 形态学去噪 ----------
    const cv::Mat kClose = cv::getStructuringElement(cv::MORPH_ELLIPSE,
                                                     cv::Size(kCloseKernel, kCloseKernel));
    const cv::Mat kOpen = cv::getStructuringElement(cv::MORPH_ELLIPSE,
                                                    cv::Size(kOpenKernel, kOpenKernel));
    // 先闭（补硬币外缘那圈暗环），再开（去掉零散亮点）
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kClose);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kOpen);

    bool ok = true;
    ok &= saveImage(fs::path(kOutputDir) / "mask.png", mask);

    // ---------- 6. 提取轮廓 ----------
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::cout << "\n轮廓总数（含噪声与干扰）：" << contours.size() << std::endl;

    // ---------- 7. 面积过滤 + 形状过滤 ----------
    std::vector<Target> targets;
    int areaRejected = 0;
    int shapeRejected = 0;

    for (const auto &contour : contours) {
        const double area = cv::contourArea(contour);
        if (area < kMinArea) {
            ++areaRejected; // 太小的当噪点
            continue;
        }

        // 最小外接圆：用它的面积做"填充率"的分母
        cv::Point2f cc;
        float radius = 0.0f;
        cv::minEnclosingCircle(contour, cc, radius);
        const double circleArea = kPi * static_cast<double>(radius) * radius;
        const double fillRatio = (circleArea > 1e-6) ? area / circleArea : 0.0;

        // 圆度：4*pi*A / P^2，标准圆 = 1
        const double perimeter = cv::arcLength(contour, true);
        const double circularity =
            (perimeter > 1e-6) ? 4.0 * kPi * area / (perimeter * perimeter) : 0.0;

        // 形心（矩）。m00 为 0 时不能除，必须检查。
        const cv::Moments m = cv::moments(contour);
        cv::Point2f centroid(cc);
        if (std::abs(m.m00) > 1e-9) {
            centroid = cv::Point2f(static_cast<float>(m.m10 / m.m00),
                                   static_cast<float>(m.m01 / m.m00));
        }

        // 主判据用"填充率"：圆 ≈ 1.0，矩形 ≈ 0.64（对角线方向），三角形 ≈ 0.41。
        // 圆度看起来也能用（圆 1.0、正方形 0.785），但两者只差 0.21，
        // 加上轮廓离散化和噪声，边界太窄；填充率的区分度大得多。
        if (fillRatio < kMinFillRatio) {
            ++shapeRejected;
            continue;
        }

        Target t;
        t.index = static_cast<int>(targets.size());
        t.area = area;
        t.center = centroid;
        t.circleCenter = cc;
        t.radius = radius;
        t.fillRatio = fillRatio;
        t.circularity = circularity;
        targets.push_back(t);
    }

    // 按面积从大到小排序，输出稳定
    std::sort(targets.begin(), targets.end(),
              [](const Target &a, const Target &b) { return a.area > b.area; });
    for (std::size_t i = 0; i < targets.size(); ++i) {
        targets[i].index = static_cast<int>(i);
    }

    // ---------- 8. 画结果 ----------
    cv::Mat canvas = src.clone();
    for (const auto &t : targets) {
        const cv::Point center(cvRound(t.circleCenter.x), cvRound(t.circleCenter.y));
        // 外接圆（绿）
        cv::circle(canvas, center, cvRound(t.radius), cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
        // 轴对齐外接框（蓝），用来对比"框"和"圆"的差别
        cv::rectangle(canvas, cv::boundingRect(std::vector<cv::Point>{
                                  cv::Point(cvRound(t.circleCenter.x - t.radius),
                                            cvRound(t.circleCenter.y - t.radius)),
                                  cv::Point(cvRound(t.circleCenter.x + t.radius),
                                            cvRound(t.circleCenter.y + t.radius))}),
                      cv::Scalar(255, 128, 0), 1);
        // 形心（红）
        cv::drawMarker(canvas, cv::Point(cvRound(t.center.x), cvRound(t.center.y)),
                       cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 12, 2);

        char label[32];
        std::snprintf(label, sizeof(label), "#%d", t.index);
        cv::putText(canvas, label, center + cv::Point(-8, -cvRound(t.radius) - 6),
                    cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    }

    char summary[128];
    std::snprintf(summary, sizeof(summary), "circles: %d", static_cast<int>(targets.size()));
    cv::putText(canvas, summary, cv::Point(20, 34), cv::FONT_HERSHEY_SIMPLEX, 0.9,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    ok &= saveImage(fs::path(kOutputDir) / "result.png", canvas);

    // ---------- 9. 终端输出 ----------
    std::cout << "\n过滤统计：面积不足 " << areaRejected << " 个，形状不符 " << shapeRejected
              << " 个" << std::endl;
    std::cout << "\n检测到的圆形目标（按面积降序）：\n";
    std::printf("  %-4s %11s %17s %9s %10s %8s %8s\n", "id", "area(px2)", "center(u,v)",
                "radius", "bbox side", "fill", "circ");
    for (const auto &t : targets) {
        std::printf("  #%-3d %10.1f (%7.1f,%7.1f) %10.1f %10d %9.3f %9.3f\n", t.index, t.area,
                    t.center.x, t.center.y, t.radius, cvRound(t.radius * 2), t.fillRatio,
                    t.circularity);
    }

    const int count = static_cast<int>(targets.size());
    std::cout << "\n========== 目标总数：" << count << " ==========" << std::endl;
    if (count == 0) {
        std::cout << "未检测到圆形目标。请检查：mask 是否有白色区域 -> 阈值是否过高\n"
                     "-> 面积/填充率阈值是否过严。" << std::endl;
    } else {
        std::cout << "（本测试图真值：12 个圆 + 1 个矩形 + 1 个三角形，"
                     "矩形和三角形应被形状过滤排除）" << std::endl;
    }
    return ok ? 0 : 1;
}
