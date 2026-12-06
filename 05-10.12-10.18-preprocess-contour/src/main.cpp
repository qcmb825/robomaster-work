// 第 6 周任务（10.12-10.18）：OpenCV 预处理、阈值、轮廓目标检测（方案一）
//
// 指定练习图 images/input.png（960x640）：
//   6 个深绿色主体 + 3 个黄色干扰图形 + 少量绿色小点 + 主体内部浅色小孔
//   要检测：6 个较大的绿色图形；要排除：黄色图形和小面积绿色噪点
//
// 任务书要求的步骤与文件名，全部照做：
//   路线一（灰度）：cvtColor -> GaussianBlur 5x5 -> threshold(120, BINARY_INV)
//                   -> output/fixed_blur_gray.png、output/fixed_mask_gray.png
//   路线二（HSV） ：medianBlur 5 -> cvtColor HSV -> inRange((35,80,80),(85,255,255))
//                   -> output/fixed_blur_color.png、output/fixed_mask_hsv.png
//   四种形态学（都以 fixed_mask_hsv 为输入，各自独立处理、各自保存）：
//                   erode 3x3 -> fixed_eroded.png
//                   dilate 3x3 -> fixed_dilated.png
//                   morphologyEx OPEN 3x3 -> fixed_opened.png
//                   morphologyEx CLOSE 7x7 -> fixed_closed.png
//   检测：对 fixed_opened 做 findContours(RETR_EXTERNAL, CHAIN_APPROX_SIMPLE)
//         面积 < 100 的轮廓丢掉；同时画 boundingRect 和 minAreaRect；
//         用 moments 算中心（先检查 m00）；终端输出面积/中心/总数
//         -> output/fixed_result.png
//
// 用法：contour_detect [图片路径] [--hsv-empty] [--scale 0.5]
//   --hsv-empty  把 HSV 范围临时改成 H=0~10（任务书要求的目标为空的异常测试）
//   --scale S    先按比例缩放图像再处理（观察面积阈值是否需要调整）

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

const char *kDefaultImage = "images/input.png";
const char *kOutputDir = "output";

// ---- 两条路线的起始参数（与任务书给的数值一致）----
const int kGaussKernel = 5;     // 高斯核 5x5
const double kGrayThreshold = 120.0;  // 灰度阈值 120
const int kMedianKernel = 5;    // 中值核 5
const int kHsvLow[3] = {35, 80, 80};
const int kHsvHigh[3] = {85, 255, 255};
// 异常测试用的"空"范围 H=0~10
const int kHsvEmptyLow[3] = {0, 80, 80};
const int kHsvEmptyHigh[3] = {10, 255, 255};

const double kMinContourArea = 100.0; // 面积下限

bool saveImage(const fs::path &path, const cv::Mat &image) {
    if (image.empty()) {
        std::cerr << "[错误] 图像为空，跳过保存：" << path.string() << std::endl;
        return false;
    }
    if (!cv::imwrite(path.string(), image)) {
        std::cerr << "[错误] 保存失败：" << path.string() << std::endl;
        return false;
    }
    std::cout << "[保存] " << path.string() << std::endl;
    return true;
}

struct Target {
    int index = 0;
    double area = 0.0;
    cv::Point2f center{0, 0};
    cv::Rect bbox;
    cv::RotatedRect rotRect;
};

} // namespace



int main(int argc, char **argv) {
    const std::string progName = fs::path(argc > 0 ? argv[0] : "").filename().string();
    std::string inputPath = kDefaultImage;
    bool hsvEmpty = false;
    double scale = 1.0;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--hsv-empty") {
            hsvEmpty = true;
        } else if (arg == "--scale" && i + 1 < argc) {
            scale = std::atof(argv[++i]);
        } else if (!arg.empty() && arg[0] != '-') {
            inputPath = arg;
        } else {
            std::cerr << "未知参数：" << arg << "\n用法：" << progName
                      << " [图片路径] [--hsv-empty] [--scale S]" << std::endl;
            return 2;
        }
    }

    // ---------- 1. 读取并检查 ----------
    cv::Mat src = cv::imread(inputPath, cv::IMREAD_COLOR);
    if (src.empty()) {
        std::cerr << "[错误] 图片读取失败：" << inputPath << "\n"
                  << "        可能原因：路径错误、文件不存在、或不是图片格式。\n"
                  << "        用法：" << progName << " <图片路径>" << std::endl;
        return 1;
    }
    std::cout << "图片读取成功：" << inputPath << "\n"
              << "  宽度   : " << src.cols << "\n"
              << "  高度   : " << src.rows << "\n"
              << "  通道数 : " << src.channels() << std::endl;

    if (scale != 1.0) {
        cv::Mat scaled;
        cv::resize(src, scaled, cv::Size(), scale, scale, cv::INTER_AREA);
        std::cout << "  已按比例 " << scale << " 缩放 -> " << scaled.cols << " x "
                  << scaled.rows << "（面积按 " << scale * scale
                  << " 倍变化，面积阈值需要同比调整）" << std::endl;
        src = scaled;
    }

    std::error_code ec;
    fs::create_directories(kOutputDir, ec);
    if (ec) {
        std::cerr << "[错误] 无法创建输出目录：" << ec.message() << std::endl;
        return 1;
    }

    bool ok = true;

    // =====================================================================
    // 路线一：灰度 + 固定阈值
    // =====================================================================
    cv::Mat gray;
    cv::cvtColor(src, gray, cv::COLOR_BGR2GRAY);

    cv::Mat blurGray;
    // 高斯核必须是奇数；5x5 对这张 960x640 的图足够，核再大绿色主体边缘会糊
    cv::GaussianBlur(gray, blurGray, cv::Size(kGaussKernel, kGaussKernel), 0);
    ok &= saveImage(fs::path(kOutputDir) / "fixed_blur_gray.png", blurGray);

    cv::Mat maskGray;
    // 绿色主体在灰度图上比米白背景暗，所以用 THRESH_BINARY_INV（暗 -> 白）
    cv::threshold(blurGray, maskGray, kGrayThreshold, 255, cv::THRESH_BINARY_INV);
    ok &= saveImage(fs::path(kOutputDir) / "fixed_mask_gray.png", maskGray);

    // =====================================================================
    // 路线二：HSV + inRange
    // =====================================================================
    cv::Mat blurColor;
    cv::medianBlur(src, blurColor, kMedianKernel);
    ok &= saveImage(fs::path(kOutputDir) / "fixed_blur_color.png", blurColor);

    cv::Mat hsv;
    cv::cvtColor(blurColor, hsv, cv::COLOR_BGR2HSV);

    const int *lo = hsvEmpty ? kHsvEmptyLow : kHsvLow;
    const int *hi = hsvEmpty ? kHsvEmptyHigh : kHsvHigh;
    if (hsvEmpty) {
        std::cout << "\n[异常测试] HSV 范围已改为 H=" << lo[0] << "~" << hi[0]
                  << "，预期找不到绿色目标。" << std::endl;
    }

    cv::Mat maskHsv;
    cv::inRange(hsv, cv::Scalar(lo[0], lo[1], lo[2]), cv::Scalar(hi[0], hi[1], hi[2]),
                maskHsv);
    ok &= saveImage(fs::path(kOutputDir) / "fixed_mask_hsv.png", maskHsv);

    // =====================================================================
    // 四种形态学操作：全部以 fixed_mask_hsv 为输入，各自独立，不串成链
    // =====================================================================
    const cv::Mat k3 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    const cv::Mat k7 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7));

    cv::Mat eroded;
    cv::erode(maskHsv, eroded, k3);
    ok &= saveImage(fs::path(kOutputDir) / "fixed_eroded.png", eroded);

    cv::Mat dilated;
    cv::dilate(maskHsv, dilated, k3);
    ok &= saveImage(fs::path(kOutputDir) / "fixed_dilated.png", dilated);

    cv::Mat opened;
    cv::morphologyEx(maskHsv, opened, cv::MORPH_OPEN, k3);
    ok &= saveImage(fs::path(kOutputDir) / "fixed_opened.png", opened);

    cv::Mat closed;
    cv::morphologyEx(maskHsv, closed, cv::MORPH_CLOSE, k7);
    ok &= saveImage(fs::path(kOutputDir) / "fixed_closed.png", closed);

    // =====================================================================
    // 轮廓检测：用开运算结果（本题要去掉小绿点）
    // =====================================================================
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(opened, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::cout << "\n开运算后轮廓总数：" << contours.size() << std::endl;

    std::vector<Target> targets;
    std::cout << "\n各轮廓面积（面积 < " << kMinContourArea << " 的被过滤）：" << std::endl;

    for (const auto &contour : contours) {
        const double area = cv::contourArea(contour);
        if (area < kMinContourArea) {
            std::printf("  面积 %8.1f  -> 过滤（噪点）\n", area);
            continue;
        }

        Target t;
        t.area = area;
        t.bbox = cv::boundingRect(contour);
        t.rotRect = cv::minAreaRect(contour);

        // moments 求中心：m00 为 0 说明轮廓退化，不能做除法
        const cv::Moments m = cv::moments(contour);
        if (std::abs(m.m00) < 1e-9) {
            std::printf("  面积 %8.1f  -> 跳过（m00≈0，退化为零面积轮廓）\n", area);
            continue;
        }
        t.center = cv::Point2f(static_cast<float>(m.m10 / m.m00),
                              static_cast<float>(m.m01 / m.m00));
        targets.push_back(t);
    }

    // 按面积从大到小排序后重新编号，输出稳定
    std::sort(targets.begin(), targets.end(),
              [](const Target &a, const Target &b) { return a.area > b.area; });
    for (std::size_t i = 0; i < targets.size(); ++i) {
        targets[i].index = static_cast<int>(i);
    }

    // =====================================================================
    // 画结果：boundingRect（蓝）与 minAreaRect（红）同时画，便于对比
    // =====================================================================
    cv::Mat canvas = src.clone();
    for (const auto &t : targets) {
        cv::rectangle(canvas, t.bbox, cv::Scalar(255, 0, 0), 2);

        cv::Point2f pts[4];
        t.rotRect.points(pts);
        for (int k = 0; k < 4; ++k) {
            cv::line(canvas, pts[k], pts[(k + 1) % 4], cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
        }

        cv::circle(canvas, cv::Point(cvRound(t.center.x), cvRound(t.center.y)), 4,
                   cv::Scalar(0, 255, 255), cv::FILLED);
        cv::circle(canvas, cv::Point(cvRound(t.center.x), cvRound(t.center.y)), 8,
                   cv::Scalar(0, 255, 255), 1, cv::LINE_AA);

        char label[64];
        std::snprintf(label, sizeof(label), "#%d", t.index);
        cv::putText(canvas, label, t.bbox.tl() + cv::Point(2, -5), cv::FONT_HERSHEY_SIMPLEX,
                    0.6, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    }

    char summary[96];
    std::snprintf(summary, sizeof(summary), "targets: %d", static_cast<int>(targets.size()));
    cv::putText(canvas, summary, cv::Point(20, 34), cv::FONT_HERSHEY_SIMPLEX, 0.9,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    ok &= saveImage(fs::path(kOutputDir) / "fixed_result.png", canvas);

    // =====================================================================
    // 终端输出
    // =====================================================================
    std::cout << "\n检测到的目标（按面积降序）：" << std::endl;
    std::printf("  %-4s %12s %18s %22s %22s\n", "id", "area(px2)", "center(u,v)",
                "boundingRect(x,y,w,h)", "minAreaRect(cx,cy,w,h)");
    for (const auto &t : targets) {
        std::printf("  #%-3d %12.1f (%8.1f,%8.1f) %14d,%4d,%4d,%4d %10.1f,%6.1f,%5.1f,%5.1f\n",
                    t.index, t.area, t.center.x, t.center.y, t.bbox.x, t.bbox.y,
                    t.bbox.width, t.bbox.height, t.rotRect.center.x, t.rotRect.center.y,
                    t.rotRect.size.width, t.rotRect.size.height);
    }

    const int count = static_cast<int>(targets.size());
    std::cout << "\n========== 最终目标总数：" << count << " ==========" << std::endl;
    if (count == 0) {
        std::cout << "[提示] 本图没有检出目标。请按顺序检查：\n"
                     "  1) fixed_mask_hsv.png 里是否有白色区域（分割是否正确）\n"
                     "  2) fixed_opened.png 里绿色主体是否还在（开运算是否过度）\n"
                     "  3) 面积阈值是否高于主体面积\n"
                     "  程序正常结束，这不是崩溃。" << std::endl;
    } else {
        std::cout << "（方案一真值：6 个绿色主体；黄色干扰图形和小绿点应被排除）"
                  << std::endl;
    }

    return ok ? 0 : 1;
}


