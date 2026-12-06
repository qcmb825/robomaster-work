// 第 7 阶段（10.26-11.8）：前哨站静态图片装甲板检测
//
// 用法：
//   armor_static [图片路径]
//   不给参数时使用 images/outpost_frame.png
//
// 输出（全部写到 output/）：
//   mask_target.png  实际目标颜色（红）mask
//   mask_blue.png    蓝色 mask（本图无蓝色目标时为空）
//   bars.png         灯条候选图（带编号、长度、宽度、倾角）
//   result.png       装甲板结果图（框 + 中心点 + 四角点编号 0..3）
//   detections.txt   与终端一致的检测信息
//
// 说明：
//   - 图片一律用项目内相对路径读取，不写死个人电脑的绝对路径；
//   - 检测流程全部由图像内容和几何条件决定，不含任何写死的目标坐标。

#include "armor_detector.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

namespace fs = std::filesystem;

namespace {

const char *kDefaultImage = "images/outpost_frame.png";
const char *kOutputDir = "output";

// imwrite 不抛异常，只返回 bool，必须显式检查
bool saveImage(const fs::path &path, const cv::Mat &image) {
    if (image.empty()) {
        std::cerr << "[错误] 待保存的图像为空：" << path.string() << std::endl;
        return false;
    }
    if (!cv::imwrite(path.string(), image)) {
        std::cerr << "[错误] 保存失败：" << path.string() << std::endl;
        return false;
    }
    std::cout << "[保存] " << path.string() << std::endl;
    return true;
}

void printPlate(std::ostream &os, std::size_t index, const armor::ArmorPlate &plate) {
    os << "[装甲板 " << index << "] color=" << armor::colorName(plate.color)
       << "  valid=" << (plate.valid ? 1 : 0) << "\n";
    os << "    bbox    : x=" << plate.bbox.x << " y=" << plate.bbox.y
       << " w=" << plate.bbox.width << " h=" << plate.bbox.height << "\n";
    os << std::fixed << std::setprecision(2);
    os << "    center  : (" << plate.center.x << ", " << plate.center.y << ")\n";
    for (int k = 0; k < 4; ++k) {
        static const char *names[4] = {"左上", "右上", "右下", "左下"};
        os << "    corner" << k << " (" << names[k] << ") : (" << plate.corners[k].x << ", "
           << plate.corners[k].y << ")\n";
    }
    os << "    灯条    : left=#" << plate.leftBarId << " right=#" << plate.rightBarId
       << "  平均长度=" << plate.barLengthAvg << "  间距/长度=" << plate.gapRatio << "\n";
    if (!plate.valid) {
        os << "    无效原因: " << plate.reject << "\n";
    }
}

} // namespace



int main(int argc, char **argv) {
    // 简易参数解析：第 1 个非选项参数是图片路径，
    // --min-area / --gap-max 用来做"故意调坏参数看会不会崩"的异常测试。
    const std::string progName = fs::path(argc > 0 ? argv[0] : "").filename().string();
    std::string inputPath = kDefaultImage;
    armor::DetectionParams params; // 默认参数见 armor_detector.h
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--min-area" && i + 1 < argc) {
            params.barMinArea = std::atof(argv[++i]);
        } else if (arg == "--gap-max" && i + 1 < argc) {
            params.pairMaxGapRatio = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--no-blue") {
            params.detectBlue = false;
        } else if (!arg.empty() && arg[0] != '-') {
            inputPath = arg;
        } else {
            std::cerr << "未知参数：" << arg << "\n"
                      << "用法：" << progName
                      << " [图片路径] [--min-area N] [--gap-max R] [--no-blue]" << std::endl;
            return 2;
        }
    }

    // ---------- 1. 读取并检查 ----------
    const cv::Mat src = cv::imread(inputPath, cv::IMREAD_COLOR);
    if (src.empty()) {
        std::cerr << "[错误] 图片读取失败：" << inputPath << "\n"
                  << "        可能原因：路径错误、文件不存在、或不是有效图片。\n"
                  << "        用法：" << (argc > 0 ? progName : "armor_static")
                  << " <图片路径>" << std::endl;
        return 1;
    }

    std::cout << "图片读取成功：" << inputPath << "\n"
              << "  宽度   : " << src.cols << " px\n"
              << "  高度   : " << src.rows << " px\n"
              << "  通道数 : " << src.channels() << std::endl;

    // ---------- 2. 准备输出目录 ----------
    std::error_code ec;
    fs::create_directories(kOutputDir, ec);
    if (ec) {
        std::cerr << "[错误] 无法创建输出目录 " << kOutputDir << "：" << ec.message()
                  << std::endl;
        return 1;
    }

    // ---------- 3. 单帧检测 ----------
    const armor::FrameResult result = armor::detectArmorPlates(src, params);

    std::cout << "\n灯条候选数量：" << result.bars.size() << std::endl;
    for (std::size_t i = 0; i < result.bars.size(); ++i) {
        const auto &bar = result.bars[i];
        std::printf("  #%-2zu %-4s center=(%7.1f,%7.1f) L=%5.1f W=%4.1f tilt=%4.1f area=%6.0f\n",
                    i, armor::colorName(bar.color), bar.center.x, bar.center.y, bar.length,
                    bar.width, bar.tiltDeg, bar.area);
    }

    std::cout << "\n装甲板候选数量：" << result.plates.size() << std::endl;

    // ---------- 4. 保存图片 ----------
    bool ok = true;
    ok &= saveImage(fs::path(kOutputDir) / "mask_target.png", result.maskRed);
    ok &= saveImage(fs::path(kOutputDir) / "mask_blue.png", result.maskBlue);
    ok &= saveImage(fs::path(kOutputDir) / "bars.png", armor::drawBars(src, result.bars));

    const cv::Mat plateCanvas = armor::drawPlates(src, result.plates);
    ok &= saveImage(fs::path(kOutputDir) / "result.png", plateCanvas);

    // ---------- 5. 输出结构化信息 ----------
    std::ostringstream report;
    report << "# 装甲板静态检测结果\n";
    report << "image=" << inputPath << " size=" << src.cols << "x" << src.rows << "\n";
    report << "bars=" << result.bars.size() << " plates=" << result.plates.size() << "\n";

    int validCount = 0;
    for (std::size_t i = 0; i < result.plates.size(); ++i) {
        printPlate(report, i, result.plates[i]);
        if (result.plates[i].valid) {
            ++validCount;
        }
    }
    report << "valid_plates=" << validCount << "\n";

    // 额外输出一张放大图：把第一块有效装甲板周围 3 倍放大，方便看四角点编号是否对
    for (const auto &plate : result.plates) {
        if (!plate.valid) {
            continue;
        }
        cv::Rect zoomRect = plate.bbox;
        const int pad = static_cast<int>(std::max(plate.bbox.width, plate.bbox.height) * 0.8f);
        zoomRect.x -= pad;
        zoomRect.y -= pad;
        zoomRect.width += 2 * pad;
        zoomRect.height += 2 * pad;
        zoomRect &= cv::Rect(0, 0, plateCanvas.cols, plateCanvas.rows);
        if (zoomRect.width > 8 && zoomRect.height > 8) {
            cv::Mat crop = plateCanvas(zoomRect).clone();
            cv::Mat zoomed;
            cv::resize(crop, zoomed, cv::Size(), 3.0, 3.0, cv::INTER_NEAREST);
            ok &= saveImage(fs::path(kOutputDir) / "result_zoom.png", zoomed);
        }
        break;
    }

    {
        std::ofstream fout(fs::path(kOutputDir) / "detections.txt");
        if (!fout.is_open()) {
            std::cerr << "[错误] 无法写入 output/detections.txt" << std::endl;
            ok = false;
        } else {
            fout << report.str();
            std::cout << "[保存] " << (fs::path(kOutputDir) / "detections.txt").string()
                      << std::endl;
        }
    }

    // 终端也打印同样的内容
    std::cout << "\n" << report.str();

    // ---------- 6. 结论 ----------
    if (validCount == 0) {
        // 没有候选不是错误：程序必须正常结束并给出明确提示
        std::cout << "\n[结论] 本图未检测到有效装甲板（0 个）。\n"
                  << "       请依次检查：颜色 mask 是否有白色区域 -> 灯条候选图是否有灯条\n"
                  << "       -> 配对参数是否过严（间距/长度比例）。" << std::endl;
    } else {
        std::cout << "\n[结论] 共检测到 " << validCount << " 块有效装甲板。" << std::endl;
    }

    if (!ok) {
        std::cerr << "有文件保存失败，请检查上面的错误信息。" << std::endl;
        return 1;
    }
    std::cout << "结果已保存到 " << kOutputDir << "/ 目录。" << std::endl;
    return 0;
}



