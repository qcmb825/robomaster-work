// 10.5–10.11 任务：OpenCV 图片基本操作
//
// 流程：读取并检查 -> 输出宽/高/通道 -> 灰度图 -> HSV 图 -> 裁剪 ROI -> 缩放
//       -> 在原图副本上绘图 -> 保存结果 -> 显示并等待按键
//
// 用法：
//   image_basics                      使用 images/input.jpg
//   image_basics path/to/other.jpg    指定其他图片
//   image_basics --no-window          不弹窗口（无 GUI 环境/自动化时用）
//   image_basics --roi 900 500 300 300  自定义 ROI（用来测试越界检查）
//
// 输出（output/ 不存在会自动创建）：
//   gray.png  hsv.png  roi.png  resized.png  result.png
//
// 任务书要求"本周只做图片基本操作，不加入滤波/阈值/形态学"——本文件确实只做了
// cvtColor / Rect 裁剪 / resize / 绘图，没有 threshold、没有 inRange、没有 morphology。

#include "image_basic.h"

#include <opencv2/highgui.hpp>

#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#ifdef _WIN32
#include <windows.h>
#endif
namespace fs = std::filesystem;

namespace {

const char *kDefaultImage = "images/input.jpg";
const char *kOutputDir = "output";
const char *kWindowName = "image_basics";

} // namespace



int main(int argc, char **argv) {
    #ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
    #endif
    
    const std::string progName = fs::path(argc > 0 ? argv[0] : "").filename().string();
    std::string inputPath = kDefaultImage;
    bool showWindow = true;
    bool useCustomRoi = false;
    ib::RoiSpec customRoi;

    // ---- 参数解析 ----
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--no-window") {
            showWindow = false;
        } else if (arg == "--roi" && i + 4 < argc) {
            customRoi.x = std::atoi(argv[++i]);
            customRoi.y = std::atoi(argv[++i]);
            customRoi.width = std::atoi(argv[++i]);
            customRoi.height = std::atoi(argv[++i]);
            useCustomRoi = true;
        } else if (!arg.empty() && arg[0] != '-') {
            inputPath = arg;
        } else {
            std::cerr << "未知参数：" << arg << "\n用法：" << progName
                      << " [图片路径] [--no-window] [--roi x y w h]" << std::endl;
            return 2;
        }
    }

    // ---- 1. 读取并检查 ----
    cv::Mat src;
    std::string err;
    if (!ib::loadImage(inputPath, src, err)) {
        std::cerr << "[错误] " << err << "\n"
                  << "        用法：" << progName << " [图片路径]" << std::endl;
        return 1; // 读到空图立即结束，绝不对空 Mat 调用 OpenCV 函数
    }
    std::cout << "图片读取成功：" << inputPath << "\n"
              << "  宽度   : " << src.cols << " px\n"
              << "  高度   : " << src.rows << " px\n"
              << "  通道数 : " << src.channels() << "\n"
              << "  总像素 : " << static_cast<long long>(src.total()) << std::endl;

    // ---- 2. 创建输出目录（不存在就建，不能因为目录缺失直接崩）----
    std::error_code ec;
    fs::create_directories(kOutputDir, ec);
    if (ec) {
        std::cerr << "[错误] 无法创建输出目录 " << kOutputDir << "：" << ec.message()
                  << std::endl;
        return 1;
    }

    bool ok = true;
    auto save = [&ok](const std::string &name, const cv::Mat &img) {
        std::string e;
        if (!ib::saveImage((fs::path(kOutputDir) / name).string(), img, e)) {
            std::cerr << "[错误] " << e << std::endl;
            ok = false;
        } else {
            std::cout << "[保存] " << (fs::path(kOutputDir) / name).string() << std::endl;
        }
    };

    // ---- 3. 灰度图 / HSV 图 ----
    const cv::Mat gray = ib::toGray(src);
    save("gray.png", gray);
    std::cout << "  灰度图通道数：" << gray.channels() << "（1 = 已转成单通道）" << std::endl;

    const cv::Mat hsv = ib::toHsv(src);
    save("hsv.png", hsv);

    // ---- 4. 裁剪 ROI（先检查越界）----
    const ib::RoiSpec roi = useCustomRoi ? customRoi : ib::defaultCenterRoi(src);
    cv::Mat roiImage;
    if (!ib::cropRoi(src, roi, roiImage, err)) {
        // 越界不是致命错误：提示后跳过 ROI 相关输出，其他步骤继续
        std::cerr << "[警告] " << err << "\n        已跳过 ROI 裁剪（程序继续运行）"
                  << std::endl;
    } else {
        std::cout << "  ROI    : x=" << roi.x << " y=" << roi.y << " w=" << roi.width
                  << " h=" << roi.height << std::endl;
        save("roi.png", roiImage);
    }

    // ---- 5. 缩放 ----
    const cv::Mat resized = ib::resizeBy(src, 0.5, 0.5);
    std::cout << "  缩放后 : " << resized.cols << " x " << resized.rows
              << "（预期 " << src.cols / 2 << " x " << src.rows / 2 << "）" << std::endl;
    save("resized.png", resized);

    // ---- 6. 绘图（在副本上画，原图不动）----
    const std::string caption = inputPath + "  " + std::to_string(src.cols) + "x" +
                                std::to_string(src.rows) + "  ch=" +
                                std::to_string(src.channels());
    const cv::Mat canvas = ib::drawDemo(src, roi, caption);
    save("result.png", canvas);

    // ---- 7. 显示（imshow + waitKey）----
    if (showWindow) {
        try {
            cv::imshow(kWindowName, canvas);
            std::cout << "\n已弹出窗口，按任意键关闭……" << std::endl;
            const int key = cv::waitKey(0); // 0 = 一直等到按键
            std::cout << "按键值：" << key << "，窗口已关闭。" << std::endl;
            cv::destroyAllWindows();
        } catch (const cv::Exception &e) {
            // 无显示环境/远程无 GUI 时会走到这里，属于可预期情况
            std::cout << "[提示] 当前环境无法开窗口（" << e.what()
                      << "），可用 --no-window 跳过显示。" << std::endl;
        }
    } else {
        std::cout << "\n（--no-window：跳过 imshow/waitKey）" << std::endl;
    }

    if (!ok) {
        std::cerr << "有文件保存失败，请检查上面的错误信息。" << std::endl;
        return 1;
    }
    std::cout << "全部结果已保存到 " << kOutputDir << "/ 目录。" << std::endl;
    return 0;
}


