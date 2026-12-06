#include "image_basic.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>

namespace ib {

bool loadImage(const std::string &path, cv::Mat &out, std::string &err) {
    out = cv::imread(path, cv::IMREAD_COLOR);
    if (out.empty()) {
        err = "图片读取失败：" + path +
              "（路径不对、文件不存在，或者不是 OpenCV 能识别的图片格式）";
        return false;
    }
    err.clear();
    return true;
}

bool saveImage(const std::string &path, const cv::Mat &image, std::string &err) {
    if (image.empty()) {
        err = "待保存的图像为空：" + path;
        return false;
    }
    // imwrite 不会抛异常，只会返回 false（目录不存在、没写权限、扩展名不支持等）
    if (!cv::imwrite(path, image)) {
        err = "保存失败：" + path + "（检查目录是否存在、是否有写权限、扩展名是否受支持）";
        return false;
    }
    err.clear();
    return true;
}

cv::Mat toGray(const cv::Mat &bgr) {
    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    return gray;
}

cv::Mat toHsv(const cv::Mat &bgr) {
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    return hsv;
}

RoiSpec defaultCenterRoi(const cv::Mat &image) {
    RoiSpec roi;
    roi.width = image.cols / 2;
    roi.height = image.rows / 2;
    roi.x = (image.cols - roi.width) / 2;
    roi.y = (image.rows - roi.height) / 2;
    return roi;
}

bool cropRoi(const cv::Mat &src, const RoiSpec &roi, cv::Mat &out, std::string &err) {
    if (roi.width <= 0 || roi.height <= 0) {
        err = "ROI 宽高必须为正数（当前 " + std::to_string(roi.width) + "x" +
              std::to_string(roi.height) + "）";
        return false;
    }
    if (roi.x < 0 || roi.y < 0 || roi.x + roi.width > src.cols ||
        roi.y + roi.height > src.rows) {
        err = "ROI 超出图像范围：ROI = (" + std::to_string(roi.x) + "," + std::to_string(roi.y) +
              "," + std::to_string(roi.width) + "," + std::to_string(roi.height) +
              ")，图像 = " + std::to_string(src.cols) + "x" + std::to_string(src.rows);
        return false;
    }
    out = src(cv::Rect(roi.x, roi.y, roi.width, roi.height)).clone(); // clone：独立拥有数据
    err.clear();
    return true;
}

cv::Mat resizeBy(const cv::Mat &src, double scaleX, double scaleY) {
    cv::Mat out;
    cv::resize(src, out, cv::Size(), scaleX, scaleY, cv::INTER_LINEAR);
    return out;
}

cv::Mat drawDemo(const cv::Mat &src, const RoiSpec &roi, const std::string &caption) {
    cv::Mat canvas = src.clone(); // 在副本上画，输入图片不被修改

    // 矩形：标出 ROI 的范围
    cv::rectangle(canvas, cv::Rect(roi.x, roi.y, roi.width, roi.height),
                  cv::Scalar(0, 255, 0), 2);

    // 圆点：图像正中，半径随图尺寸自适应（短边的 1/20）
    const cv::Point center(src.cols / 2, src.rows / 2);
    const int radius = std::max(4, std::min(src.cols, src.rows) / 20);
    cv::circle(canvas, center, radius, cv::Scalar(0, 0, 255), cv::FILLED);

    // 直线：左上到右下
    cv::line(canvas, cv::Point(0, 0), cv::Point(src.cols - 1, src.rows - 1),
             cv::Scalar(255, 0, 0), 2, cv::LINE_AA);

    // 文字：左上角
    cv::putText(canvas, caption, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                cv::Scalar(0, 255, 255), 2, cv::LINE_AA);

    return canvas;
}

} // namespace ib
