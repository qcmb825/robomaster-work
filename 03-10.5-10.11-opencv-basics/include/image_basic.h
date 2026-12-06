#pragma once

// 图片基本操作：加载 / 转换 / 裁剪 / 缩放 / 绘图 / 保存
// 本文件只声明"图片处理"这件事，不含程序流程和命令行参数解析。

#include <string>

#include <opencv2/core.hpp>

namespace ib {

// ROI 区域描述（图像坐标，左上角 + 宽高）
struct RoiSpec {
    int x = 0;
    int y = 0;
    int width = 0;
    int height = 0;
};

// 读取图片；失败时 out 为空、err 里给出原因
bool loadImage(const std::string &path, cv::Mat &out, std::string &err);

// 保存图片；失败时 err 里给出原因（imwrite 只返回 bool，不抛异常）
bool saveImage(const std::string &path, const cv::Mat &image, std::string &err);

// 颜色空间转换
cv::Mat toGray(const cv::Mat &bgr);
cv::Mat toHsv(const cv::Mat &bgr);

// 按图像尺寸算一个居中的 ROI（宽度、高度各取 1/2）
RoiSpec defaultCenterRoi(const cv::Mat &image);

// 裁剪 ROI：**先检查越界**，越界时返回 false 并说明哪里越界，绝不会拿非法矩形去截取
bool cropRoi(const cv::Mat &src, const RoiSpec &roi, cv::Mat &out, std::string &err);

// 按比例缩放
cv::Mat resizeBy(const cv::Mat &src, double scaleX, double scaleY);

// 在原图副本上绘图：矩形（ROI 位置）、圆点（中心）、对角线、文字
cv::Mat drawDemo(const cv::Mat &src, const RoiSpec &roi, const std::string &caption);

} // namespace ib
