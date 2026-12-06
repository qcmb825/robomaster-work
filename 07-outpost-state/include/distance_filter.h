#pragma once

// 一维距离滤波：中值滤波 + 一阶低通
//
// 为什么选这个组合（对应题目要求的三项指标）：
//  - 异常点误差：题目在 n=150 注入 +0.40 m 的单点跳变。中值滤波对"单点尖峰"天生免疫
//    （窗口内中位数不受一个离群值影响），所以异常点误差几乎归零。
//  - 稳定段 MAE：一阶低通压高频噪声。α 越小压得越狠，但阶跃响应越慢。
//  - 阶跃响应延迟：题目要求 ≤0.25 s。一阶低通从 0.5 m 阶跃收敛到 ±0.05 m（10%）需要
//    ln(0.1)/ln(1-α) 个采样点；α=0.12 时约 18 点 = 0.18 s，留有余量。
//  中值滤波本身对阶跃几乎没有延迟（窗口 5 时约 2 个点），所以"先中值后低通"既能干掉
//  尖峰，又不牺牲阶跃响应。

#include <deque>

namespace filtering {

class DistanceFilter {
public:
    struct Params {
        int medianWindow = 5;   // 中值窗口（奇数）
        double alpha = 0.12;    // 一阶低通系数
    };

    // 注意：不能用 `DistanceFilter(const Params& p = Params())` 这种写法——
    // Params 的默认成员初始化器在类体内此时还未完成，GCC 会报
    // "default member initializer required before the end of its enclosing class"。
    // 因此拆成两个构造函数。
    DistanceFilter() { reset(); }
    explicit DistanceFilter(const Params &p) : p_(p) { reset(); }

    void reset();
    void setParams(const Params &p) {
        p_ = p;
        reset();
    }

    // 有测量时 hasMeas=true 并传入 z；无测量时 hasMeas=false 且返回值无意义（调用方留空）
    // 返回滤波后的距离（米）
    double update(double t, double z, bool hasMeas);

    bool initialized() const { return initialized_; }
    const Params &params() const { return p_; }

private:
    Params p_;
    std::deque<double> medianBuf_;
    double state_ = 0.0;    // 一阶低通的状态
    double lastT_ = 0.0;
    bool initialized_ = false;
};

} // namespace filtering
