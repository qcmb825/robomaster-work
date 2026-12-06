#include "distance_filter.h"

#include <algorithm>
#include <vector>

namespace filtering {

void DistanceFilter::reset() {
    medianBuf_.clear();
    state_ = 0.0;
    lastT_ = 0.0;
    initialized_ = false;
}

double DistanceFilter::update(double t, double z, bool hasMeas) {
    if (!hasMeas) {
        // 没有测量：滤波状态保持，输出沿用上一次的估计（由调用方决定是否写空）
        return state_;
    }

    // ---- 1. 中值滤波（抑制单点尖峰） ----
    medianBuf_.push_back(z);
    const std::size_t win = static_cast<std::size_t>(std::max(1, p_.medianWindow));
    while (medianBuf_.size() > win) {
        medianBuf_.pop_front();
    }
    std::vector<double> tmp(medianBuf_.begin(), medianBuf_.end());
    std::sort(tmp.begin(), tmp.end());
    const double med = tmp[tmp.size() / 2];

    // ---- 2. 一阶低通 ----
    if (!initialized_) {
        // 初始化规则：首个样本直接作为初始状态（不做平滑），保证首帧无偏
        state_ = med;
        initialized_ = true;
    } else {
        state_ += p_.alpha * (med - state_);
    }
    lastT_ = t;
    return state_;
}

} // namespace filtering
