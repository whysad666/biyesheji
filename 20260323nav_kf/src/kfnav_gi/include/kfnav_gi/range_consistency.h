#pragma once

#include <cstdint>
#include <deque>
#include <map>

/**
 * @brief UWB 一致性检查结果。
 *
 * accept=false   : 当前帧不进入 EKF；
 * accept=true    : 进入 EKF；weight<1 表示持续偏差，R 会被放大；
 * persistent_bias: 窗口残差中位数超限，Phase 5 可作为 δb 观测。
 */
struct RangeConsistencyResult {
    bool accept = true;
    double weight = 1.0;
    int reason = 0; // 0=accepted, 1=hard gate, 2=rate jump, 3=persistent bias
    bool persistent_bias = false;
    double residual = 0.0;
    double median = 0.0;
};

struct RangeConsistencyConfig {
    bool enable = false;
    int rate_frames = 2;          // 2-3 帧距离率
    double rate_sigma = 3.0;      // 距离率门限倍数
    int median_window = 7;        // 残差中位数窗口
    double median_sigma = 2.0;    // 中位数门限倍数
    double bias_weight = 0.5;     // 持续偏差时 R 放大倍数的倒数
};

/**
 * @brief 每链路维护最近若干帧的“已接受”样本，用于：
 *        1) 2-3 帧距离率检查；
 *        2) 窗口残差中位数（持续偏差）。
 *
 * 被硬门限/距离率拒绝的帧不进入历史，避免污染后续判断。
 */
class RangeConsistencyChecker {
public:
    void configure(const RangeConsistencyConfig &cfg) { cfg_ = cfg; }

    RangeConsistencyResult check(int anchor_id, int64_t t_ns,
                                 double range_corr, double d_pred,
                                 double sigma, double gate);

    void reset() { hist_.clear(); }

private:
    struct Sample {
        int64_t t_ns = 0;
        double range_corr = 0.0;
        double d_pred = 0.0;
        double residual = 0.0;
    };

    RangeConsistencyConfig cfg_;
    std::map<int, std::deque<Sample>> hist_;
};
