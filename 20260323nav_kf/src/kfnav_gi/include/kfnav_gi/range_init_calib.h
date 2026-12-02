#pragma once

#include <map>
#include <string>
#include <vector>

#include "range_types.h"

/**
 * @brief 动态初始化样本：range = s_i*d_pred + b_i + k_cal*elev。
 *
 * τ 不再参与估计；v_r 字段保留仅为兼容旧日志。
 */
struct RangeInitSample {
    int anchor_id = -1;
    double t = 0.0;       // s，相对 init 起点的秒数
    double range = 0.0;
    double d_pred = 0.0;
    double v_r = 0.0;     // 保留字段，s/b 模型不使用
    double elev = 0.0;
    double s_cal = 1.0;   // 表中原有尺度，仅用于中位数门限初值
    double k_cal = 0.0;
    bool gnss_ok = false;
};

struct RangeInitLinkResult {
    int anchor_id = -1;
    double b = 0.0;
    double sigma_b = 0.0;
    double s = 1.0;       // 估计尺度；未估计时为 1
    double sigma_s = 0.0; // 未估计时为 0
    int n = 0;
    double residual_std = 0.0;
    bool ok = false;
};

struct RangeInitResult {
    std::map<int, RangeInitLinkResult> links;
    double tau = 0.0;          // s/b 模型下恒为 0，保留字段兼容日志
    double sigma_tau = 0.0;
    double cond = 0.0;
    double residual_std = 0.0;
    double half_tau_diff = 0.0;
    bool ok = false;
    std::string message;
};

/**
 * @brief 动态初始化：model = s_i*d_pred + b_i + k*elev（不估 τ）。
 *
 * 每条链路独立做 Huber IRLS：
 *   - 若窗口内 std(d_pred) 足够大，拟合 [s_i, b_i]；
 *   - 否则退化为 s_i=1，只拟合 b_i；
 *   - s 超限时裁剪并重拟合 b。
 */
class RangeInitCalibrator {
public:
    void add(const RangeInitSample &sample);
    bool solve(RangeInitResult &out, std::string &message,
               int min_samples,
               double max_residual_std,
               int max_cond,
               double gate,
               bool estimate_scale,
               double min_d_pred_std,
               double max_sigma_s,
               double scale_clamp);
    void reset();
    bool empty() const { return samples_.empty(); }
    size_t size() const;

private:
    std::map<int, std::vector<RangeInitSample>> samples_;
};
