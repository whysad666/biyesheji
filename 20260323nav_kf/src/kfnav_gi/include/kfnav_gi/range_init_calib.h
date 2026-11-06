#pragma once

#include <map>
#include <string>
#include <vector>

#include "range_types.h"

/**
 * @brief 动态初始化样本：e = range - s_cal*d_pred - k_cal*elev = b_i + tau*v_r。
 */
struct RangeInitSample {
    int anchor_id = -1;
    double t = 0.0;       // s，建议用相对 init 起点的秒数
    double range = 0.0;
    double d_pred = 0.0;
    double v_r = 0.0;
    double elev = 0.0;
    double s_cal = 1.0;
    double k_cal = 0.0;
    bool gnss_ok = false;
};

struct RangeInitLinkResult {
    int anchor_id = -1;
    double b = 0.0;
    double sigma_b = 0.0;
    int n = 0;
    double residual_std = 0.0;
    bool ok = false;
};

struct RangeInitResult {
    std::map<int, RangeInitLinkResult> links;
    double tau = 0.0;
    double sigma_tau = 0.0;
    double cond = 0.0;
    double residual_std = 0.0;
    double half_tau_diff = 0.0;
    bool ok = false;
    std::string message;
};

/**
 * @brief 多链路共享 tau 的稳健最小二乘：
 *        [b_1..b_N, tau] = argmin sum rho(range - s*d_pred - k*elev - b_i - tau*v_r)
 *
 * 使用 Huber IRLS；质量检查包含每链路样本数、sigma_tau、条件数、
 * 残差 std、前后半段 tau 差异。
 */
class RangeInitCalibrator {
public:
    void add(const RangeInitSample &sample);
    bool solve(RangeInitResult &out, std::string &message,
               int min_samples,
               double max_sigma_tau,
               double max_residual_std,
               int max_cond,
               double max_half_tau_diff,
               double min_vr_std,
               double gate);
    void reset();
    bool empty() const { return samples_.empty(); }
    size_t size() const;

private:
    std::map<int, std::vector<RangeInitSample>> samples_;
};
