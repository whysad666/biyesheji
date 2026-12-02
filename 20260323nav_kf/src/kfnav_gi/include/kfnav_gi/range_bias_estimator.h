#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <deque>
#include <map>

/**
 * @brief 每条链路的在线 δb/δs 配置。
 *
 * δb、δs 是相对初始化标定 b_init/s_cal 的修正量：
 *   b_total = b_init + δb
 *   s_total = s_cal + δs
 * q_b/q_s 为随机游走方差率（m^2/s、1/s）。
 * 可观测性由外部（KfNav）按 GNSS/几何条件给出。
 */
struct RangeBiasEstimatorConfig {
    bool enable_b = false;
    bool enable_s = false;
    double q_b = 0.01;         // m^2/s
    double q_s = 1.0e-4;       // 1/s
    double sigma_b0 = 0.5;     // m
    double sigma_s0 = 0.01;    // 无量纲
    double bias_clamp = 3.0;   // m
    double scale_clamp = 0.05; // 无量纲
    int dpred_window = 20;     // 判断 δs 是否有距离变化的窗口
    double min_dpred_std = 2.0; // m，低于此值时冻结 δs
    // 不可观测时冻结协方差（不按 q_b/q_s 增长），避免重新打开时增益过大。
    bool freeze_cov_when_unobservable = true;
    double p_bb_max = 1.0;     // m^2；<=0 表示不限制
    double p_ss_max = 1.0e-4;  // 无量纲^2；<=0 表示不限制
};

struct RangeBiasState {
    double b_init = 0.0;
    double s_cal = 1.0;
    double delta_b = 0.0;
    double delta_s = 0.0;
    double p_bb = 0.0;
    double p_ss = 0.0;
    double p_bs = 0.0;
    int64_t last_t_ns = 0;
    bool initialized = false;

    double bTotal() const { return b_init + delta_b; }
    double sTotal() const { return (s_cal + delta_s); }
};

class RangeBiasEstimator {
public:
    void configure(const RangeBiasEstimatorConfig &cfg);
    void reset();

    // 首次见到链路时用标定表初始化 δ=0；之后同步 b_init/s_cal，保留 δ。
    void ensureLink(int anchor_id, double b_init, double s_cal, int64_t t_ns);

    // 用当前 b_total/s_total 修正原始距离。
    double correctedRange(int anchor_id, double range, double tau, double v_r,
                          double elev, double k_cal) const;

    /**
     * @brief 导航更新之后调用；ν = range − (s_total·d_pred + b_total + τ·v_r + k·elev)。
     * @param pos_var_los 主滤波位置误差在视线方向的方差（m^2），并入 R。
     * @param observable_b 外部可观测性门控；false 时冻结 δb。
     * @param observable_s 外部可观测性门控；false 时冻结 δs。
     */
    void update(int anchor_id, int64_t t_ns,
                double d_pred, double range, double tau, double v_r, double elev,
                double k_cal, double sigma_range, double pos_var_los,
                bool observable_b, bool observable_s);

    const RangeBiasState *find(int anchor_id) const;
    double dpredStd(int anchor_id) const;

private:
    struct Link {
        RangeBiasState st;
        std::deque<double> dpred_hist;
    };

    RangeBiasEstimatorConfig cfg_;
    std::map<int, Link> links_;
};
