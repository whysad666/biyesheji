#include "range_bias_estimator.h"

#include <algorithm>
#include <cmath>

void RangeBiasEstimator::configure(const RangeBiasEstimatorConfig &cfg) {
    cfg_ = cfg;
}

void RangeBiasEstimator::reset() {
    links_.clear();
}

void RangeBiasEstimator::ensureLink(int anchor_id, double b_init, double s_cal, int64_t t_ns) {
    auto it = links_.find(anchor_id);
    if (it == links_.end()) {
        Link link;
        link.st.b_init = b_init;
        link.st.s_cal = (s_cal > 1e-6) ? s_cal : 1.0;
        link.st.delta_b = 0.0;
        link.st.delta_s = 0.0;
        link.st.p_bb = cfg_.enable_b ? cfg_.sigma_b0 * cfg_.sigma_b0 : 0.0;
        link.st.p_ss = cfg_.enable_s ? cfg_.sigma_s0 * cfg_.sigma_s0 : 0.0;
        if (cfg_.p_bb_max > 0.0) {
            link.st.p_bb = std::min(link.st.p_bb, cfg_.p_bb_max);
        }
        if (cfg_.p_ss_max > 0.0) {
            link.st.p_ss = std::min(link.st.p_ss, cfg_.p_ss_max);
        }
        link.st.p_bs = 0.0;
        link.st.last_t_ns = t_ns;
        link.st.initialized = true;
        links_[anchor_id] = link;
        return;
    }

    // 标定表可能被动态初始化更新；同步先验，保留在线修正量。
    it->second.st.b_init = b_init;
    it->second.st.s_cal = (s_cal > 1e-6) ? s_cal : 1.0;
}

double RangeBiasEstimator::correctedRange(int anchor_id, double range, double tau, double v_r,
                                          double elev, double k_cal) const {
    auto it = links_.find(anchor_id);
    if (it == links_.end()) {
        return range;
    }
    const RangeBiasState &st = it->second.st;
    const double s = (st.sTotal() > 1e-6) ? st.sTotal() : 1.0;
    return (range - st.bTotal() - tau * v_r - k_cal * elev) / s;
}

void RangeBiasEstimator::update(int anchor_id, int64_t t_ns,
                                double d_pred, double range, double tau, double v_r,
                                double elev, double k_cal, double sigma_range,
                                double pos_var_los, bool observable_b, bool observable_s) {
    auto it = links_.find(anchor_id);
    if (it == links_.end()) {
        return;
    }
    Link &link = it->second;
    RangeBiasState &st = link.st;

    const double dt =
        (st.last_t_ns > 0 && t_ns > st.last_t_ns) ? static_cast<double>(t_ns - st.last_t_ns) * 1e-9 : 0.0;
    st.last_t_ns = t_ns;

    // d_pred 窗口用于判断距离是否有变化（δs 可观测性）。
    link.dpred_hist.push_back(d_pred);
    const size_t keep = static_cast<size_t>(std::max(2, cfg_.dpred_window));
    while (link.dpred_hist.size() > keep) {
        link.dpred_hist.pop_front();
    }

    if (!cfg_.enable_b) {
        observable_b = false;
    }
    if (!cfg_.enable_s || dpredStd(anchor_id) < cfg_.min_dpred_std) {
        observable_s = false;
    }

    // 随机游走预测：不可观时冻结对应方差（可配置），并设上限。
    // 否则长时间冻结后 P_bb 持续增长，重新打开时单帧更新会大跳。
    if (dt > 0.0) {
        const bool prop_b = cfg_.enable_b &&
                            (!cfg_.freeze_cov_when_unobservable || observable_b);
        const bool prop_s = cfg_.enable_s &&
                            (!cfg_.freeze_cov_when_unobservable || observable_s);
        if (prop_b) {
            st.p_bb += cfg_.q_b * dt;
        }
        if (prop_s) {
            st.p_ss += cfg_.q_s * dt;
        }
        if (cfg_.p_bb_max > 0.0) {
            st.p_bb = std::min(st.p_bb, cfg_.p_bb_max);
        }
        if (cfg_.p_ss_max > 0.0) {
            st.p_ss = std::min(st.p_ss, cfg_.p_ss_max);
        }
    }

    if (!observable_b && !observable_s) {
        return;
    }

    // 量测先验 h0 用初始化标定，状态 [δb, δs] 是相对它的修正。
    const double b_init = st.b_init;
    const double s_init = (st.s_cal > 1e-6) ? st.s_cal : 1.0;
    const double h0 = s_init * d_pred + b_init + tau * v_r + k_cal * elev;
    const double nu = range - h0;

    Eigen::MatrixXd H(1, 2);
    H(0, 0) = 1.0;
    H(0, 1) = d_pred;

    Eigen::Matrix2d P;
    P << st.p_bb, st.p_bs,
         st.p_bs, st.p_ss;

    const double R =
        std::max(1e-6, sigma_range * sigma_range + std::max(0.0, pos_var_los));
    Eigen::Matrix<double, 1, 1> S = H * P * H.transpose();
    S(0, 0) += R;

    Eigen::Vector2d K = P * H.transpose() / S(0, 0);
    if (!observable_b) {
        K(0) = 0.0;
    }
    if (!observable_s) {
        K(1) = 0.0;
    }

    const Eigen::Vector2d dx = K * nu;
    st.delta_b += dx(0);
    st.delta_s += dx(1);

    // Joseph 形式，任意次优 K 也保持 PSD。
    const Eigen::Matrix2d IKH = Eigen::Matrix2d::Identity() - K * H;
    P = IKH * P * IKH.transpose() + K * R * K.transpose();
    P = 0.5 * (P + P.transpose());

    st.delta_b = std::max(-cfg_.bias_clamp, std::min(cfg_.bias_clamp, st.delta_b));
    st.delta_s = std::max(-cfg_.scale_clamp, std::min(cfg_.scale_clamp, st.delta_s));
    st.p_bb = std::max(0.0, P(0, 0));
    st.p_bs = 0.5 * (P(0, 1) + P(1, 0));
    st.p_ss = std::max(0.0, P(1, 1));
    if (cfg_.p_bb_max > 0.0) {
        st.p_bb = std::min(st.p_bb, cfg_.p_bb_max);
    }
    if (cfg_.p_ss_max > 0.0) {
        st.p_ss = std::min(st.p_ss, cfg_.p_ss_max);
    }
}

const RangeBiasState *RangeBiasEstimator::find(int anchor_id) const {
    auto it = links_.find(anchor_id);
    return (it == links_.end()) ? nullptr : &it->second.st;
}

double RangeBiasEstimator::dpredStd(int anchor_id) const {
    auto it = links_.find(anchor_id);
    if (it == links_.end() || it->second.dpred_hist.size() < 2) {
        return 0.0;
    }
    const auto &h = it->second.dpred_hist;
    double mean = 0.0;
    for (double v : h) {
        mean += v;
    }
    mean /= static_cast<double>(h.size());
    double var = 0.0;
    for (double v : h) {
        var += (v - mean) * (v - mean);
    }
    var /= static_cast<double>(h.size() - 1);
    return std::sqrt(std::max(0.0, var));
}
