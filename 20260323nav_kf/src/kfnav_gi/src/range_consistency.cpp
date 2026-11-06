#include "range_consistency.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace {
double median(std::vector<double> v) {
    if (v.empty()) {
        return 0.0;
    }
    std::sort(v.begin(), v.end());
    const size_t n = v.size();
    return (n % 2 == 1) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}
} // namespace

RangeConsistencyResult RangeConsistencyChecker::check(int anchor_id, int64_t t_ns,
                                                       double range_corr, double d_pred,
                                                       double sigma, double gate) {
    RangeConsistencyResult result;
    result.residual = d_pred - range_corr;

    auto &q = hist_[anchor_id];

    // 1) 硬门限（只挡 gross outlier）。
    if (!std::isfinite(result.residual) || std::fabs(result.residual) > gate) {
        result.accept = false;
        result.reason = 1;
        return result;
    }

    // 2) 2-3 帧距离率：已接受样本的 Δrange 与 Δd_pred 应一致。
    if (static_cast<int>(q.size()) >= std::max(1, cfg_.rate_frames)) {
        const Sample &ref = q[q.size() - static_cast<size_t>(cfg_.rate_frames)];
        const double dt = static_cast<double>(t_ns - ref.t_ns) * 1e-9;
        // UWB 实际约 0.7-1.6 Hz，2 帧间隔可到 3 s；1 s 的旧上限会让检查形同虚设。
        if (dt > 1e-3 && dt < 5.0) {
            const double dr = range_corr - ref.range_corr;
            const double dd = d_pred - ref.d_pred;
            const double diff = std::fabs(dr - dd);
            const double threshold = cfg_.rate_sigma * sigma * std::sqrt(2.0);
            if (diff > threshold) {
                result.accept = false;
                result.reason = 2;
                return result;
            }
        }
    }

    // 3) 窗口中位数：持续偏差不拒绝，但降权，留给 Phase 5 的 δb。
    Sample s;
    s.t_ns = t_ns;
    s.range_corr = range_corr;
    s.d_pred = d_pred;
    s.residual = result.residual;
    q.push_back(s);

    const size_t keep = static_cast<size_t>(std::max(cfg_.median_window, cfg_.rate_frames + 1));
    while (q.size() > keep) {
        q.pop_front();
    }

    std::vector<double> res;
    const size_t n = std::min(q.size(), static_cast<size_t>(std::max(1, cfg_.median_window)));
    res.reserve(n);
    for (size_t i = q.size() - n; i < q.size(); ++i) {
        res.push_back(q[i].residual);
    }
    result.median = median(res);
    if (std::fabs(result.median) > cfg_.median_sigma * sigma) {
        result.persistent_bias = true;
        result.weight = std::max(0.05, std::min(1.0, cfg_.bias_weight));
        result.reason = 3;
    }

    return result;
}
