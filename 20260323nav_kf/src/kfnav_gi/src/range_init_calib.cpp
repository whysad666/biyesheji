#include "range_init_calib.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <sstream>
#include <vector>

#include <Eigen/Dense>

namespace {

double medianOf(std::vector<double> v) {
    if (v.empty()) {
        return 0.0;
    }
    std::sort(v.begin(), v.end());
    const size_t n = v.size();
    return (n % 2 == 1) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

struct FitResult {
    Eigen::VectorXd theta;
    Eigen::MatrixXd cov;
    double cond = 0.0;
    double residual_std = 0.0;
    double robust_std = 0.0;
    bool ok = false;
    std::string message;
};

double robustStd(const Eigen::VectorXd &r) {
    if (r.size() == 0) {
        return 0.0;
    }
    std::vector<double> rv(r.data(), r.data() + r.size());
    const double med = medianOf(rv);
    std::vector<double> abs_dev;
    abs_dev.reserve(rv.size());
    for (double v : rv) {
        abs_dev.push_back(std::fabs(v - med));
    }
    return 1.4826 * medianOf(abs_dev);
}

Eigen::MatrixXd weightedRows(const Eigen::MatrixXd &X, const Eigen::VectorXd &w) {
    Eigen::MatrixXd out = X;
    for (int i = 0; i < X.rows(); ++i) {
        out.row(i) *= std::sqrt(std::max(0.0, w(i)));
    }
    return out;
}

Eigen::VectorXd weightedVector(const Eigen::VectorXd &y, const Eigen::VectorXd &w) {
    Eigen::VectorXd out = y;
    for (int i = 0; i < y.size(); ++i) {
        out(i) *= std::sqrt(std::max(0.0, w(i)));
    }
    return out;
}

FitResult fitHuber(const Eigen::MatrixXd &X, const Eigen::VectorXd &y) {
    FitResult fit;
    const int m = static_cast<int>(X.rows());
    const int n = static_cast<int>(X.cols());
    if (m <= n || n <= 0) {
        fit.message = "insufficient samples";
        return fit;
    }

    Eigen::VectorXd w = Eigen::VectorXd::Ones(m);
    Eigen::VectorXd theta = Eigen::VectorXd::Zero(n);

    for (int iter = 0; iter < 6; ++iter) {
        const Eigen::MatrixXd xw = weightedRows(X, w);
        const Eigen::VectorXd yw = weightedVector(y, w);
        Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(xw);
        if (qr.rank() < n) {
            fit.message = "rank deficient design matrix";
            return fit;
        }
        theta = qr.solve(yw);

        const Eigen::VectorXd r = y - X * theta;
        std::vector<double> rv(r.data(), r.data() + r.size());
        const double med = medianOf(rv);
        std::vector<double> abs_dev;
        abs_dev.reserve(rv.size());
        for (double v : rv) {
            abs_dev.push_back(std::fabs(v - med));
        }
        double scale = 1.4826 * medianOf(abs_dev);
        if (!(scale > 1e-3)) {
            scale = 1e-3;
        }
        const double k = 1.345 * scale;
        for (int i = 0; i < m; ++i) {
            const double ar = std::fabs(r(i));
            w(i) = (ar <= k) ? 1.0 : (k / ar);
        }
    }

    const Eigen::MatrixXd xw = weightedRows(X, w);
    const Eigen::VectorXd yw = weightedVector(y, w);
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(xw);
    if (qr.rank() < n) {
        fit.message = "rank deficient after IRLS";
        return fit;
    }
    theta = qr.solve(yw);

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(xw, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const auto sv = svd.singularValues();
    if (sv.size() < n || sv(n - 1) <= 1e-12) {
        fit.message = "singular design matrix";
        return fit;
    }
    fit.cond = sv(0) / sv(n - 1);

    const Eigen::VectorXd r = y - X * theta;
    fit.residual_std = std::sqrt(r.squaredNorm() / static_cast<double>(m));
    fit.robust_std = robustStd(r);
    if (!(fit.robust_std > 0.0) || !std::isfinite(fit.robust_std)) {
        fit.robust_std = fit.residual_std;
    }

    const double sigma2 =
        (w.array() * r.array().square()).sum() / static_cast<double>(std::max(1, m - n));
    const Eigen::MatrixXd xtwx = xw.transpose() * xw;
    fit.cov = sigma2 * xtwx.inverse();
    fit.theta = theta;
    fit.ok = fit.theta.allFinite() && fit.cov.allFinite() &&
             std::isfinite(fit.cond) && std::isfinite(fit.residual_std);
    if (!fit.ok) {
        fit.message = "non-finite fit result";
    }
    return fit;
}

} // namespace

void RangeInitCalibrator::add(const RangeInitSample &sample) {
    auto &v = samples_[sample.anchor_id];
    if (v.size() < 5000) {
        v.push_back(sample);
    }
}

void RangeInitCalibrator::reset() {
    samples_.clear();
}

size_t RangeInitCalibrator::size() const {
    size_t n = 0;
    for (const auto &kv : samples_) {
        n += kv.second.size();
    }
    return n;
}

bool RangeInitCalibrator::solve(RangeInitResult &out, std::string &message,
                                int min_samples,
                                double max_sigma_tau,
                                double max_residual_std,
                                int max_cond,
                                double max_half_tau_diff,
                                double min_vr_std,
                                double gate) {
    out = RangeInitResult();
    message.clear();

    // 1) 过滤：GNSS 可用；门限围绕每链路 e 的中位数，而不是 0。
    //    L3 数据这段的 range bias 可达 -5.5 m，围绕 0 的 5 m 门限会误杀 90% 样本。
    std::map<int, std::vector<RangeInitSample>> filtered;
    std::map<int, int> raw_counts;
    for (const auto &kv : samples_) {
        std::vector<double> e_all;
        e_all.reserve(kv.second.size());
        for (const auto &s : kv.second) {
            if (!s.gnss_ok) {
                continue;
            }
            const double e = s.range - s.s_cal * s.d_pred - s.k_cal * s.elev;
            if (std::isfinite(e)) {
                e_all.push_back(e);
            }
        }
        raw_counts[kv.first] = static_cast<int>(e_all.size());
        if (e_all.empty()) {
            continue;
        }
        const double med = medianOf(e_all);
        for (const auto &s : kv.second) {
            if (!s.gnss_ok) {
                continue;
            }
            const double e = s.range - s.s_cal * s.d_pred - s.k_cal * s.elev;
            if (std::isfinite(e) && std::fabs(e - med) <= gate) {
                filtered[kv.first].push_back(s);
            }
        }
    }

    // 2) 选出样本数达标的链路。
    std::vector<int> anchors;
    for (const auto &kv : filtered) {
        if (static_cast<int>(kv.second.size()) >= min_samples) {
            anchors.push_back(kv.first);
        }
    }
    if (anchors.empty()) {
        std::ostringstream why;
        why << "no anchor has enough samples (min=" << min_samples << "; ";
        for (const auto &kv : filtered) {
            why << "id " << kv.first << " raw " << raw_counts[kv.first]
                << " filtered " << kv.second.size() << "; ";
        }
        why << ")";
        message = why.str();
        out.message = message;
        return false;
    }
    std::sort(anchors.begin(), anchors.end());

    std::map<int, int> col;
    for (size_t i = 0; i < anchors.size(); ++i) {
        col[anchors[i]] = static_cast<int>(i);
    }
    const int n_anchor = static_cast<int>(anchors.size());
    const int n_param = n_anchor + 1; // [b_1..b_N, tau]

    // 3) 组装设计矩阵。
    std::vector<Eigen::VectorXd> rows_x;
    std::vector<double> rows_y;
    std::vector<double> rows_t;
    for (int aid : anchors) {
        for (const auto &s : filtered[aid]) {
            Eigen::VectorXd row = Eigen::VectorXd::Zero(n_param);
            row(col[aid]) = 1.0;
            row(n_anchor) = s.v_r;
            rows_x.push_back(row);
            rows_y.push_back(s.range - s.s_cal * s.d_pred - s.k_cal * s.elev);
            rows_t.push_back(s.t);
        }
    }
    const int m = static_cast<int>(rows_x.size());
    Eigen::MatrixXd X(m, n_param);
    Eigen::VectorXd y(m);
    for (int i = 0; i < m; ++i) {
        X.row(i) = rows_x[i].transpose();
        y(i) = rows_y[i];
    }

    FitResult full = fitHuber(X, y);
    if (!full.ok) {
        message = "full fit failed: " + full.message;
        out.message = message;
        return false;
    }

    out.tau = full.theta(n_anchor);
    out.sigma_tau = std::sqrt(std::max(0.0, full.cov(n_anchor, n_anchor)));
    out.cond = full.cond;
    out.residual_std = full.robust_std;

    // 4) 每链路结果（含被排除的链路，便于日志标记低置信度）。
    for (const auto &kv : filtered) {
        RangeInitLinkResult lr;
        lr.anchor_id = kv.first;
        lr.n = static_cast<int>(kv.second.size());
        const auto it = col.find(kv.first);
        if (it != col.end()) {
            const int c = it->second;
            lr.b = full.theta(c);
            lr.sigma_b = std::sqrt(std::max(0.0, full.cov(c, c)));
            // 该链路的鲁棒残差 std（MAD），避免少量野值抬高门限检查。
            std::vector<double> link_res;
            for (int i = 0; i < m; ++i) {
                if (std::fabs(X(i, c) - 1.0) < 1e-12) {
                    link_res.push_back(y(i) - X.row(i).dot(full.theta));
                }
            }
            if (!link_res.empty()) {
                const double med = medianOf(link_res);
                std::vector<double> ad;
                ad.reserve(link_res.size());
                for (double v : link_res) {
                    ad.push_back(std::fabs(v - med));
                }
                lr.residual_std = 1.4826 * medianOf(ad);
            } else {
                lr.residual_std = 0.0;
            }
            lr.ok = true;
        }
        out.links[kv.first] = lr;
    }

    // 5) 前后半段 tau 差异。
    //    若某半段的 v_r 激励不足，tau 在该半段不可观测；此时 half-split 没有意义，
    //    跳过该项并标记，避免把“不可观测”误判为“前后不一致”。
    std::vector<int> idx(m);
    std::iota(idx.begin(), idx.end(), 0);
    std::sort(idx.begin(), idx.end(), [&](int a, int b) { return rows_t[a] < rows_t[b]; });
    bool half_ok = false;
    bool half_skipped = false;
    double half_vr_std[2] = {0.0, 0.0};
    if (m >= 20) {
        const int cut = m / 2;
        auto vrStdRange = [&](int begin, int end) {
            const int n = end - begin;
            if (n <= 0) {
                return 0.0;
            }
            double mean = 0.0;
            for (int i = begin; i < end; ++i) {
                mean += X(idx[i], n_anchor);
            }
            mean /= static_cast<double>(n);
            double var = 0.0;
            for (int i = begin; i < end; ++i) {
                const double d = X(idx[i], n_anchor) - mean;
                var += d * d;
            }
            return std::sqrt(var / static_cast<double>(n));
        };
        half_vr_std[0] = vrStdRange(0, cut);
        half_vr_std[1] = vrStdRange(cut, m);

        if (half_vr_std[0] < min_vr_std || half_vr_std[1] < min_vr_std) {
            half_skipped = true;
            half_ok = true;
            out.half_tau_diff = 0.0;
        } else {
            Eigen::MatrixXd X1(cut, n_param), X2(m - cut, n_param);
            Eigen::VectorXd y1(cut), y2(m - cut);
            for (int i = 0; i < cut; ++i) {
                X1.row(i) = X.row(idx[i]);
                y1(i) = y(idx[i]);
            }
            for (int i = cut; i < m; ++i) {
                X2.row(i - cut) = X.row(idx[i]);
                y2(i - cut) = y(idx[i]);
            }
            FitResult f1 = fitHuber(X1, y1);
            FitResult f2 = fitHuber(X2, y2);
            if (f1.ok && f2.ok) {
                out.half_tau_diff = std::fabs(f1.theta(n_anchor) - f2.theta(n_anchor));
                half_ok = true;
            }
        }
    }

    // 6) τ 质量单独判定：τ 不可辨识时不让它拖垮可辨识的 b。
    bool tau_ok = true;
    std::ostringstream tau_why;
    if (!(out.sigma_tau <= max_sigma_tau)) {
        tau_ok = false;
        tau_why << "sigma_tau " << out.sigma_tau << " > " << max_sigma_tau << "; ";
    }
    if (!(out.cond <= static_cast<double>(max_cond))) {
        tau_ok = false;
        tau_why << "cond " << out.cond << " > " << max_cond << "; ";
    }
    if (!half_ok) {
        tau_ok = false;
        tau_why << "half-split fit failed; ";
    } else if (!(out.half_tau_diff <= max_half_tau_diff)) {
        tau_ok = false;
        tau_why << "half_tau_diff " << out.half_tau_diff << " > " << max_half_tau_diff << "; ";
    }

    std::ostringstream tail;
    if (half_skipped) {
        tail << "half-split skipped (low v_r excitation: "
             << half_vr_std[0] << " / " << half_vr_std[1]
             << " m/s, min " << min_vr_std << ")";
    }

    if (!tau_ok) {
        // τ 被拒绝：固定 τ=0 重新拟合 b-only，避免 τ 与 b 共线污染 b。
        Eigen::MatrixXd Xb(m, n_anchor);
        for (int i = 0; i < m; ++i) {
            Xb.row(i) = X.block(i, 0, 1, n_anchor);
        }
        FitResult fb = fitHuber(Xb, y);
        if (!fb.ok) {
            message = "tau rejected (" + tau_why.str() +
                      "); b-only fit failed: " + fb.message;
            out.message = message;
            out.ok = false;
            return false;
        }
        if (!(fb.robust_std <= max_residual_std)) {
            std::ostringstream why;
            why << "tau rejected (" << tau_why.str() << "); b-only residual_std "
                << fb.robust_std << " > " << max_residual_std << "; ";
            message = why.str();
            out.message = message;
            out.ok = false;
            return false;
        }

        out.tau = 0.0;
        out.sigma_tau = 0.0;
        out.half_tau_diff = 0.0;
        out.cond = fb.cond;
        out.residual_std = fb.robust_std;

        for (const auto &kv : filtered) {
            RangeInitLinkResult lr;
            lr.anchor_id = kv.first;
            lr.n = static_cast<int>(kv.second.size());
            const auto it = col.find(kv.first);
            if (it != col.end()) {
                const int c = it->second;
                lr.b = fb.theta(c);
                lr.sigma_b = std::sqrt(std::max(0.0, fb.cov(c, c)));
                std::vector<double> link_res;
                for (int i = 0; i < m; ++i) {
                    if (std::fabs(Xb(i, c) - 1.0) < 1e-12) {
                        link_res.push_back(y(i) - Xb.row(i).dot(fb.theta));
                    }
                }
                if (!link_res.empty()) {
                    const double med = medianOf(link_res);
                    std::vector<double> ad;
                    ad.reserve(link_res.size());
                    for (double v : link_res) {
                        ad.push_back(std::fabs(v - med));
                    }
                    lr.residual_std = 1.4826 * medianOf(ad);
                } else {
                    lr.residual_std = 0.0;
                }
                lr.ok = true;
            }
            out.links[kv.first] = lr;
        }

        out.ok = true;
        message = "dynamic init passed (tau rejected: " + tau_why.str() +
                  "b kept with tau=0)";
        if (!tail.str().empty()) {
            message += "; " + tail.str();
        }
        out.message = message;
        return true;
    }

    // 7) τ 通过后只检查 b/模型残差。
    bool ok = true;
    std::ostringstream why;
    if (!(out.residual_std <= max_residual_std)) {
        ok = false;
        why << "residual_std " << out.residual_std << " > " << max_residual_std << "; ";
    }

    out.ok = ok;
    message = ok ? "dynamic init passed" : why.str();
    if (!ok && message.empty()) {
        message = "dynamic init failed";
    }
    if (!tail.str().empty()) {
        message += "; " + tail.str();
    }
    out.message = message;
    return ok;
}
