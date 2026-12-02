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
                                double max_residual_std,
                                int max_cond,
                                double gate,
                                bool estimate_scale,
                                double min_d_pred_std,
                                double max_sigma_s,
                                double scale_clamp) {
    out = RangeInitResult();
    message.clear();

    // 1) 过滤：GNSS 可用；门限围绕每链路 e 的中位数。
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

    // 2) 每条链路独立拟合：range = s*d_pred + b（s 可选）。
    double max_res = 0.0;
    double worst_cond = 0.0;
    bool any_ok = false;

    for (const auto &kv : filtered) {
        const int aid = kv.first;
        const auto &v = kv.second;
        RangeInitLinkResult lr;
        lr.anchor_id = aid;
        lr.n = static_cast<int>(v.size());
        lr.s = 1.0;
        lr.sigma_s = 0.0;

        if (static_cast<int>(v.size()) < min_samples) {
            lr.ok = false;
            out.links[aid] = lr;
            continue;
        }

        const int n = static_cast<int>(v.size());
        Eigen::VectorXd y(n);
        Eigen::VectorXd x(n);
        for (int i = 0; i < n; ++i) {
            y(i) = v[i].range - v[i].k_cal * v[i].elev;
            x(i) = v[i].d_pred;
        }
        const double x_mean = x.mean();
        const double x_std = std::sqrt(std::max(
            0.0, (x.array() - x_mean).square().sum() / static_cast<double>(std::max(1, n - 1))));

        bool scale_used = false;
        double s = 1.0, sigma_s = 0.0, b = 0.0, sigma_b = 0.0, cond = 0.0, res_std = 0.0;

        if (estimate_scale && x_std >= min_d_pred_std) {
            Eigen::MatrixXd X2(n, 2);
            X2.col(0) = x;
            X2.col(1) = Eigen::VectorXd::Ones(n);
            FitResult f2 = fitHuber(X2, y);
            if (f2.ok) {
                const double s_hat = f2.theta(0);
                const double sig_s = std::sqrt(std::max(0.0, f2.cov(0, 0)));
                if (sig_s <= max_sigma_s && f2.cond <= static_cast<double>(max_cond)) {
                    s = s_hat;
                    sigma_s = sig_s;
                    b = f2.theta(1);
                    sigma_b = std::sqrt(std::max(0.0, f2.cov(1, 1)));
                    cond = f2.cond;
                    res_std = f2.robust_std;
                    scale_used = true;
                }
            }
        }

        if (!scale_used) {
            // s 固定为 1 时，模型是 range = d_pred + b，b 应拟合 range − d_pred，
            // 不是直接拟合 raw range。
            Eigen::VectorXd y_res = y - x;
            Eigen::MatrixXd X1(n, 1);
            X1.col(0) = Eigen::VectorXd::Ones(n);
            FitResult f1 = fitHuber(X1, y_res);
            if (!f1.ok) {
                lr.ok = false;
                out.links[aid] = lr;
                continue;
            }
            s = 1.0;
            sigma_s = 0.0;
            b = f1.theta(0);
            sigma_b = std::sqrt(std::max(0.0, f1.cov(0, 0)));
            cond = f1.cond;
            res_std = f1.robust_std;
        }

        // s 裁剪：超出 [1±clamp] 固定到边界，并用 y − s·x 重估 b。
        const double s_lo = 1.0 - scale_clamp;
        const double s_hi = 1.0 + scale_clamp;
        if (s < s_lo || s > s_hi) {
            s = std::max(s_lo, std::min(s_hi, s));
            sigma_s = 0.0;
            Eigen::VectorXd y2 = y - s * x;
            Eigen::MatrixXd X1(n, 1);
            X1.col(0) = Eigen::VectorXd::Ones(n);
            FitResult fb = fitHuber(X1, y2);
            if (fb.ok) {
                b = fb.theta(0);
                sigma_b = std::sqrt(std::max(0.0, fb.cov(0, 0)));
                cond = fb.cond;
                res_std = fb.robust_std;
            }
        }

        lr.b = b;
        lr.sigma_b = sigma_b;
        lr.s = s;
        lr.sigma_s = sigma_s;
        lr.residual_std = res_std;
        lr.ok = std::isfinite(res_std) && res_std <= max_residual_std;
        out.links[aid] = lr;

        if (lr.ok) {
            any_ok = true;
            max_res = std::max(max_res, res_std);
            worst_cond = std::max(worst_cond, cond);
        }
    }

    out.tau = 0.0;
    out.sigma_tau = 0.0;
    out.half_tau_diff = 0.0;
    out.cond = worst_cond;
    out.residual_std = max_res;
    out.ok = any_ok && max_res <= max_residual_std;

    std::ostringstream msg;
    if (out.ok) {
        msg << "dynamic init passed (s/b model, tau=0)";
    } else if (!any_ok) {
        msg << "no anchor passed the s/b fit (min_samples=" << min_samples << ")";
        for (const auto &kv : filtered) {
            msg << "; id " << kv.first << " raw " << raw_counts[kv.first]
                << " filtered " << kv.second.size();
        }
    } else {
        msg << "residual_std " << max_res << " > " << max_residual_std;
    }
    message = msg.str();
    out.message = message;
    return out.ok;
}
