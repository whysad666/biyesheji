#include "uwb_time_align.h"

#include <algorithm>
#include <cmath>

#include "common/rotation.h"

void UwbPvaHistory::push(int64_t t_ns, const PVA &pva) {
    if (!buf_.empty()) {
        if (t_ns < buf_.back().t_ns) {
            return; // 保持时间升序
        }
        if (t_ns == buf_.back().t_ns) {
            // 同一历元允许覆盖：先写 GNSS 更新后的状态，再写 range 更新后的状态。
            buf_.back().pva = pva;
            return;
        }
    }
    TimedPva s;
    s.t_ns = t_ns;
    s.pva = pva;
    buf_.push_back(s);
}

bool UwbPvaHistory::interp(int64_t t_ns, PVA &out) const {
    if (buf_.empty()) {
        return false;
    }
    if (t_ns <= buf_.front().t_ns) {
        out = buf_.front().pva;
        return true;
    }
    if (t_ns >= buf_.back().t_ns) {
        out = buf_.back().pva;
        return true;
    }

    auto it = std::upper_bound(
        buf_.begin(), buf_.end(), t_ns,
        [](int64_t t, const TimedPva &s) { return t < s.t_ns; });
    if (it == buf_.begin()) {
        out = buf_.front().pva;
        return true;
    }
    if (it == buf_.end()) {
        out = buf_.back().pva;
        return true;
    }

    const TimedPva &b = *it;
    const TimedPva &a = *(it - 1);
    const double denom = static_cast<double>(b.t_ns - a.t_ns);
    const double w = (denom > 0.0) ? static_cast<double>(t_ns - a.t_ns) / denom : 0.0;

    out = a.pva;
    out.pos = a.pva.pos + w * (b.pva.pos - a.pva.pos);
    out.vel = a.pva.vel + w * (b.pva.vel - a.pva.vel);

    Eigen::Quaterniond qa = a.pva.att.qbn.normalized();
    Eigen::Quaterniond qb = b.pva.att.qbn.normalized();
    out.att.qbn = qa.slerp(w, qb).normalized();
    out.att.cbn = out.att.qbn.toRotationMatrix();
    out.att.euler = Rotation::matrix2euler(out.att.cbn);
    return true;
}

void UwbPvaHistory::prune(int64_t t_ns, int64_t window_ns) {
    while (buf_.size() > 2 && buf_.front().t_ns < t_ns - window_ns) {
        buf_.pop_front();
    }
}

void AnchorVelocityTracker::add(int tag, int64_t t_ns, const Eigen::Vector3d &p_ecef) {
    auto &q = buf_[tag];
    if (!q.empty() && t_ns <= q.back().t_ns) {
        return;
    }
    Sample s;
    s.t_ns = t_ns;
    s.p_ecef = p_ecef;
    q.push_back(s);
    while (q.size() > 10) {
        q.pop_front();
    }
}

bool AnchorVelocityTracker::velocity(int tag, int64_t t_ns, Eigen::Vector3d &v_ecef) const {
    auto it_map = buf_.find(tag);
    if (it_map == buf_.end() || it_map->second.size() < 2) {
        return false;
    }
    const auto &q = it_map->second;

    // 找 t_ns 前后最近的两帧；超出范围时用最近两帧。
    size_t i1 = 0, i2 = q.size() - 1;
    for (size_t i = 1; i < q.size(); ++i) {
        if (q[i].t_ns >= t_ns) {
            i1 = i - 1;
            i2 = i;
            break;
        }
    }
    const double dt = static_cast<double>(q[i2].t_ns - q[i1].t_ns) * 1e-9;
    if (dt < 1e-3 || dt > 2.0) {
        return false;
    }
    v_ecef = (q[i2].p_ecef - q[i1].p_ecef) / dt;
    if (!v_ecef.allFinite() || v_ecef.norm() > 50.0) {
        return false; // 锚点速度异常，交给调用方置零
    }
    return true;
}

void AnchorVelocityTracker::prune(int64_t t_ns, int64_t window_ns) {
    for (auto &kv : buf_) {
        auto &q = kv.second;
        while (q.size() > 2 && q.front().t_ns < t_ns - window_ns) {
            q.pop_front();
        }
    }
}
