#pragma once

#include <cstdint>
#include <deque>
#include <map>

#include <Eigen/Dense>

#include "kf_gins_types.h"

/**
 * @brief 带时间戳的 PVA 快照。
 */
struct TimedPva {
    int64_t t_ns = 0;
    PVA pva;
};

/**
 * @brief 最近若干秒的 PVA 历史，用于按 UWB 时间戳插值。
 *
 * 位置/速度线性插值，姿态四元数 slerp；时间超出范围时 clamp 到端点。
 */
class UwbPvaHistory {
public:
    void push(int64_t t_ns, const PVA &pva);
    bool interp(int64_t t_ns, PVA &out) const;
    void prune(int64_t t_ns, int64_t window_ns);
    bool empty() const { return buf_.empty(); }

private:
    std::deque<TimedPva> buf_;
};

/**
 * @brief 移动锚点速度估计（相邻两帧 ECEF 位置差分）。
 *
 * 静态锚点会得到接近 0 的速度；间隔异常或速度过大时返回 false。
 */
class AnchorVelocityTracker {
public:
    void add(int tag, int64_t t_ns, const Eigen::Vector3d &p_ecef);
    bool velocity(int tag, int64_t t_ns, Eigen::Vector3d &v_ecef) const;
    void prune(int64_t t_ns, int64_t window_ns);

private:
    struct Sample {
        int64_t t_ns = 0;
        Eigen::Vector3d p_ecef = Eigen::Vector3d::Zero();
    };
    std::map<int, std::deque<Sample>> buf_;
};
