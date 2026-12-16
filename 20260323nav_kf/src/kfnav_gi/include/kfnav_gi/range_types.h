#pragma once

#include <Eigen/Dense>
#include <cstdint>

/**
 * @brief 单条 UWB 链路的标定参数。
 *
 * 误差模型：range = s_cal * d_pred + b_init + k_cal * elev。
 * τ 不参与估计（恒为 0），RangeCalibTable 里的 tau 字段仅保留 CSV 格式兼容。
 */
struct RangeCalib {
    int self_id = -1;
    int anchor_id = -1;
    double b_init = 0.0;   // m
    double s_cal = 1.0;    // 无量纲
    double k_cal = 0.0;    // m/rad（仰角项，默认关闭）
    double sigma_b = 0.5;  // m
    double d_min = 1.0;    // m
    double d_max = 300.0;  // m
    // 几何相关零偏：range 误差 ≈ b_init + u_ned · dp_ned。
    // dp 为 NED 下的等效位置偏移；默认 0，旧 CSV 行为不变。
    double dp_n = 0.0;     // m
    double dp_e = 0.0;     // m
    double dp_d = 0.0;     // m
};

/**
 * @brief 补偿后测距更新的配置。
 *
 * lever_arm_body: IMU中心 -> UWB相位中心，body FRD，单位 m。
 * gate/sigma: 新路径使用的硬门限与量测标准差；不再复用 range_std。
 * use_adaptive_gate: 门限取 max(gate, gate_nsigma * sqrt(S))，避免滤波器
 *                    漂出固定门限后所有 UWB 被永久拒绝。
 */
struct RangeUpdateOptions {
    Eigen::Vector3d lever_arm_body = Eigen::Vector3d::Zero();
    double gate = 5.0;
    double sigma = 0.5;
    double gate_nsigma = 3.0;
    double gate_max = 30.0;            // 自适应门限上限，防止协方差发散后无限放宽
    bool use_adaptive_gate = true;
    bool use_attitude_jacobian = false; // Phase 2 先不启用，预留 H(phi)

    // IGG-III 软降权：R_eff = gamma * R
    bool use_igg = false;
    double igg_k0 = 1.5;
    double igg_k1 = 3.0;

    // 一致性检查给出的先验降权：R_eff = R / pre_weight。
    double pre_weight = 1.0;

    // 姿态解耦：测距更新只修正位置/速度，不通过 P 的交叉项修正姿态。
    // 近共址锚点几何下可避免测距偏差污染航向。
    bool decouple_attitude = false;

    // 弱几何时暂停通过测距更新 IMU 零偏（零空间容易污染 bg/ba）。
    bool zero_bias = false;
};

/**
 * @brief 单次测距更新的调试输出，供 range_debug.csv 使用。
 */
struct RangeUpdateDebug {
    double d_pred = 0.0;
    double range_corr = 0.0;
    double residual = 0.0;
    double gate_used = 0.0;
    double sigma = 0.0;
    double gamma = 1.0;
    double u_ned[3] = {0.0, 0.0, 0.0};
    double l_ecef[3] = {0.0, 0.0, 0.0};
    bool accepted = false;
    int reject_reason = 0; // 0=accepted, 1=gate, 2=geometry/invalid, 3=other
};

/**
 * @brief 批量测距更新中的单条链路。
 *
 * 主滤波只做一次联合更新；预处理（时间对齐、b/s 修正、一致性）在 KfNav 完成。
 */
struct RangeBatchItem {
    int anchor_id = -1;
    double range_corr = 0.0;          // 已完成 b/s/tau 修正的距离
    Eigen::Vector3d anchor_blh = Eigen::Vector3d::Zero();
    double sigma = 5.0;
    double pre_weight = 1.0;          // R_eff = R / pre_weight
    double gate = 40.0;               // 该链路硬门限
    bool use_igg = false;
    double igg_k0 = 1.5;
    double igg_k1 = 3.0;

    // 输出
    double d_pred = 0.0;
    double residual = 0.0;
    double gamma = 1.0;
    double gate_used = 0.0;
    bool accepted = false;
    int reject_reason = 0;            // 0=accepted, 1=gate/IGG, 2=invalid
};

struct RangeBatchOptions {
    Eigen::Vector3d lever_arm_body = Eigen::Vector3d::Zero();
    bool decouple_attitude = false;
    bool zero_bias = false;
    bool project_observable = false;
    Eigen::Matrix3d P_obs = Eigen::Matrix3d::Identity();

    // 自适应门限：gate_used = max(item.gate, nσ·sqrt(S_ii))，再受 gate_max 限制。
    bool use_adaptive_gate = false;
    double gate_nsigma = 3.0;
    double gate_max = 30.0;

    // 共模相关：R_ij = rho · σ_i · σ_j（i≠j）。0 表示独立。
    double corr_rho = 0.0;
};
