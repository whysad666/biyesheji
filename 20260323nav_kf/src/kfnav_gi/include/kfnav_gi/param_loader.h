#pragma once

#include "kf_gins_types.h"
#include <common/angle.h>
#include <memory>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

class ParamLoader {
public:
    ParamLoader() = default;

    bool load(const std::string &filename);

    std::string imu_topic;
    std::string gnss_origin_topic;
    std::string gnss_pv_topic;
    std::string gi_topic;
    std::string mag_topic;
    //bora
    std::string baro_topic;

    //range
    std::string range_topic;

    int ca_timelen;
    double gnss_timelen;
    double calc_timelen;

    int nav_pub_rate;
    int precisionEchoEpoch;
    int imudatarate;

    int zupt_timelength;
    Eigen::Vector3d velstd;
    //baro
    double baro_std;
    //range
    Eigen::Vector3d range_std;
    double omega_threshold;
    // gnss
    Eigen::Vector3d gnss_pos_std;
    //range ID Eigen::Vector3i 
    Eigen::Vector3d range_id_1_3;
    Eigen::Vector3d range_id_4_6;
    Eigen::Vector3d range_id_7_9;
    Eigen::Vector3d range_id_10_12;
    Eigen::Vector3d anchor_id_1_3;
    
    bool is_baro_using;
    bool is_baro_using_kf;
    bool is_range_using;
    bool is_mag_yaw_using;
    bool is_initial_yaw_override;
    double initial_yaw_deg;

    // ------------------------------------------------------------------
    // UWB 测距补偿（Phase 1：只加载参数；uwb_comp_enable=false 时行为不变）
    // ------------------------------------------------------------------
    bool uwb_comp_enable;
    bool uwb_batch_update;               // 同一历元所有锚点联合更新
    bool uwb_project_observable;         // 测距修正投影到 LOS 可观测子空间
    double uwb_project_epsilon;          // 投影正则项
    int uwb_self_id;                     // 本机 UWB tag ID，例如 156
    Eigen::Vector3d uwb_lever_arm;       // IMU中心 -> UWB相位中心，body FRD，单位 m
    std::string uwb_calib_file;          // 离线标定表 CSV；空表示不使用

    double uwb_range_sigma;              // R 的 sigma，m
    double uwb_range_corr_rho;           // 批量 R 的共模相关系数，0=独立
    double uwb_range_gate;               // RUN 安全门限，m
    double uwb_init_gate;                // 动态初始化中位数门限，m
    double uwb_range_min;                // 有效距离下限，m
    double uwb_range_max;                // 有效距离上限，m
    bool uwb_gate_adaptive;              // 门限是否用 n_sigma*sqrt(S) 自适应放宽
    double uwb_gate_nsigma;              // 自适应门限倍数
    double uwb_gate_max;                 // 自适应门限上限，m
    bool uwb_use_attitude_jacobian;      // 预留：杆臂姿态偏导 H(phi)
    bool uwb_decouple_attitude;          // 测距更新不修正姿态（K 姿态行置零）

    // 门限锁死恢复：连续拒绝后放宽门限并用大 R 软重捕。
    bool uwb_gate_recovery_enable;
    int uwb_gate_recovery_frames;        // 连续拒绝多少帧后触发
    int uwb_gate_recovery_duration;      // 恢复模式持续多少帧
    double uwb_gate_recovery_gate;       // 恢复模式门限，m
    double uwb_gate_recovery_weight;     // 恢复模式 pre_weight

    bool uwb_time_align_enable;          // 是否按 range 时间戳插值 PVA
    bool uwb_dynamic_init_enable;        // 是否执行动态初始化
    double uwb_dynamic_init_start_offset; // CA 结束后延迟多少秒开始收集
    double uwb_dynamic_init_duration;    // s
    int uwb_dynamic_init_min_samples;    // 每链路最少样本数
    double uwb_init_residual_std_max;    // 动态初始化残差 std 门限，m
    int uwb_init_cond_max;               // 动态初始化设计矩阵条件数门限
    bool uwb_init_est_scale;             // true：d_pred 变化足够时估计每链路 s
    double uwb_init_min_dstd;            // 估计 s 所需 std(d_pred) 下限，m
    double uwb_init_scale_sigma_max;     // sigma_s 门限；超限退化为只估 b
    double uwb_init_scale_clamp;         // s 相对 1 的最大偏差（±）

    bool uwb_consistency_enable;
    int uwb_consistency_rate_frames;     // 2-3 帧距离率检查窗口
    double uwb_consistency_rate_sigma;   // 距离率门限倍数
    int uwb_consistency_median_window;   // 残差中位数窗口
    double uwb_consistency_median_sigma; // 中位数门限倍数
    double uwb_consistency_bias_weight;  // 持续偏差时的先验权重

    bool uwb_igg_enable;
    double uwb_igg_k0;
    double uwb_igg_k1;

    bool uwb_online_bias_enable;
    bool uwb_online_scale_enable;
    double uwb_q_b;
    double uwb_q_s;
    double uwb_sigma_b0;
    double uwb_sigma_s0;
    double uwb_bias_clamp;
    double uwb_scale_clamp;
    bool uwb_bias_freeze_cov;            // 不可观时冻结 P_bb/P_ss（不按 q 增长）
    double uwb_bias_p_bb_max;            // P_bb 上限，m²；<=0 不限制
    double uwb_bias_p_ss_max;            // P_ss 上限；<=0 不限制
    int uwb_calib_gate;                  // 0=off；1=prefer calibrated；2=strict

    // 弱几何检测与保护：J=Σu uᵀ 最小/最大特征值比例、测距 sigma 放大、
    // 弱几何期间暂停测距对 IMU 零偏的更新。
    bool uwb_geom_weak_enable;
    double uwb_geom_weak_eig_ratio;
    double uwb_geom_weak_dot_threshold;
    double uwb_geom_weak_sigma_scale_l1;
    double uwb_geom_weak_sigma_scale_l2;
    bool uwb_geom_weak_zero_bias_l1;
    bool uwb_geom_weak_zero_bias_l2;
    double uwb_geom_weak_dp_weight_l1;
    double uwb_geom_weak_dp_weight_l2;
    std::string uwb_geom_dp_alpha_mode;   // "fixed" / "continuous" / "projection"
    double uwb_geom_dp_alpha_min;
    double uwb_geom_dp_alpha_ratio_lo;
    double uwb_geom_dp_alpha_ratio_hi;
    // δp 可观测子空间投影：P_obs = Σ_{λ_i > τ λ_max} v_i v_iᵀ
    double uwb_geom_dp_proj_threshold;    // 主阈值 τ（P1=0.2，P2=0.1）
    double uwb_geom_dp_proj_hyst_lo;      // 已保留分量下降到该比例以下时剔除
    double uwb_geom_dp_proj_hyst_hi;      // 已剔除分量恢复到该比例以上时重新保留
    double uwb_geom_dp_proj_window;       // LOS 统计滑动窗口，s
    int uwb_obs_min_anchors;
    double uwb_obs_max_pos_sigma;
    double uwb_obs_min_dpred_std;
    double uwb_obs_cond_max;             // LOS 几何条件数上限（N>=3 时启用）
    int uwb_obs_geom_frames;             // geom_ok 需连续保持的帧数；单帧闪开不算
    double uwb_obs_geom_max_gap;         // 连续帧最大间隔，s；超过则计数清零
    bool uwb_position_degradation_enable; // 位置观测三态降级策略
    double uwb_position_enter_normal_sec;
    double uwb_position_exit_normal_sec;
    double uwb_position_los_window_sec;   // 分级策略的 LOS 统计窗口，s
    int uwb_max_links;                   // 估计器链路数量安全上限

    std::string uwb_debug_dir;           // 日志目录；空表示关闭
};

extern std::shared_ptr<ParamLoader> pload;
