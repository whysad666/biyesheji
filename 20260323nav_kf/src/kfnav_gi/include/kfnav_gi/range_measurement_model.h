#pragma once

#include <Eigen/Dense>

#include "kf_gins_types.h"
#include "range_types.h"

/**
 * @brief 一次 UWB 测距几何计算的输出。
 *
 * 所有向量都在 ECEF 或 NED 下，注释里会写明。
 */
struct RangeModelResult {
    Eigen::Vector3d p_uwb_ecef = Eigen::Vector3d::Zero(); // UWB相位中心 ECEF
    Eigen::Vector3d u_ecef = Eigen::Vector3d::Zero();     // tag -> anchor 单位向量 ECEF
    Eigen::Vector3d u_ned = Eigen::Vector3d::Zero();      // tag -> anchor 单位向量 NED
    Eigen::Vector3d l_ecef = Eigen::Vector3d::Zero();     // 杆臂 ECEF
    double d_pred = 0.0;                                  // 预测距离，m
    double elev = 0.0;                                    // 仰角，rad
};

/**
 * @brief UWB 测距几何模型。
 *
 * 统一处理：
 *   - 锚点 BLH 单位（弧度/度）判定；
 *   - p_uwb = p_imu + C_e_n * C_b^n * l_uwb；
 *   - tag->anchor 单位向量与仰角；
 *   - 位置误差状态的 BLH 雅可比 H(P)。
 *
 * 不依赖 ROS，便于单元测试。
 */
class RangeMeasurementModel {
public:
    // 输入为经纬高：若 |lat|、|lon| 都 <= pi，按弧度处理，否则按度转弧度。
    static Eigen::Vector3d normalizeAnchorBlh(const Eigen::Vector3d &anchor_blh);

    // pva: 当前/插值后的导航状态；anchor_blh_rad: 弧度；lever_arm_body: body FRD。
    static bool predict(const PVA &pva, const Eigen::Vector3d &anchor_blh_rad,
                        const Eigen::Vector3d &lever_arm_body, RangeModelResult &out);

    // H 为 1 x StateDim；只填位置块 P_ID..P_ID+2，其余保持 0。
    static bool buildPositionJacobian(const PVA &pva, const RangeModelResult &model,
                                      Eigen::MatrixXd &H, int p_id);
};
