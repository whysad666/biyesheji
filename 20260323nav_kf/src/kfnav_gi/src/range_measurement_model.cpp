#include "range_measurement_model.h"

#include <algorithm>
#include <cmath>

#include "common/angle.h"
#include "common/earth.h"

Eigen::Vector3d RangeMeasurementModel::normalizeAnchorBlh(const Eigen::Vector3d &anchor_blh) {
    Eigen::Vector3d blh = anchor_blh;
    // 与旧 batchRangeUpdate 的判定保持一致：经纬度都在 [-pi, pi] 内视为弧度。
    if (std::fabs(blh(0)) <= M_PI && std::fabs(blh(1)) <= M_PI) {
        return blh;
    }
    blh(0) *= D2R;
    blh(1) *= D2R;
    return blh;
}

bool RangeMeasurementModel::predict(const PVA &pva, const Eigen::Vector3d &anchor_blh_rad,
                                    const Eigen::Vector3d &lever_arm_body, RangeModelResult &out) {
    if (!anchor_blh_rad.allFinite() || !lever_arm_body.allFinite()) {
        return false;
    }

    const Eigen::Vector3d p_imu_ecef = Earth::blh2ecef(pva.pos);
    const Eigen::Matrix3d c_e_n = Earth::cne(pva.pos);
    out.l_ecef = c_e_n * (pva.att.cbn * lever_arm_body);
    out.p_uwb_ecef = p_imu_ecef + out.l_ecef;

    const Eigen::Vector3d anchor_ecef = Earth::blh2ecef(anchor_blh_rad);
    const Eigen::Vector3d d_vec = anchor_ecef - out.p_uwb_ecef;
    const double d = d_vec.norm();
    if (!std::isfinite(d) || d < 1e-6) {
        return false;
    }

    out.d_pred = d;
    out.u_ecef = d_vec / d;
    out.u_ned = c_e_n.transpose() * out.u_ecef;
    // 仰角：NED 下 Down 分量为负表示目标在上方。
    out.elev = std::asin(std::max(-1.0, std::min(1.0, -out.u_ned(2))));
    return true;
}

bool RangeMeasurementModel::buildPositionJacobian(const PVA &pva, const RangeModelResult &model,
                                                  Eigen::MatrixXd &H, int p_id) {
    if (H.rows() < 1 || H.cols() < p_id + 3) {
        return false;
    }
    const double lat = pva.pos(0);
    const double clati = std::cos(lat);
    if (std::fabs(clati) < 1e-12) {
        return false;
    }

    const Eigen::Vector2d rnre = Earth::meridianPrimeVerticalRadius(lat);
    const double rnh = rnre(0) + pva.pos(2);
    const double reh = rnre(1) + pva.pos(2);

    H.setZero();
    // d_pred 对 BLH 误差状态的偏导（误差约定 dx = est - true）。
    // δp_ned = [ (Rm+h)·δlat, (Rn+h)·cos(lat)·δlon, -δh ]
    H(0, p_id + 0) = -model.u_ned(0) * rnh;
    H(0, p_id + 1) = -model.u_ned(1) * reh * clati;
    H(0, p_id + 2) = model.u_ned(2);
    return true;
}
