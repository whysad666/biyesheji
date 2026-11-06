// 有限差分检查 RangeMeasurementModel 的几何与 H(P)。
// 编译（不依赖 ROS）：
//   g++ -std=c++17 -O2 -I include -I include/kfnav_gi -I /usr/include/eigen3 \
//       test/test_range_model.cpp src/range_measurement_model.cpp -lyaml-cpp -o /tmp/test_range_model
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include <Eigen/Dense>

#include "common/angle.h"
#include "common/earth.h"
#include "common/rotation.h"
#include "range_measurement_model.h"

namespace {

PVA makePva() {
    PVA pva;
    pva.pos << 28.4533 * D2R, 112.8113 * D2R, 40.6;
    pva.vel << 4.0, 2.0, -0.3;
    pva.att.euler << 0.08, -0.04, -2.36; // rad
    pva.att.cbn = Rotation::euler2matrix(pva.att.euler);
    pva.att.qbn = Rotation::euler2quaternion(pva.att.euler);
    return pva;
}

double predictD(const PVA &pva, const Eigen::Vector3d &anchor, const Eigen::Vector3d &lever) {
    RangeModelResult r;
    if (!RangeMeasurementModel::predict(pva, anchor, lever, r)) {
        return std::nan("");
    }
    return r.d_pred;
}

} // namespace

int main() {
    const PVA pva = makePva();
    const Eigen::Vector3d anchor = (Eigen::Vector3d() << 28.4541 * D2R, 112.8120 * D2R, 62.0).finished();
    const Eigen::Vector3d lever(0.30, 0.10, -0.20);

    RangeModelResult model;
    if (!RangeMeasurementModel::predict(pva, anchor, lever, model)) {
        std::fprintf(stderr, "predict failed\n");
        return 1;
    }

    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 15);
    if (!RangeMeasurementModel::buildPositionJacobian(pva, model, H, 6)) {
        std::fprintf(stderr, "jacobian failed\n");
        return 1;
    }

    const double eps_lat = 1e-7;  // rad
    const double eps_lon = 1e-7;  // rad
    const double eps_h = 1e-2;    // m

    auto fd = [&](int idx, double eps) {
        PVA plus = pva;
        PVA minus = pva;
        plus.pos(idx) += eps;
        minus.pos(idx) -= eps;
        return (predictD(plus, anchor, lever) - predictD(minus, anchor, lever)) / (2.0 * eps);
    };

    const double fd_lat = fd(0, eps_lat);
    const double fd_lon = fd(1, eps_lon);
    const double fd_h = fd(2, eps_h);

    std::printf("H(lat): analytic %.9f  fd %.9f  relerr %.3e\n",
                H(0, 6), fd_lat, std::fabs((H(0, 6) - fd_lat) / fd_lat));
    std::printf("H(lon): analytic %.9f  fd %.9f  relerr %.3e\n",
                H(0, 7), fd_lon, std::fabs((H(0, 7) - fd_lon) / fd_lon));
    std::printf("H(h)  : analytic %.9f  fd %.9f  relerr %.3e\n",
                H(0, 8), fd_h, std::fabs((H(0, 8) - fd_h) / fd_h));

    // 杆臂几何检查
    const Eigen::Vector3d p_imu = Earth::blh2ecef(pva.pos);
    const Eigen::Vector3d l_expected = Earth::cne(pva.pos) * (pva.att.cbn * lever);
    const double l_err = (model.l_ecef - l_expected).norm();
    const double p_err = (model.p_uwb_ecef - (p_imu + l_expected)).norm();
    std::printf("lever arm error %.3e m, p_uwb error %.3e m\n", l_err, p_err);

    bool ok = true;
    for (int i = 0; i < 3; ++i) {
        const double analytic = H(0, 6 + i);
        const double numeric = (i == 0 ? fd_lat : (i == 1 ? fd_lon : fd_h));
        if (!std::isfinite(numeric) || std::fabs(analytic - numeric) > 1e-5 * std::fabs(numeric)) {
            ok = false;
        }
    }
    if (l_err > 1e-9 || p_err > 1e-9) {
        ok = false;
    }

    std::printf("%s\n", ok ? "RANGE MODEL TEST PASSED" : "RANGE MODEL TEST FAILED");
    return ok ? 0 : 1;
}
