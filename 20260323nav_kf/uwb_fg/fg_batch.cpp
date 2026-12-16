// Offline batch factor graph with GTSAM source build.
// IMU preintegration + delta-p corrected UWB ranges + optional nullspace-shaped
// EKF state-hold prior (observable-subspace smoothing).
//
// Data are exported by export_fgdata.py (NED, body FRD increments).
// Internal navigation frame is ENU / z-up, matching PreintegrationParams::MakeSharedU.

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/PreintegrationParams.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gtsam;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::Vector4d;

namespace {

struct StateRow {
  double t;
  Vector3d p_ned;
  Vector3d v_ned;
  Vector4d q_ned;  // w,x,y,z (body FRD -> NED)
};

struct ImuRow {
  double t;
  Vector3d dtheta;
  Vector3d dv;
};

struct RangeRow {
  double t;
  int aid;
  Vector3d P_ned;
  double raw;
  double c;
  Vector3d dp_ned;
};

std::vector<double> split_csv(const std::string& line) {
  std::vector<double> out;
  std::string s = line;
  std::replace(s.begin(), s.end(), ',', ' ');
  std::istringstream ss(s);
  double x;
  while (ss >> x) out.push_back(x);
  return out;
}

std::vector<StateRow> load_states(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open " + path);
  std::string line;
  std::getline(f, line);  // header
  std::vector<StateRow> rows;
  while (std::getline(f, line)) {
    auto v = split_csv(line);
    if (v.size() < 11) continue;
    StateRow r;
    r.t = v[0];
    r.p_ned = Vector3d(v[1], v[2], v[3]);
    r.v_ned = Vector3d(v[4], v[5], v[6]);
    r.q_ned = Vector4d(v[7], v[8], v[9], v[10]);
    rows.push_back(r);
  }
  std::sort(rows.begin(), rows.end(), [](const StateRow& a, const StateRow& b) {
    return a.t < b.t;
  });
  return rows;
}

std::vector<ImuRow> load_imu(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open " + path);
  std::string line;
  std::getline(f, line);
  std::vector<ImuRow> rows;
  while (std::getline(f, line)) {
    auto v = split_csv(line);
    if (v.size() < 7) continue;
    rows.push_back({v[0], Vector3d(v[1], v[2], v[3]),
                    Vector3d(v[4], v[5], v[6])});
  }
  std::sort(rows.begin(), rows.end(), [](const ImuRow& a, const ImuRow& b) {
    return a.t < b.t;
  });
  return rows;
}

std::vector<RangeRow> load_ranges(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open " + path);
  std::string line;
  std::getline(f, line);
  std::vector<RangeRow> rows;
  while (std::getline(f, line)) {
    auto v = split_csv(line);
    if (v.size() < 10) continue;
    rows.push_back({v[0], static_cast<int>(std::lround(v[1])),
                    Vector3d(v[2], v[3], v[4]), v[5], v[6],
                    Vector3d(v[7], v[8], v[9])});
  }
  std::sort(rows.begin(), rows.end(), [](const RangeRow& a, const RangeRow& b) {
    return a.t < b.t;
  });
  return rows;
}

Vector4d slerp(const Vector4d& qa, const Vector4d& qb, double u) {
  Vector4d a = qa.normalized();
  Vector4d b = qb.normalized();
  double d = a.dot(b);
  if (d < 0) {
    b = -b;
    d = -d;
  }
  if (d > 0.9995) {
    Vector4d q = (a + u * (b - a)).normalized();
    return q;
  }
  const double th0 = std::acos(std::max(-1.0, std::min(1.0, d)));
  const double th = th0 * u;
  Vector4d q2 = (b - a * d).normalized();
  return (a * std::cos(th) + q2 * std::sin(th)).normalized();
}

const Matrix3d kT_NED2ENU =
    (Matrix3d() << 0, 1, 0, 1, 0, 0, 0, 0, -1).finished();

Pose3 pose_from_row(const StateRow& r) {
  Rot3 R_ned = Rot3::Quaternion(r.q_ned[0], r.q_ned[1], r.q_ned[2],
                                r.q_ned[3]);
  Rot3 R_enu(kT_NED2ENU * R_ned.matrix());
  Vector3d p_enu(r.p_ned[1], r.p_ned[0], -r.p_ned[2]);
  return Pose3(R_enu, Point3(p_enu));
}

Vector3d vel_from_row(const StateRow& r) {
  return Vector3d(r.v_ned[1], r.v_ned[0], -r.v_ned[2]);
}

Vector3d p_enu_from_ned(const Vector3d& p) {
  return Vector3d(p[1], p[0], -p[2]);
}

std::pair<Pose3, Vector3d> state_at(const std::vector<StateRow>& data,
                                    double t) {
  if (data.empty()) throw std::runtime_error("empty state data");
  auto it = std::lower_bound(
      data.begin(), data.end(), t,
      [](const StateRow& r, double value) { return r.t < value; });
  if (it == data.begin()) {
    return {pose_from_row(data.front()), vel_from_row(data.front())};
  }
  if (it == data.end()) {
    return {pose_from_row(data.back()), vel_from_row(data.back())};
  }
  const StateRow& b = *it;
  const StateRow& a = *(it - 1);
  const double u = (t - a.t) / (b.t - a.t);
  Vector3d p = (1 - u) * p_enu_from_ned(a.p_ned) +
               u * p_enu_from_ned(b.p_ned);
  Vector3d v = (1 - u) * vel_from_row(a) + u * vel_from_row(b);
  Vector4d q = slerp(a.q_ned, b.q_ned, u);
  Rot3 R_enu(kT_NED2ENU * Rot3::Quaternion(q[0], q[1], q[2], q[3]).matrix());
  return {Pose3(R_enu, Point3(p)), v};
}

// r = ||P - p|| + c + u . dp - raw, with u = (P - p)/d.
class RangeFactor : public NoiseModelFactorN<Pose3> {
 public:
  RangeFactor(Key key, const Point3& P, double raw, double c,
              const Vector3d& dp, const SharedNoiseModel& model)
      : NoiseModelFactorN<Pose3>(model, key), P_(P), raw_(raw), c_(c), dp_(dp) {}

  Vector evaluateError(const Pose3& pose, OptionalMatrixType H) const override {
    const Vector3d p = pose.translation();
    Vector3d v = P_ - p;
    double d = v.norm();
    if (d < 1e-3) d = 1e-3;
    const Vector3d u = v / d;
    const double residual = d + c_ + u.dot(dp_) - raw_;
    if (H) {
      Matrix J = Matrix::Zero(1, 6);
      const Vector3d Jp = -u - (dp_ - u * u.dot(dp_)) / d;
      J.block<1, 3>(0, 3) = Jp.transpose() * pose.rotation().matrix();
      *H = J;
    }
    return (Vector(1) << residual).finished();
  }

 private:
  Point3 P_;
  double raw_;
  double c_;
  Vector3d dp_;
};

// World-frame position prior p - p0 with a full 3x3 covariance.
class PositionPriorFactor : public NoiseModelFactorN<Pose3> {
 public:
  PositionPriorFactor(Key key, const Point3& p0,
                      const SharedNoiseModel& model)
      : NoiseModelFactorN<Pose3>(model, key), p0_(p0) {}

  Vector evaluateError(const Pose3& pose, OptionalMatrixType H) const override {
    const Vector3d r = pose.translation() - p0_;
    if (H) {
      Matrix J = Matrix::Zero(3, 6);
      J.block<3, 3>(0, 3) = pose.rotation().matrix();
      *H = J;
    }
    return r;
  }

 private:
  Point3 p0_;
};

}  // namespace

int main(int argc, char** argv) {
  std::string data_dir = "/tmp/fgdata";
  double start = 450.0, win = 60.0, node_dt = 0.1, cut = 271.0;
  double sig_range = 5.0, sig_pos0 = 10.0, sig_rot0_deg = 3.0, sig_vel0 = 1.0;
  double sig_acc_bias0 = 0.2, sig_gyr_bias0 = 0.01;
  double imu_acc_sig = 0.1, imu_gyr_sig = 0.01;
  Vector3d bias_acc(0, 0, 0), bias_gyr(0, 0, 0);
  bool bias_fix = false, null_prior = false;
  double null_sigma = 2.0, obs_sigma = 50.0, null_ratio = 0.2,
         null_window = 10.0;
  int null_every = 1;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string { return argv[++i]; };
    if (a == "--data-dir") data_dir = next();
    else if (a == "--start") start = std::stod(next());
    else if (a == "--win") win = std::stod(next());
    else if (a == "--node-dt") node_dt = std::stod(next());
    else if (a == "--cut") cut = std::stod(next());
    else if (a == "--sig-range") sig_range = std::stod(next());
    else if (a == "--sig-pos0") sig_pos0 = std::stod(next());
    else if (a == "--sig-rot0-deg") sig_rot0_deg = std::stod(next());
    else if (a == "--sig-vel0") sig_vel0 = std::stod(next());
    else if (a == "--sig-acc-bias0") sig_acc_bias0 = std::stod(next());
    else if (a == "--sig-gyr-bias0") sig_gyr_bias0 = std::stod(next());
    else if (a == "--imu-acc-sig") imu_acc_sig = std::stod(next());
    else if (a == "--imu-gyr-sig") imu_gyr_sig = std::stod(next());
    else if (a == "--bias-acc") {
      for (int k = 0; k < 3; ++k) bias_acc[k] = std::stod(next());
    } else if (a == "--bias-gyr") {
      for (int k = 0; k < 3; ++k) bias_gyr[k] = std::stod(next());
    } else if (a == "--bias-fix") bias_fix = true;
    else if (a == "--null-prior") null_prior = true;
    else if (a == "--null-sigma") null_sigma = std::stod(next());
    else if (a == "--obs-sigma") obs_sigma = std::stod(next());
    else if (a == "--null-ratio") null_ratio = std::stod(next());
    else if (a == "--null-window") null_window = std::stod(next());
    else if (a == "--null-every") null_every = std::stoi(next());
    else {
      std::cerr << "unknown option " << a << std::endl;
      return 1;
    }
  }

  const auto truth = load_states(data_dir + "/truth.csv");
  const auto ekf = load_states(data_dir + "/ekf.csv");
  const auto imu = load_imu(data_dir + "/imu.csv");
  const auto ranges = load_ranges(data_dir + "/range.csv");
  if (truth.empty() || ekf.empty() || imu.empty()) {
    std::cerr << "missing input data in " << data_dir << std::endl;
    return 1;
  }

  const double T0 = truth.front().t;
  const double t0 = T0 + cut + start;
  const double t1 = t0 + win;
  const int N = static_cast<int>(std::lround(win / node_dt)) + 1;
  std::vector<double> tn(N);
  for (int i = 0; i < N; ++i) tn[i] = t0 + i * node_dt;

  const imuBias::ConstantBias b0(bias_acc, bias_gyr);
  const Key B = symbol('b', 0);

  NonlinearFactorGraph graph;
  Values initial;
  initial.insert(B, b0);

  std::vector<Key> X(N), V(N);
  std::vector<Vector3d> ekf_xyz(N), ekf_vel(N);
  for (int i = 0; i < N; ++i) {
    X[i] = symbol('x', i);
    V[i] = symbol('v', i);
    auto [pose, vel] = state_at(ekf, tn[i]);
    initial.insert(X[i], pose);
    initial.insert(V[i], vel);
    auto [ep, ev] = state_at(ekf, tn[i]);
    ekf_xyz[i] = ep.translation();
    ekf_vel[i] = ev;
  }

  auto pose0 = state_at(ekf, t0);
  graph.emplace_shared<PriorFactor<Pose3>>(
      X[0], pose0.first,
      noiseModel::Diagonal::Sigmas(
          (Vector(6) << sig_rot0_deg * M_PI / 180.0,
           sig_rot0_deg * M_PI / 180.0, sig_rot0_deg * M_PI / 180.0,
           sig_pos0, sig_pos0, sig_pos0).finished()));
  graph.emplace_shared<PriorFactor<Vector3>>(
      V[0], pose0.second, noiseModel::Isotropic::Sigma(3, sig_vel0));
  Vector bias_sig(6);
  if (bias_fix) {
    bias_sig.setConstant(1e-5);
  } else {
    bias_sig << sig_acc_bias0, sig_acc_bias0, sig_acc_bias0,
        sig_gyr_bias0, sig_gyr_bias0, sig_gyr_bias0;
  }
  graph.emplace_shared<PriorFactor<imuBias::ConstantBias>>(
      B, b0, noiseModel::Diagonal::Sigmas(bias_sig));

  auto params = PreintegrationParams::MakeSharedU(9.81);
  params->setGyroscopeCovariance(Matrix3d::Identity() * imu_gyr_sig * imu_gyr_sig);
  params->setAccelerometerCovariance(Matrix3d::Identity() * imu_acc_sig * imu_acc_sig);
  params->setIntegrationCovariance(Matrix3d::Identity() * 1e-8);

  std::vector<double> imu_ts(imu.size());
  std::vector<double> imu_dt(imu.size(), 0.005);
  for (size_t k = 0; k < imu.size(); ++k) {
    imu_ts[k] = imu[k].t;
    if (k > 0) imu_dt[k] = imu[k].t - imu[k - 1].t;
  }

  for (int i = 0; i + 1 < N; ++i) {
    PreintegratedImuMeasurements pim(params, b0);
    auto k0 = std::upper_bound(imu_ts.begin(), imu_ts.end(), tn[i]) -
              imu_ts.begin();
    auto k1 = std::upper_bound(imu_ts.begin(), imu_ts.end(), tn[i + 1]) -
              imu_ts.begin();
    for (auto k = k0; k < k1; ++k) {
      const double dt = imu_dt[k];
      pim.integrateMeasurement(imu[k].dv / dt, imu[k].dtheta / dt, dt);
    }
    graph.emplace_shared<ImuFactor>(X[i], V[i], X[i + 1], V[i + 1], B, pim);
  }

  std::vector<int> rng_node;
  std::vector<Vector3d> rng_P;
  for (const auto& r : ranges) {
    if (r.t < t0 || r.t > t1) continue;
    const int i = static_cast<int>(std::lround((r.t - t0) / node_dt));
    if (i < 0 || i >= N) continue;
    const Vector3d P = p_enu_from_ned(r.P_ned);
    const Vector3d dp(r.dp_ned[1], r.dp_ned[0], -r.dp_ned[2]);
    graph.emplace_shared<RangeFactor>(
        X[i], Point3(P), r.raw, r.c, dp,
        noiseModel::Isotropic::Sigma(1, sig_range));
    rng_node.push_back(i);
    rng_P.push_back(P);
  }

  if (null_prior) {
    // Per-node sliding-window LOS information at the EKF reference. Weak
    // directions get a strong EKF prior (state hold); strong directions stay
    // free for factor-graph smoothing.
    const int half = std::max(1, static_cast<int>(
                                     std::lround(null_window / node_dt / 2.0)));
    int n_weak = 0, n_checked = 0;
    double min_ratio = 1e9;
    for (int i = 0; i < N; i += std::max(1, null_every)) {
      Matrix3d J = Matrix3d::Zero();
      for (size_t j = 0; j < rng_node.size(); ++j) {
        if (std::abs(rng_node[j] - i) > half) continue;
        Vector3d v = rng_P[j] - ekf_xyz[i];
        const double d = std::max(v.norm(), 1e-3);
        const Vector3d u = v / d;
        J += u * u.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Matrix3d> es(J);
      const Vector3d w = es.eigenvalues();
      const Matrix3d Vv = es.eigenvectors();
      const double ratio = w[0] / std::max(w[2], 1e-12);
      min_ratio = std::min(min_ratio, ratio);
      ++n_checked;
      Matrix3d cov = Matrix3d::Zero();
      bool weak = false;
      for (int k = 0; k < 3; ++k) {
        const double sigma = (w[k] < null_ratio * w[2]) ? null_sigma : obs_sigma;
        if (w[k] < null_ratio * w[2]) weak = true;
        cov += sigma * sigma * Vv.col(k) * Vv.col(k).transpose();
      }
      if (weak) ++n_weak;
      graph.emplace_shared<PositionPriorFactor>(
          X[i], Point3(ekf_xyz[i]), noiseModel::Gaussian::Covariance(cov));
    }
    std::cout << "  nullspace sliding " << null_window << "s: min ratio "
              << std::fixed << std::setprecision(3) << min_ratio
              << " weak nodes " << n_weak << "/" << n_checked << std::endl;
  }

  std::cout << "window eval " << start << ".." << start + win
            << " nodes=" << N << " imu="
            << (std::count_if(imu_ts.begin(), imu_ts.end(), [&](double t) {
                  return t0 < t && t <= t1;
                }))
            << " ranges=" << rng_node.size()
            << " factors=" << graph.size() << std::endl;

  const double err0 = graph.error(initial);
  LevenbergMarquardtParams lm;
  lm.setMaxIterations(50);
  lm.setRelativeErrorTol(1e-6);
  LevenbergMarquardtOptimizer optimizer(graph, initial, lm);
  const Values result = optimizer.optimize();
  std::cout << "opt error " << std::fixed << std::setprecision(1) << err0
            << " -> " << graph.error(result) << std::endl;

  std::vector<Vector3d> fg_xyz(N), truth_xyz(N);
  for (int i = 0; i < N; ++i) {
    fg_xyz[i] = result.at<Pose3>(X[i]).translation();
    truth_xyz[i] = state_at(truth, tn[i]).first.translation();
  }
  auto err_at = [&](int i) {
    return (fg_xyz[i] - truth_xyz[i]).norm();
  };
  auto ekf_err_at = [&](int i) {
    return (ekf_xyz[i] - truth_xyz[i]).norm();
  };
  double rms_fg = 0, rms_ekf = 0;
  for (int i = 0; i < N; ++i) {
    rms_fg += std::pow(err_at(i), 2);
    rms_ekf += std::pow(ekf_err_at(i), 2);
  }
  rms_fg = std::sqrt(rms_fg / N);
  rms_ekf = std::sqrt(rms_ekf / N);
  auto idx_lag = [&](double lag) {
    return static_cast<int>(std::lround((win - lag) / node_dt));
  };
  std::cout << "  END FG " << err_at(N - 1) << " EKF " << ekf_err_at(N - 1)
            << " | lag10 FG " << err_at(idx_lag(10)) << " EKF "
            << ekf_err_at(idx_lag(10)) << " | lag20 FG "
            << err_at(idx_lag(20)) << " EKF " << ekf_err_at(idx_lag(20))
            << std::endl;
  std::cout << "  RMS FG " << rms_fg << " EKF " << rms_ekf << std::endl;

  double rr2 = 0;
  // recompute range residuals from stored node/P and matching raw rows
  {
    size_t j = 0;
    double sum2 = 0;
    size_t used = 0;
    for (const auto& r : ranges) {
      if (r.t < t0 || r.t > t1) continue;
      const int i = static_cast<int>(std::lround((r.t - t0) / node_dt));
      if (i < 0 || i >= N) continue;
      const Vector3d P = p_enu_from_ned(r.P_ned);
      const Vector3d dp(r.dp_ned[1], r.dp_ned[0], -r.dp_ned[2]);
      Vector3d v = P - fg_xyz[i];
      const double d = std::max(v.norm(), 1e-3);
      const Vector3d u = v / d;
      const double res = d + r.c + u.dot(dp) - r.raw;
      sum2 += res * res;
      ++used;
      ++j;
    }
    if (used) rr2 = std::sqrt(sum2 / used);
    std::cout << "  range rms " << rr2 << std::endl;
  }

  const auto bias = result.at<imuBias::ConstantBias>(B);
  std::cout << std::setprecision(4) << "  bias acc "
            << bias.accelerometer().transpose() << " gyr "
            << bias.gyroscope().transpose() << std::endl;
  return 0;
}
