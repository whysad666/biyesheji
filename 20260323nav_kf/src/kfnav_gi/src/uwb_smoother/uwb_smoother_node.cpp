// Fixed-lag sliding-window factor graph on top of the delta-p compensated EKF.
//
// Inputs (same bag time base):
//   /kfnav_gi/output  Float64MultiArray: EKF nav + [bg(3), ba(3), pos_sigma(3)]
//   /zh_origin        Float64MultiArray: t, steady_t, dtheta(3), dvel(3)
//   /range            Float64MultiArray: t, [anchor_id, lat, lon, alt, range]*
// Output:
//   /kfnav_gi/smoothed Float64MultiArray, same layout as the EKF nav message.
//
// The EKF trajectory is used as a state-hold reference.  A nullspace-shaped
// position prior keeps the graph from drifting along unobservable UWB
// directions while leaving observable directions free for smoothing.

#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>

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
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace {

using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::Vector4d;
using gtsam::Key;
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::symbol;

constexpr double kR2D = 180.0 / M_PI;
constexpr double kD2R = M_PI / 180.0;

const Matrix3d kT_NED2ENU =
    (Matrix3d() << 0, 1, 0, 1, 0, 0, 0, 0, -1).finished();

// WGS84
constexpr double kWgsA = 6378137.0;
constexpr double kWgsF = 1.0 / 298.257223563;
constexpr double kWgsE2 = kWgsF * (2.0 - kWgsF);

struct Calib {
  double c = 0.0;
  Vector3d dp_ned = Vector3d::Zero();
};

struct NavRef {
  double t = 0.0;
  Vector3d p_enu = Vector3d::Zero();
  Vector3d v_enu = Vector3d::Zero();
  Vector4d q_ned = Vector4d(1, 0, 0, 0);
  Vector3d bg = Vector3d::Zero();
  Vector3d ba = Vector3d::Zero();
  Vector3d sigma_pos = Vector3d::Constant(5.0);
};

struct ImuSample {
  double t = 0.0;
  Vector3d dtheta = Vector3d::Zero();
  Vector3d dv = Vector3d::Zero();
  double dt = 0.005;
};

struct RangeSample {
  double t = 0.0;
  int aid = -1;
  Vector3d blh = Vector3d::Zero();
  double raw = 0.0;
  double sigma = 5.0;
  bool accepted = true;
  int position_mode = 2;
  double residual = 0.0;
  Vector3d dp_ned = Vector3d::Zero();
  bool from_ekf = false;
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

Vector3d blh_to_ecef(const Vector3d& blh) {
  const double lat = blh[0], lon = blh[1], h = blh[2];
  const double sl = std::sin(lat), cl = std::cos(lat);
  const double N = kWgsA / std::sqrt(1.0 - kWgsE2 * sl * sl);
  return Vector3d((N + h) * cl * std::cos(lon),
                  (N + h) * cl * std::sin(lon),
                  (N * (1.0 - kWgsE2) + h) * sl);
}

Matrix3d ecef_to_enu_rotation(const Vector3d& blh) {
  const double lat = blh[0], lon = blh[1];
  const double sl = std::sin(lat), cl = std::cos(lat);
  const double so = std::sin(lon), co = std::cos(lon);
  Matrix3d R;
  R << -so, co, 0,
       -sl * co, -sl * so, cl,
       cl * co, cl * so, sl;
  return R;
}

Vector3d ecef_to_blh(const Vector3d& ecef) {
  const double x = ecef[0], y = ecef[1], z = ecef[2];
  const double lon = std::atan2(y, x);
  const double p = std::hypot(x, y);
  double lat = std::atan2(z, p * (1.0 - kWgsE2));
  double h = 0.0;
  for (int i = 0; i < 8; ++i) {
    const double sl = std::sin(lat);
    const double N = kWgsA / std::sqrt(1.0 - kWgsE2 * sl * sl);
    h = p / std::cos(lat) - N;
    lat = std::atan2(z, p * (1.0 - kWgsE2 * N / (N + h)));
  }
  return Vector3d(lat, lon, h);
}

Vector4d q_from_rpy(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);
  const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
  const double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
  return Vector4d(cr * cp * cy + sr * sp * sy,
                  sr * cp * cy - cr * sp * sy,
                  cr * sp * cy + sr * cp * sy,
                  cr * cp * sy - sr * sp * cy);
}

Vector3d rpy_from_R_ned(const Matrix3d& R) {
  const double pitch = std::asin(std::max(-1.0, std::min(1.0, -R(2, 0))));
  const double roll = std::atan2(R(2, 1), R(2, 2));
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  return Vector3d(roll, pitch, yaw);
}

Vector4d slerp(const Vector4d& qa, const Vector4d& qb, double u) {
  Vector4d a = qa.normalized();
  Vector4d b = qb.normalized();
  double d = a.dot(b);
  if (d < 0) {
    b = -b;
    d = -d;
  }
  if (d > 0.9995) return (a + u * (b - a)).normalized();
  const double th0 = std::acos(std::max(-1.0, std::min(1.0, d)));
  const double th = th0 * u;
  Vector4d q2 = (b - a * d).normalized();
  return (a * std::cos(th) + q2 * std::sin(th)).normalized();
}

Rot3 rot_from_q_enu(const Vector4d& q_ned) {
  return Rot3(kT_NED2ENU *
              Rot3::Quaternion(q_ned[0], q_ned[1], q_ned[2], q_ned[3]).matrix());
}

// Range factor: r = ||P - p|| + c + u . dp - raw.
class RangeFactor : public gtsam::NoiseModelFactorN<Pose3> {
 public:
  RangeFactor(Key key, const gtsam::Point3& P, double raw, double c,
              const Vector3d& dp, const gtsam::SharedNoiseModel& model)
      : gtsam::NoiseModelFactorN<Pose3>(model, key),
        P_(P), raw_(raw), c_(c), dp_(dp) {}

  gtsam::Vector evaluateError(const Pose3& pose,
                              gtsam::OptionalMatrixType H) const override {
    const Vector3d p = pose.translation();
    Vector3d v = P_ - p;
    double d = v.norm();
    if (d < 1e-3) d = 1e-3;
    const Vector3d u = v / d;
    const double residual = d + c_ + u.dot(dp_) - raw_;
    if (H) {
      MatrixXd J = MatrixXd::Zero(1, 6);
      const Vector3d Jp = -u - (dp_ - u * u.dot(dp_)) / d;
      J.block<1, 3>(0, 3) = Jp.transpose() * pose.rotation().matrix();
      *H = J;
    }
    return (gtsam::Vector(1) << residual).finished();
  }

 private:
  gtsam::Point3 P_;
  double raw_;
  double c_;
  Vector3d dp_;
};

class PositionPriorFactor : public gtsam::NoiseModelFactorN<Pose3> {
 public:
  PositionPriorFactor(Key key, const gtsam::Point3& p0,
                      const gtsam::SharedNoiseModel& model)
      : gtsam::NoiseModelFactorN<Pose3>(model, key), p0_(p0) {}

  gtsam::Vector evaluateError(const Pose3& pose,
                              gtsam::OptionalMatrixType H) const override {
    const Vector3d r = pose.translation() - p0_;
    if (H) {
      MatrixXd J = MatrixXd::Zero(3, 6);
      J.block<3, 3>(0, 3) = pose.rotation().matrix();
      *H = J;
    }
    return r;
  }

 private:
  gtsam::Point3 p0_;
};

struct Params {
  double window = 60.0;
  double node_dt = 0.2;
  double solve_period = 1.0;
  double sig_range = 5.0;
  double sig_pos0 = 10.0;
  double sig_rot0_deg = 3.0;
  double sig_vel0 = 1.0;
  double sig_acc_bias0 = 0.02;
  double sig_gyr_bias0 = 0.002;
  bool bias_fix = true;
  bool null_prior = true;
  int prior_mode = 1; // 0: start prior only, 1: weak-direction prior, 2: current EKF-shaped prior
  double null_sigma = 2.0;
  double obs_sigma = 50.0;
  double null_ratio = 0.2;
  double null_window = 10.0;
  double publish_lag = 0.0;
  double ekf_sigma_scale = 5.0;
  double min_prior_sigma = 0.5;
  double imu_acc_sig = 0.1;
  double imu_gyr_sig = 0.01;
  bool verbose = true;
  // Match EKF observable-subspace dp projection in range factors.
  bool dp_proj_enable = false;
  double dp_proj_threshold = 0.2;
  double dp_proj_window = 5.0;  // centered window total width, s
  bool range_input_is_filtered = true;  // false when subscribing raw /range
};

class UwbSmootherNode {
 public:
  UwbSmootherNode() : nh_(), pnh_("~") {
    pnh_.param("window", p_.window, 60.0);
    pnh_.param("node_dt", p_.node_dt, 0.2);
    pnh_.param("solve_period", p_.solve_period, 1.0);
    pnh_.param("sig_range", p_.sig_range, 5.0);
    pnh_.param("sig_pos0", p_.sig_pos0, 10.0);
    pnh_.param("sig_rot0_deg", p_.sig_rot0_deg, 3.0);
    pnh_.param("sig_vel0", p_.sig_vel0, 1.0);
    pnh_.param("sig_acc_bias0", p_.sig_acc_bias0, 0.02);
    pnh_.param("sig_gyr_bias0", p_.sig_gyr_bias0, 0.002);
    pnh_.param("bias_fix", p_.bias_fix, true);
    pnh_.param("null_prior", p_.null_prior, true);
    pnh_.param("prior_mode", p_.prior_mode, 1);
    pnh_.param("null_sigma", p_.null_sigma, 2.0);
    pnh_.param("obs_sigma", p_.obs_sigma, 50.0);
    pnh_.param("null_ratio", p_.null_ratio, 0.2);
    pnh_.param("null_window", p_.null_window, 10.0);
    pnh_.param("publish_lag", p_.publish_lag, 0.0);
    pnh_.param("ekf_sigma_scale", p_.ekf_sigma_scale, 5.0);
    pnh_.param("min_prior_sigma", p_.min_prior_sigma, 0.5);
    pnh_.param("imu_acc_sig", p_.imu_acc_sig, 0.1);
    pnh_.param("imu_gyr_sig", p_.imu_gyr_sig, 0.01);
    pnh_.param("verbose", p_.verbose, true);
    pnh_.param("dp_proj_enable", p_.dp_proj_enable, false);
    pnh_.param("dp_proj_threshold", p_.dp_proj_threshold, 0.2);
    pnh_.param("dp_proj_window", p_.dp_proj_window, 5.0);
    pnh_.param("range_input_is_filtered", p_.range_input_is_filtered, true);

    std::string nav_topic, imu_topic, range_topic, out_topic, calib_file;
    pnh_.param<std::string>("nav_topic", nav_topic, "/kfnav_gi/output");
    pnh_.param<std::string>("imu_topic", imu_topic, "/zh_origin");
    pnh_.param<std::string>("range_topic", range_topic, "/range");
    pnh_.param<std::string>("out_topic", out_topic, "/kfnav_gi/smoothed");
    pnh_.param<std::string>("calib_file", calib_file, "");
    pnh_.param<std::string>("output_csv", output_csv_, "");
    pnh_.param<int>("self_id", self_id_, 156);
    load_calib(calib_file);

    nav_sub_ = nh_.subscribe(nav_topic, 200, &UwbSmootherNode::nav_cb, this);
    imu_sub_ = nh_.subscribe(imu_topic, 2000, &UwbSmootherNode::imu_cb, this);
    std::string filtered_range_topic;
    pnh_.param<std::string>("filtered_range_topic", filtered_range_topic,
                            "/uwb/filtered_range");
    range_sub_ = nh_.subscribe(filtered_range_topic, 500,
                                &UwbSmootherNode::range_cb, this);
    pub_ = nh_.advertise<std_msgs::Float64MultiArray>(out_topic, 10);
    timer_ = nh_.createTimer(ros::Duration(p_.solve_period),
                             &UwbSmootherNode::timer_cb, this);
    if (!output_csv_.empty()) {
      csv_.open(output_csv_);
      if (csv_.is_open()) {
        csv_ << "t,lat,lon,alt,roll,pitch,yaw,vn,ve,vd,opt_ms,solve_ms\n" << std::flush;
      }
    }
    ROS_INFO_STREAM("uwb_smoother: window=" << p_.window << "s node_dt="
                    << p_.node_dt << "s calib=" << calib_file
                    << " anchors=" << calib_.size()
                    << " dp_proj=" << p_.dp_proj_enable
                    << " tau=" << p_.dp_proj_threshold
                    << " win=" << p_.dp_proj_window << "s"
                    << " range_input_is_filtered=" << p_.range_input_is_filtered);
  }

 private:
  void load_calib(const std::string& path) {
    if (path.empty()) return;
    std::ifstream f(path);
    if (!f) {
      ROS_WARN_STREAM("uwb_smoother: cannot open calib " << path);
      return;
    }
    std::string line;
    std::getline(f, line);
    std::vector<std::string> hdr;
    {
      std::stringstream ss(line);
      std::string x;
      while (std::getline(ss, x, ',')) hdr.push_back(x);
    }
    auto idx = [&](const std::string& name) {
      auto it = std::find(hdr.begin(), hdr.end(), name);
      return it == hdr.end() ? -1 : static_cast<int>(it - hdr.begin());
    };
    const int ia = idx("anchor_id"), ib = idx("b_init"), in = idx("dp_n"),
              ie = idx("dp_e"), id = idx("dp_d");
    if (ia < 0 || ib < 0) {
      ROS_WARN("uwb_smoother: calib header missing anchor_id/b_init");
      return;
    }
    while (std::getline(f, line)) {
      std::stringstream ss(line);
      std::vector<std::string> cols;
      std::string x;
      while (std::getline(ss, x, ',')) cols.push_back(x);
      if (static_cast<int>(cols.size()) <= std::max({ia, ib, in, ie, id})) continue;
      try {
        Calib c;
        c.c = std::stod(cols[ib]);
        if (in >= 0) c.dp_ned[0] = std::stod(cols[in]);
        if (ie >= 0) c.dp_ned[1] = std::stod(cols[ie]);
        if (id >= 0) c.dp_ned[2] = std::stod(cols[id]);
        calib_[std::stoi(cols[ia])] = c;
      } catch (...) {
      }
    }
  }

  void nav_cb(const std_msgs::Float64MultiArray::ConstPtr& msg) {
    const auto& d = msg->data;
    if (d.size() < 12) return;
    std::lock_guard<std::mutex> lk(mtx_);
    static bool origin_set = false;
    // EKF nav message stores lat/lon in degrees, altitude in metres.
    const double lat = d[9] * kD2R;
    const double lon = d[10] * kD2R;
    const double alt = d[11];
    if (!origin_set) {
      origin_blh_ = Vector3d(lat, lon, alt);
      origin_ecef_ = blh_to_ecef(origin_blh_);
      origin_set = true;
    }
    NavRef r;
    r.t = d[0];
    const double roll = d[3] * kD2R, pitch = d[4] * kD2R, yaw = d[5] * kD2R;
    r.v_enu = Vector3d(d[7], d[6], -d[8]);
    const Vector3d p_ned = Vector3d(lat, lon, alt);
    const Vector3d ecef = blh_to_ecef(p_ned);
    r.p_enu = ecef_to_enu_rotation(origin_blh_) * (ecef - origin_ecef_);
    r.q_ned = q_from_rpy(roll, pitch, yaw);
    if (d.size() >= 21) {
      r.bg = Vector3d(d[12], d[13], d[14]);
      r.ba = Vector3d(d[15], d[16], d[17]);
      r.sigma_pos = Vector3d(d[18], d[19], d[20]);
    }
    refs_.push_back(r);
    while (!refs_.empty() && refs_.front().t < r.t - p_.window - 5.0) {
      refs_.pop_front();
    }
  }

  void imu_cb(const std_msgs::Float64MultiArray::ConstPtr& msg) {
    const auto& d = msg->data;
    if (d.size() < 8) return;
    std::lock_guard<std::mutex> lk(mtx_);
    ImuSample s;
    s.t = d[0];
    s.dtheta = Vector3d(d[2], d[3], d[4]);
    s.dv = Vector3d(d[5], d[6], d[7]);
    if (!imu_.empty()) {
      s.dt = s.t - imu_.back().t;
      if (!(s.dt > 1e-4 && s.dt < 0.1)) s.dt = 0.005;
    }
    imu_.push_back(s);
    const double cutoff = s.t - p_.window - 5.0;
    while (!imu_.empty() && imu_.front().t < cutoff) imu_.pop_front();
  }

  void range_cb(const std_msgs::Float64MultiArray::ConstPtr& msg) {
    const auto& d = msg->data;
    if (d.size() < 6) return;
    const double t = d[0];
    std::lock_guard<std::mutex> lk(mtx_);
    if (p_.range_input_is_filtered) {
      if (d.size() < 13) return;
      RangeSample s;
      s.t = d[0];
      s.aid = static_cast<int>(std::lround(d[1]));
      s.blh = Vector3d(d[2], d[3], d[4]);
      s.raw = d[5];
      s.sigma = std::max(0.1, d[6]);
      s.accepted = d[7] > 0.5;
      s.position_mode = static_cast<int>(std::lround(d[8]));
      s.residual = d[9];
      s.dp_ned = Vector3d(d[10], d[11], d[12]);
      s.from_ekf = true;
      if (s.raw >= 1.0 && s.accepted && s.position_mode != 0) ranges_.push_back(s);
    } else {
      for (size_t i = 1; i + 4 < d.size(); i += 5) {
        RangeSample s;
        s.t = t;
        s.aid = static_cast<int>(std::lround(d[i]));
        s.blh = Vector3d(d[i + 1], d[i + 2], d[i + 3]);
        s.raw = d[i + 4];
        if (s.raw < 1.0) continue;
        ranges_.push_back(s);
      }
    }
    const double cutoff = t - p_.window - 5.0;
    while (!ranges_.empty() && ranges_.front().t < cutoff) {
      ranges_.pop_front();
    }
  }

  bool interp_ref(const std::deque<NavRef>& data, double t, NavRef& out) {
    if (data.size() < 2) return false;
    auto it = std::lower_bound(data.begin(), data.end(), t,
                               [](const NavRef& r, double v) { return r.t < v; });
    if (it == data.begin()) {
      out = data.front();
      return std::abs(out.t - t) < 0.5;
    }
    if (it == data.end()) {
      out = data.back();
      return std::abs(out.t - t) < 0.5;
    }
    const NavRef& b = *it;
    const NavRef& a = *(it - 1);
    const double u = (t - a.t) / (b.t - a.t);
    out.t = t;
    out.p_enu = (1 - u) * a.p_enu + u * b.p_enu;
    out.v_enu = (1 - u) * a.v_enu + u * b.v_enu;
    out.bg = (1 - u) * a.bg + u * b.bg;
    out.ba = (1 - u) * a.ba + u * b.ba;
    out.sigma_pos = (1 - u) * a.sigma_pos + u * b.sigma_pos;
    out.q_ned = slerp(a.q_ned, b.q_ned, u);
    return true;
  }

  void timer_cb(const ros::TimerEvent&) { solve(); }

  void solve() {
    const ros::Time t_solve_start = ros::Time::now();
    std::deque<NavRef> refs;
    std::deque<ImuSample> imu;
    std::deque<RangeSample> ranges;
    Vector3d origin_blh, origin_ecef;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      refs = refs_;
      imu = imu_;
      ranges = ranges_;
      origin_blh = origin_blh_;
      origin_ecef = origin_ecef_;
    }
    if (refs.size() < 10 || imu.size() < 10) return;

    const double t1 = refs.back().t;
    const double t0 = t1 - p_.window;
    const int N = static_cast<int>(std::lround(p_.window / p_.node_dt)) + 1;
    if (N < 5) return;
    std::vector<double> tn(N);
    for (int i = 0; i < N; ++i) tn[i] = t0 + i * p_.node_dt;

    std::vector<NavRef> node_ref(N);
    for (int i = 0; i < N; ++i) {
      if (!interp_ref(refs, tn[i], node_ref[i])) return;
    }

    const Key B = symbol('b', 0);
    const gtsam::imuBias::ConstantBias b0(node_ref.back().ba, node_ref.back().bg);

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values initial;
    initial.insert(B, b0);
    std::vector<Key> X(N), V(N);
    for (int i = 0; i < N; ++i) {
      X[i] = symbol('x', i);
      V[i] = symbol('v', i);
      initial.insert(X[i], Pose3(rot_from_q_enu(node_ref[i].q_ned),
                                 gtsam::Point3(node_ref[i].p_enu)));
      initial.insert(V[i], node_ref[i].v_enu);
    }

    graph.emplace_shared<gtsam::PriorFactor<Pose3>>(
        X[0], initial.at<Pose3>(X[0]),
        gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector(6) << p_.sig_rot0_deg * kD2R,
             p_.sig_rot0_deg * kD2R, p_.sig_rot0_deg * kD2R, p_.sig_pos0,
             p_.sig_pos0, p_.sig_pos0).finished()));
    graph.emplace_shared<gtsam::PriorFactor<Vector3d>>(
        V[0], node_ref[0].v_enu, gtsam::noiseModel::Isotropic::Sigma(3, p_.sig_vel0));
    gtsam::Vector bsig(6);
    if (p_.bias_fix) {
      bsig.setConstant(1e-4);
    } else {
      bsig << p_.sig_acc_bias0, p_.sig_acc_bias0, p_.sig_acc_bias0,
          p_.sig_gyr_bias0, p_.sig_gyr_bias0, p_.sig_gyr_bias0;
    }
    graph.emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(
        B, b0, gtsam::noiseModel::Diagonal::Sigmas(bsig));

    auto prm = gtsam::PreintegrationParams::MakeSharedU(9.81);
    prm->setGyroscopeCovariance(Matrix3d::Identity() * p_.imu_gyr_sig * p_.imu_gyr_sig);
    prm->setAccelerometerCovariance(Matrix3d::Identity() * p_.imu_acc_sig * p_.imu_acc_sig);
    prm->setIntegrationCovariance(Matrix3d::Identity() * 1e-8);

    std::vector<double> its;
    its.reserve(imu.size());
    for (const auto& s : imu) its.push_back(s.t);
    for (int i = 0; i + 1 < N; ++i) {
      gtsam::PreintegratedImuMeasurements pim(prm, b0);
      auto k0 = std::upper_bound(its.begin(), its.end(), tn[i]) - its.begin();
      auto k1 = std::upper_bound(its.begin(), its.end(), tn[i + 1]) - its.begin();
      int used = 0;
      for (auto k = k0; k < k1; ++k) {
        const auto& s = imu[k];
        pim.integrateMeasurement(s.dv / s.dt, s.dtheta / s.dt, s.dt);
        ++used;
      }
      if (used == 0) continue;
      graph.emplace_shared<gtsam::ImuFactor>(X[i], V[i], X[i + 1], V[i + 1], B, pim);
    }

    std::vector<int> rng_node;
    std::vector<Vector3d> rng_P;
    std::vector<double> rng_raw;
    std::vector<double> rng_c;
    std::vector<Vector3d> rng_dp;
    auto project_dp = [&](const RangeSample& s, const Vector3d& dp_enu) -> Vector3d {
      if (!p_.dp_proj_enable || p_.dp_proj_window <= 0.0) return dp_enu;
      const double half = 0.5 * p_.dp_proj_window;
      Matrix3d J = Matrix3d::Zero();
      for (const auto& n : ranges) {
        if (n.t < t0 - 0.1 || n.t > t1 + 0.1) continue;
        if (std::abs(n.t - s.t) > half) continue;
        const Vector3d e2 = blh_to_ecef(n.blh);
        const Vector3d P2 = ecef_to_enu_rotation(origin_blh) * (e2 - origin_ecef);
        int j = static_cast<int>(std::lround((n.t - t0) / p_.node_dt));
        j = std::max(0, std::min(N - 1, j));
        Vector3d v = P2 - node_ref[j].p_enu;
        const double d = std::max(v.norm(), 1e-3);
        const Vector3d u = v / d;
        J += u * u.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Matrix3d> es(J);
      const Vector3d ev = es.eigenvalues();
      const Matrix3d V = es.eigenvectors();
      const double lmax = (ev.size() > 2) ? ev(2) : 0.0;
      if (lmax <= 1e-12) return dp_enu;
      Matrix3d Pobs = Matrix3d::Zero();
      for (int k = 0; k < 3; ++k) {
        if (ev(k) > p_.dp_proj_threshold * lmax) {
          Pobs += V.col(k) * V.col(k).transpose();
        }
      }
      return Pobs * dp_enu;
    };
    for (const auto& s : ranges) {
      if (s.t < t0 - 0.1 || s.t > t1 + 0.1) continue;
      auto cit = calib_.find(s.aid);
      if (cit == calib_.end()) continue;
      const Vector3d ecef = blh_to_ecef(s.blh);
      const Vector3d P_enu =
          ecef_to_enu_rotation(origin_blh) * (ecef - origin_ecef);
      const Vector3d dp_enu = s.from_ekf
          ? Vector3d(s.dp_ned[1], s.dp_ned[0], -s.dp_ned[2])
          : Vector3d(cit->second.dp_ned[1], cit->second.dp_ned[0],
                      -cit->second.dp_ned[2]);
      // from_ekf messages carry d_corr which already includes b/s and dp
      // correction; do not add dp again in the factor.
      const Vector3d dp_eff = s.from_ekf ? Vector3d::Zero() : project_dp(s, dp_enu);
      int i = static_cast<int>(std::lround((s.t - t0) / p_.node_dt));
      i = std::max(0, std::min(N - 1, i));
      graph.emplace_shared<RangeFactor>(
          X[i], gtsam::Point3(P_enu), s.raw, s.from_ekf ? 0.0 : cit->second.c,
          dp_eff, gtsam::noiseModel::Isotropic::Sigma(
              1, s.from_ekf ? std::max(0.1, s.sigma) : p_.sig_range));
      rng_node.push_back(i);
      rng_P.push_back(P_enu);
      rng_raw.push_back(s.raw);
      rng_c.push_back(s.from_ekf ? 0.0 : cit->second.c);
      rng_dp.push_back(dp_eff);
    }

    if (p_.null_prior && p_.prior_mode > 0) {
      const int half = std::max(
          1, static_cast<int>(std::lround(p_.null_window / p_.node_dt / 2.0)));
      for (int i = 0; i < N; ++i) {
        Matrix3d J = Matrix3d::Zero();
        for (size_t j = 0; j < rng_node.size(); ++j) {
          if (std::abs(rng_node[j] - i) > half) continue;
          Vector3d v = rng_P[j] - node_ref[i].p_enu;
          const double d = std::max(v.norm(), 1e-3);
          const Vector3d u = v / d;
          J += u * u.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Matrix3d> es(J);
        const Vector3d w = es.eigenvalues();
        const Matrix3d Vv = es.eigenvectors();
        Matrix3d cov = Matrix3d::Zero();
        const bool no_info = w[2] < 1e-9;
        // EKF uncertainty sets the reference-prior strength in observable
        // directions; weak directions are held at least as tightly as
        // null_sigma.  A confident EKF therefore keeps the graph close to it.
        const double s_ekf = node_ref[i].sigma_pos.cwiseAbs().maxCoeff();
        const double base = std::min(
            p_.obs_sigma,
            std::max(p_.min_prior_sigma, p_.ekf_sigma_scale * s_ekf));
        const double s_weak = std::min(p_.null_sigma, base);
        for (int k = 0; k < 3; ++k) {
          const bool weak = no_info || (w[k] < p_.null_ratio * w[2]);
          double sigma;
          if (p_.prior_mode == 1) {
            // Weak-direction-only EKF prior: strong directions are left free
            // to the IMU/UWB factors (1e3 m is effectively no prior).
            sigma = weak ? p_.null_sigma : 1.0e3;
          } else {
            // Legacy EKF-shaped prior retained for comparison.
            sigma = weak ? s_weak : base;
          }
          cov += sigma * sigma * Vv.col(k) * Vv.col(k).transpose();
        }
        graph.emplace_shared<PositionPriorFactor>(
            X[i], gtsam::Point3(node_ref[i].p_enu),
            gtsam::noiseModel::Gaussian::Covariance(cov));
      }
    }

    gtsam::LevenbergMarquardtParams lm;
    lm.setMaxIterations(p_.bias_fix ? 20 : 30);
    lm.setRelativeErrorTol(1e-6);
    const ros::Time t_opt_start = ros::Time::now();
    gtsam::LevenbergMarquardtOptimizer opt(graph, initial, lm);
    const gtsam::Values result = opt.optimize();
    last_opt_ms_ = (ros::Time::now() - t_opt_start).toSec() * 1000.0;
    last_solve_ms_ = (ros::Time::now() - t_solve_start).toSec() * 1000.0;
    max_opt_ms_ = std::max(max_opt_ms_, last_opt_ms_);
    ++solve_count_;
    if (p_.verbose) {
      ROS_INFO_STREAM_THROTTLE(5.0,
          "uwb_smoother timing: opt_ms=" << last_opt_ms_
          << " solve_ms=" << last_solve_ms_
          << " max_opt_ms=" << max_opt_ms_
          << " nodes=" << N << " ranges=" << rng_node.size());
    }

    int out_i = N - 1;
    if (p_.publish_lag > 0.0) {
      out_i -= static_cast<int>(std::lround(p_.publish_lag / p_.node_dt));
      out_i = std::max(0, std::min(N - 1, out_i));
    }
    const Pose3 pose = result.at<Pose3>(X[out_i]);
    const Vector3d v_enu = result.at<Vector3d>(V[out_i]);
    const auto bias = result.at<gtsam::imuBias::ConstantBias>(B);
    publish(pose, v_enu, bias, node_ref[out_i]);
  }

  void publish(const Pose3& pose, const Vector3d& v_enu,
               const gtsam::imuBias::ConstantBias& bias,
               const NavRef& ref) {
    const Vector3d p_enu = pose.translation();
    const Vector3d ecef =
        origin_ecef_ + ecef_to_enu_rotation(origin_blh_).transpose() * p_enu;
    const Vector3d blh = ecef_to_blh(ecef);
    const Matrix3d R_ned = kT_NED2ENU.transpose() * pose.rotation().matrix();
    const Vector3d rpy = rpy_from_R_ned(R_ned) * kR2D;

    std_msgs::Float64MultiArray msg;
    msg.data.reserve(21);
    msg.data.push_back(ref.t);
    msg.data.push_back(0.0);
    msg.data.push_back(0.0);
    msg.data.push_back(rpy[0]);
    msg.data.push_back(rpy[1]);
    msg.data.push_back(rpy[2]);
    msg.data.push_back(v_enu[1]);
    msg.data.push_back(v_enu[0]);
    msg.data.push_back(-v_enu[2]);
    msg.data.push_back(blh[0]);
    msg.data.push_back(blh[1]);
    msg.data.push_back(blh[2]);
    for (int i = 0; i < 3; ++i) msg.data.push_back(bias.gyroscope()[i]);
    for (int i = 0; i < 3; ++i) msg.data.push_back(bias.accelerometer()[i]);
    for (int i = 0; i < 3; ++i) msg.data.push_back(ref.sigma_pos[i]);
    pub_.publish(msg);

    if (csv_.is_open()) {
      csv_ << std::fixed << std::setprecision(9) << ref.t << ','
           << blh[0] * kR2D << ',' << blh[1] * kR2D << ',' << blh[2] << ','
           << rpy[0] << ',' << rpy[1] << ',' << rpy[2] << ','
           << v_enu[1] << ',' << v_enu[0] << ',' << -v_enu[2] << ','
           << last_opt_ms_ << ',' << last_solve_ms_ << '\n'
           << std::flush;
    }
    if (p_.verbose) {
      ROS_INFO_STREAM_THROTTLE(2.0, "uwb_smoother: t=" << ref.t
                               << " p_enu=" << p_enu.transpose());
    }
  }

  ros::NodeHandle nh_, pnh_;
  ros::Subscriber nav_sub_, imu_sub_, range_sub_;
  ros::Publisher pub_;
  ros::Timer timer_;
  std::mutex mtx_;
  std::deque<NavRef> refs_;
  std::deque<ImuSample> imu_;
  std::deque<RangeSample> ranges_;
  Vector3d origin_blh_ = Vector3d::Zero();
  Vector3d origin_ecef_ = Vector3d::Zero();
  std::map<int, Calib> calib_;
  int self_id_ = 156;
  Params p_;
  std::ofstream csv_;
  std::string output_csv_;
  double last_opt_ms_ = 0.0;
  double last_solve_ms_ = 0.0;
  double max_opt_ms_ = 0.0;
  int solve_count_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "uwb_smoother");
  UwbSmootherNode node;
  ros::AsyncSpinner spinner(3);
  spinner.start();
  ros::waitForShutdown();
  return 0;
}
