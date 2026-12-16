#pragma once

#include <ros/ros.h>

#include <Eigen/Dense>
#include <chrono>
#include <deque>
#include <iomanip>
#include <iostream>
#include <map>
#include <vector>
#include <yaml-cpp/yaml.h>
#include <fileio/filebase.h>
#include <fileio/fileloader.h>
#include <fileio/filesaver.h>
#include <std_msgs/Float64MultiArray.h>

#include <boost/interprocess/sync/interprocess_semaphore.hpp>
#include <common/angle.h>
#include <common/earth.h>
#include <mutex>
#include <sema_deque.h>

#include <kf_gins_types.h>

#include <pi_engine.h>
#include <inspv_stekf_15.h>
#include <range_types.h>
#include <range_calib.h>
#include <range_init_calib.h>
#include <range_consistency.h>
#include <range_bias_estimator.h>
#include <uwb_time_align.h>
#include <uwb_debug_logger.h>

#include <datagram.h>
#include <socket_send.h>

#include <coarse_align_i0.h>
#include <coarse_align_compass.h>
#include <cmath>


class KfNav {
public:
    static const uint64_t IMU_LOG_MAX = 100000; // 200*500, 允许存储500S的惯性数据
    using NavPubPtr = ros::Publisher;

    explicit KfNav();
    ~KfNav() = default;

    void gnss_ins_thread();
    void realtime_ins_thread();

    void callback_inertial(std::vector<double> data);
    auto waitIMU_main() -> IMU;
    auto waitIMU_rt() -> IMU;

    void callback_gnss_origin(std::vector<double> data);
    auto waitGNSS_Origin() -> GNSS;

    void callback_mag(std::vector<double> data);
    auto magYawInWindow(uint64_t start_time, uint64_t end_time, const Eigen::Vector3d &roll_pitch_yaw,
                        double &yaw) -> bool;

    void callback_baro(std::vector<double> data);
    auto waitBARO() -> BARO;

    //range
    void callback_range(std::vector<double> data);
    auto waitRANGE() -> RANGE;

    void publishNavState(const NavState &nav_state, const Eigen::Vector3d &pos_sigma);
    void dispVector(std::string title, const Eigen::Vector3d &vec);
    void dispNavState(std::string title, const NavState &nav_state);

protected:
    void writeNavResult(uint64_t update_cnt, uint64_t predict_cnt, const NavState &navstate, const GNSS &gnss,
                        const Eigen::MatrixXd &cov, double omega_rms);

    void sendNavState(const NavState &nav_state);
   

private:
    YAML::Node config;

    ImuCalib imu_calib;

    uint64_t align_start_time = UINT64_MAX;
    uint64_t ca_end_time = 0;

    boost::interprocess::interprocess_semaphore state0_sem;
    std::mutex state0_mutex;
    NavState state0;
    uint64_t state0_update_cnt;

    NavPubPtr gi_pub;
    socket_send context;

    double m_time_last;
    uint64_t last_imu_time = 0;
    int last_imu_frame_index = -1;
    bool has_last_imu = false;
    bool has_last_imu_frame_index = false;
    int is_redirect_from_file;
    bool is_gnss_using;
    FileSaver fs; // 用于保存导航轨迹的文件

    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;

    // IMU
    SemaDeque<IMU> main_imu_buf;
    SemaDeque<IMU> rt_imu_buf;
    ros::Subscriber imu_sub;

    //baro
    SemaDeque<BARO> baro_buf;
    ros::Subscriber baro_sub;

    // Magnetometer
    SemaDeque<MAG> mag_buf;
    ros::Subscriber mag_sub;

    //range
    SemaDeque<RANGE> range_buf;
    ros::Subscriber range_sub;
    ros::Publisher filtered_range_pub_;

    // Phase 2 UWB compensation
    UwbPvaHistory uwb_pva_history_;
    AnchorVelocityTracker uwb_anchor_vel_;
    UwbDebugLogger uwb_logger_;
    bool uwb_logger_ready_ = false;

    // Phase 3 dynamic initialization / calibration table
    RangeCalibTable range_calib_table_;
    RangeInitCalibrator range_init_calibrator_;
    RangeConsistencyChecker range_checker_;
    RangeBiasEstimator range_bias_estimator_;

    // 门限锁死恢复：每链路连续拒绝计数、恢复窗口和最近残差。
    struct RangeGateRecoveryState {
        int reject_streak = 0;
        int recovery_left = 0;
        std::deque<double> recent_res;
    };
    std::map<int, RangeGateRecoveryState> gate_recovery_;
    bool dynamic_init_active_ = false;
    bool dynamic_init_pending_ = false;
    bool range_update_enabled_ = true;
    int64_t dynamic_init_start_ns_ = 0;
    int64_t dynamic_init_duration_ns_ = 0;
    // 几何可观测性连续帧计数：单帧闪开不算，GNSS 丢失后重新计数。
    int obs_geom_streak_ = 0;
    int64_t obs_geom_last_ns_ = 0;
    bool obs_prev_gnss_ok_ = false;
    // δp 可观测子空间投影：窗口化 LOS 统计 + 特征方向滞回，避免单帧跳变。
    struct DpLosSnapshot {
        int64_t t_ns = 0;
        std::vector<Eigen::Vector3d> los;
    };
    std::deque<DpLosSnapshot> dp_los_window_;
    struct PositionLosSample {
        int64_t t_ns = 0;
        int anchor_id = -1;
        Eigen::Vector3d los = Eigen::Vector3d::Zero();
    };
    std::deque<PositionLosSample> position_los_window_;
    int position_mode_state_ = 0;
    int64_t position_good_start_ns_ = 0;
    int64_t position_bad_start_ns_ = 0;
    bool dp_proj_initialized_ = false;
    bool dp_proj_keep_[3] = {false, false, false};
    void finishDynamicInit();
    

    // GNSS Origin
    SemaDeque<GNSS> gnss_origin_buf;
    ros::Subscriber gnss_origin_sub;
};
