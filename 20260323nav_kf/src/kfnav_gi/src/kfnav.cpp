#include "UtilityTool.h"
#include <imu_common.h>
#include <kfnav.h>
#include <param_common.h>
#include <param_loader.h>
#include <range_measurement_model.h>
#include <cmath>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <numeric>
#include <limits>

const uint64_t u1e9 = 1000000000L;
const double replay_rate = 0; // File replay rate, 0 disables delay

const static uint64_t secSigniDigit = 2;    // Precision for seconds
const static uint64_t meterSigniDigit = 4;  // Precision for meters
const static uint64_t degreeSigniDigit = 8; // Precision for degrees

KfNav::KfNav()
    : nh_(), private_nh_("~"), state0_sem(0)
      , m_time_last(-1)
{
    ROS_INFO(" -- KF-NAV : GNSS-INS STEKF loosely coupled kalman filter -- ");

    std::string param_file;
    private_nh_.param<std::string>("param_file", param_file, "");

    if (param_file.empty())
    {
        ROS_ERROR("no ROS parameter:[param_file] found");
        ros::shutdown();
        return;
    }
    
    ROS_INFO_STREAM("[param_file]: " << param_file);
    pload->load(param_file);
    config = YAML::LoadFile(param_file);

    std::cout << " #####\nCalib:              :" << std::endl;
    imu_calib = ImuCalib(config["calib"]);
    imu_calib.expr();

    private_nh_.param<int>("redirect_from_file", is_redirect_from_file, 0);

    if (is_redirect_from_file != 0)
    {
        printf("#####file start\n");
        std::string track_name;
        private_nh_.param<std::string>("track", track_name, "");

        if (track_name.empty())
        {
            ROS_ERROR("no ROS parameter:[track] found");
            ros::shutdown();
            return;
        }
        
        ROS_INFO_STREAM("[track]: " << track_name);
        
        FileLoader fimu(track_name + "/imu.txt", 20);
        FileLoader fmag(track_name + "/mag_origin.txt", 4);
        FileLoader fgnss_origin(track_name + "/gnss_origin.txt", 9);
        FileLoader fbaro(track_name + "/baro.txt", 2);
        FileLoader frange(track_name + "/range.txt", 20);

        while (!fimu.isEof())
        {
            bool valid;
            auto data = fimu.load(valid);
            if (valid)
            {
                callback_inertial(data);
            }
            else
            {
                LOG_INFO("IMU: Empty line");
            }
        }

        if (fmag.isOpen())
        {
            while (!fmag.isEof())
            {
                bool valid;
                auto data = fmag.load(valid);
                if (valid)
                {
                    callback_mag(data);
                }
                else
                {
                    LOG_INFO("MAG: Empty line");
                }
            }
        }

        while (!fgnss_origin.isEof())
        {
            bool valid;
            auto data = fgnss_origin.load(valid);
            if (valid)
            {
                callback_gnss_origin(data);
            }
            else
            {
                LOG_INFO("GNSS Origin: Empty line");
            }
        }
        while (!fbaro.isEof())
        {
            bool valid;
            auto data = fbaro.load(valid);
            if (valid)
            {
                callback_baro(data);
            }
            else
            {
                LOG_INFO("Baro: Empty line");
            }
        }

        while (!frange.isEof())
        {
            bool valid;
            auto data = frange.load(valid);
            if (valid)
            {
                callback_range(data);
            }
            else
            {
                LOG_INFO("Range: Empty line");
            }
        }
    }
    else
    {
        printf("#####ros start\n");
        imu_sub = nh_.subscribe<std_msgs::Float64MultiArray>(
            pload->imu_topic, 100,
            [this](const std_msgs::Float64MultiArray::ConstPtr &msg)
            { callback_inertial(msg->data); });
        
        gnss_origin_sub = nh_.subscribe<std_msgs::Float64MultiArray>(
            pload->gnss_origin_topic, 100,
            [this](const std_msgs::Float64MultiArray::ConstPtr &msg)
            { callback_gnss_origin(msg->data); });

        baro_sub = nh_.subscribe<std_msgs::Float64MultiArray>(
            pload->baro_topic, 100,
            [this](const std_msgs::Float64MultiArray::ConstPtr &msg)
            { callback_baro(msg->data); });

        range_sub = nh_.subscribe<std_msgs::Float64MultiArray>(
            pload->range_topic, 100,
            [this](const std_msgs::Float64MultiArray::ConstPtr &msg)
            { callback_range(msg->data); });
        filtered_range_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(
            "/uwb/filtered_range", 500);

        if (pload->is_mag_yaw_using)
        {
            mag_sub = nh_.subscribe<std_msgs::Float64MultiArray>(
                pload->mag_topic, 100,
                [this](const std_msgs::Float64MultiArray::ConstPtr &msg)
                { callback_mag(msg->data); });
        }
    }

    gi_pub = nh_.advertise<std_msgs::Float64MultiArray>(pload->gi_topic, 100);

    private_nh_.param<bool>("is_gnss_using", is_gnss_using, true);


    std::string dumpdir;
    private_nh_.param<std::string>("dump_root", dumpdir, "");

    if (dumpdir.empty())
    {
        ROS_ERROR("no ROS parameter:[dump_root] found");
        ros::shutdown();
        return;
    }
    
    ROS_INFO_STREAM("dump_root" << dumpdir);
    fs.open(dumpdir +
                std::to_string(std::chrono::duration_cast<std::chrono::seconds>(
                                   std::chrono::system_clock::now().time_since_epoch())
                                   .count()) +
                "nav.txt",
            0, FileSaver::TEXT);

    if (pload->uwb_comp_enable && !pload->uwb_debug_dir.empty())
    {
        const auto stamp = std::chrono::duration_cast<std::chrono::seconds>(
                               std::chrono::system_clock::now().time_since_epoch())
                               .count();
        uwb_logger_ready_ = uwb_logger_.open(pload->uwb_debug_dir, "uwb_" + std::to_string(stamp));
        if (!uwb_logger_ready_)
        {
            ROS_WARN("UWB debug logger disabled: cannot open directory %s", pload->uwb_debug_dir.c_str());
        }
    }

    std::thread thread_ins_pv(&KfNav::gnss_ins_thread, this);
    thread_ins_pv.detach();
}

void KfNav::callback_inertial(std::vector<double> data)
{
    if (data.size() == 0)
    {
        IMU message;
        message.time = UINT64_MAX;
        main_imu_buf.push(message);
        ROS_INFO_STREAM_ONCE("File redirect end. IMU data received: " << main_imu_buf.getPushCnt());
        return;
    }

    auto imu_steady_time = data[1];
    m_time_last = imu_steady_time;
    //printf("last imu time %.3f \n",data[1]);
    IMU message;
    message.time = data[0] * 1e9;
    //rintf("imu message time %.5f \n",data[0]*1e9);
    const double nominal_dt = 1.0 / pload->imudatarate;
    message.dt = nominal_dt;
    message.raw_sn = std::round(data[1] * 200);

    message.dtheta << data[2], data[3], data[4];
    message.dvel << data[5], data[6], data[7];
    if (data.size() > 8)
    {
        message.frame_index = static_cast<int>(std::round(data[8])) & 0xff;
        message.has_frame_index = true;
    }

    if (has_last_imu)
    {
        const double stamp_dt = message.time > last_imu_time ? static_cast<double>(message.time - last_imu_time) / 1e9 : -1.0;
        if (message.has_frame_index && has_last_imu_frame_index)
        {
            const int frame_delta = (message.frame_index - last_imu_frame_index + 256) % 256;
            if (frame_delta > 0)
            {
                message.frame_delta = frame_delta;
                message.lost_frames = frame_delta - 1;
                message.has_gap = message.lost_frames > 0;
                message.dt = frame_delta * nominal_dt;
            }
            else
            {
                message.frame_delta = 0;
                message.lost_frames = 0;
                message.has_gap = true;
                message.dt = stamp_dt > 0 ? stamp_dt : nominal_dt;
            }
        }
        else if (stamp_dt > 0)
        {
            message.dt = stamp_dt;
            message.frame_delta = std::max(1, static_cast<int>(std::round(stamp_dt / nominal_dt)));
            message.lost_frames = std::max(0, message.frame_delta - 1);
            message.has_gap = message.lost_frames > 0;
        }
    }

    last_imu_time = message.time;
    has_last_imu = true;
    if (message.has_frame_index)
    {
        last_imu_frame_index = message.frame_index;
        has_last_imu_frame_index = true;
    }
    //printf("push before %lf vel:%lf\n",data[2],data[5]);
    main_imu_buf.push(message);
    if (main_imu_buf.getPushCnt() == static_cast<uint64_t>(pload->imudatarate))
    {
        ROS_INFO_STREAM("One second of IMU data received. ");
    }
}

auto KfNav::waitIMU_main() -> IMU
{
    auto imu = main_imu_buf.pop();
    if (imu.time == UINT64_MAX)
    {
        ROS_INFO_STREAM("IMU data end (file mode).");
        imu.time = 0;
        return imu;
    }
    return ImuCommon::imuCalibration(imu, imu_calib);
}

auto KfNav::waitIMU_rt() -> IMU
{
    auto imu = rt_imu_buf.pop();
    if (imu.time == UINT64_MAX)
    {
        ROS_INFO_STREAM("IMU data end.");
        ros::shutdown();
        return imu;
    }
    return imu;
}

void KfNav::callback_gnss_origin(std::vector<double> data)
{
    if (data.size() == 0)
    {
        GNSS message;
        message.time = UINT64_MAX;
        gnss_origin_buf.push(message);
        ROS_INFO_STREAM_ONCE("File redirect end. GNSS Origin data received: " << gnss_origin_buf.getPushCnt());
        return;
    }

    GNSS message;
    message.time = data[0] * u1e9;

    message.flag_utc = false;
    message.utc_time = data[6] * u1e9;

    message.flag_pos = true;
    message.blh << data[3] * D2R, data[2] * D2R, data[4];
    message.std << 1, 1, 3;

    message.flag_vel = false;
    message.vel << 0, 0, 0;
    message.vstd << INFINITY, INFINITY, INFINITY;

    gnss_origin_buf.push(message);
    ROS_INFO_STREAM_ONCE("One GNSS Origin data received. ");
}

auto KfNav::waitGNSS_Origin() -> GNSS
{
    auto gnss = gnss_origin_buf.pop();
    if (gnss.time == UINT64_MAX)
    {
        ROS_INFO_STREAM("GNSS Origin data end.");
        ros::shutdown();
        return gnss;
    }
    return gnss;
}

void KfNav::callback_mag(std::vector<double> data)
{
    if (data.size() == 0)
    {
        MAG message;
        message.time = UINT64_MAX;
        mag_buf.push(message);
        ROS_INFO_STREAM_ONCE("File redirect end. MAG data received: " << mag_buf.getPushCnt());
        return;
    }
    if (data.size() < 4)
    {
        return;
    }

    MAG message;
    message.time = data[0] * u1e9;
    message.mag << data[1], data[2], data[3];
    if (std::isfinite(message.mag.x()) && std::isfinite(message.mag.y()) && std::isfinite(message.mag.z()))
    {
        mag_buf.push(message);
        ROS_INFO_STREAM_ONCE("One MAG data received. ");
    }
}

auto KfNav::magYawInWindow(uint64_t start_time, uint64_t end_time, const Eigen::Vector3d &roll_pitch_yaw,
                           double &yaw) -> bool
{
    if (!pload->is_mag_yaw_using || mag_buf.empty())
    {
        return false;
    }

    Eigen::Vector3d mag_sum = Eigen::Vector3d::Zero();
    size_t mag_count = 0;
    while (!mag_buf.empty() && mag_buf.front().time < start_time)
    {
        mag_buf.pop();
    }
    for (size_t i = 0; i < mag_buf.size(); i++)
    {
        const auto mag = mag_buf.at(i);
        if (mag.time == UINT64_MAX)
        {
            break;
        }
        if (mag.time > end_time)
        {
            break;
        }
        mag_sum += mag.mag;
        mag_count++;
    }
    if (mag_count == 0)
    {
        return false;
    }

    const Eigen::Vector3d mag_mean = mag_sum / static_cast<double>(mag_count);
    if (mag_mean.norm() < std::numeric_limits<double>::epsilon())
    {
        return false;
    }

    const double roll = roll_pitch_yaw[0];
    const double pitch = roll_pitch_yaw[1];
    const double mx = mag_mean[0];
    const double my = mag_mean[1];
    const double mz = mag_mean[2];

    const double mx_h = mx * cos(pitch) + my * sin(roll) * sin(pitch) + mz * cos(roll) * sin(pitch);
    const double my_h = my * cos(roll) - mz * sin(roll);
    yaw = atan2(my_h, mx_h);

    ROS_INFO_STREAM("MAG yaw used in initial alignment. samples: " << mag_count
                    << ", mean[uT]: " << mag_mean.transpose()
                    << ", yaw[deg]: " << yaw * R2D);
    return true;
}

void KfNav::callback_baro(std::vector<double> data)
{
    if (data.size() == 0)
    {
        ROS_INFO_STREAM_ONCE("File redirect end. Baro data received: " << baro_buf.getPushCnt());
        return;
    }
    else
    {
        BARO message;
        message.time = data[0] * 1e9;
        message.pressure = data[1];
        bool valid = true;
        for (double value : data)
        {
            if (value < -100)
            {
                valid = false;
                break;
            }
        }
        if (valid)
        {
            baro_buf.push(message);
            ROS_INFO_STREAM_ONCE("One Baro data received. ");
        }
        else
        {
            ROS_WARN("Received invalid baro data with negative values.");
        }
        return;
    }
}

void KfNav::callback_range(std::vector<double> data)
{
    if (data.size() == 0)
    {
        ROS_INFO_STREAM_ONCE("File redirect end. Range data received: " << range_buf.getPushCnt());
        return;
    }

    RANGE message;
    message.time = data[0] * u1e9;
    // Phase 1: 同时保存整数 ns 和 self_id，供后续时间对齐/标定查表使用。
    // time_ns 目前只写不读，不改变旧行为。
    message.time_ns = (message.time > 0.0) ? static_cast<uint64_t>(message.time) : 0ULL;
    message.self_id = pload->uwb_self_id;

    std::vector<int> anchor_ids = {
        pload->range_id_1_3[0], pload->range_id_1_3[1], pload->range_id_1_3[2],
        pload->range_id_4_6[0], pload->range_id_4_6[1], pload->range_id_4_6[2],
        pload->range_id_7_9[0], pload->range_id_7_9[1], pload->range_id_7_9[2],
        pload->range_id_10_12[0], pload->range_id_10_12[1], pload->range_id_10_12[2],
        pload->anchor_id_1_3[0], pload->anchor_id_1_3[1], pload->anchor_id_1_3[2]};

    std::vector<bool> flags(anchor_ids.size(), false);

    for (int i = 1; i < data.size();)
    {
        for (int j = 0; j < anchor_ids.size(); ++j)
        {
            if (data[i] == anchor_ids[j] && !flags[j])
            {
                rangeAnchorData anchor;
                anchor.tag = anchor_ids[j];
                anchor.position = Eigen::Vector3d(data[i + 1], data[i + 2], data[i + 3]);
                anchor.range = data[i + 4];
                anchor.time = message.time;
                anchor.time_ns = message.time_ns;
                message.anchors.push_back(anchor);
                flags[j] = true;
                i += 4;
                break;
            }
        }
        ++i;
    }

    range_buf.push(message);
    ROS_INFO_STREAM_ONCE("One Range data received. ");
}

auto KfNav::waitBARO() -> BARO
{
    auto baro = baro_buf.pop();
    if (baro.time == UINT64_MAX)
    {
        ROS_INFO_STREAM("Baro data end (file mode).");
        baro.time = 0;
        return baro;
    }
    return baro;
}

auto KfNav::waitRANGE() -> RANGE
{
    auto range = range_buf.pop();
    if (range.time == UINT64_MAX)
    {
        ROS_INFO_STREAM("Range data end (file mode).");
        range.time = 0;
        return range;
    }
    return range;
}

void KfNav::realtime_ins_thread()
{
    PIEngine pi;
    uint64_t pub_sn;
    uint64_t last_state0_update_cnt;
    state0_sem.wait();
    {
        std::lock_guard<std::mutex> lock(state0_mutex);
        pub_sn = state0.raw_sn;
        pi.initialize(state0);
        last_state0_update_cnt = state0_update_cnt;
        assert(pub_sn % 2 == 0);
    }
    IMU imu1, imu2;
    std::deque<IMU> imu_log;
    imu_log.clear();
    while (ros::ok())
    {
        imu1 = waitIMU_rt();
        imu2 = waitIMU_rt();

        {
            std::lock_guard<std::mutex> lock(state0_mutex);
            if (state0_update_cnt > last_state0_update_cnt)
            {
                pi.initialize(state0);
                last_state0_update_cnt = state0_update_cnt;
                while (imu_log.front().raw_sn <= pi.raw_imu_sn())
                {
                    imu_log.pop_front();
                }
                IMU oldimu1, oldimu2;
                for (auto ptr = imu_log.cbegin(); ptr != imu_log.cend();)
                {
                    oldimu1 = *ptr;
                    ptr++;
                    oldimu2 = *ptr;
                    ptr++;
                    pi.newImuProcess(oldimu1, oldimu2);
                }
                assert(pi.raw_imu_sn() == pub_sn);
            }
        }

        pi.newImuProcess(imu1, imu2);
        imu_log.push_back(imu1);
        imu_log.push_back(imu2);
        if (1)
        {
        }
        pub_sn = pi.raw_imu_sn();
        assert(imu_log.back().raw_sn == pi.raw_imu_sn());
        while (imu_log.size() > IMU_LOG_MAX)
        {
            LOG_WARN("IMU LOG size over limit, pop front.");
            imu_log.pop_front();
        }
    }
}

void KfNav::finishDynamicInit()
{
    std::string message;
    RangeInitResult result;
    const bool ok = range_init_calibrator_.solve(
        result, message,
        pload->uwb_dynamic_init_min_samples,
        pload->uwb_init_residual_std_max,
        pload->uwb_init_cond_max,
        pload->uwb_init_gate,
        pload->uwb_init_est_scale,
        pload->uwb_init_min_dstd,
        pload->uwb_init_scale_sigma_max,
        pload->uwb_init_scale_clamp);

    if (ok)
    {
        for (const auto &kv : result.links)
        {
            if (!kv.second.ok)
            {
                continue;
            }
            RangeCalib cal;
            cal.self_id = pload->uwb_self_id;
            cal.anchor_id = kv.first;
            cal.b_init = kv.second.b;
            cal.sigma_b = kv.second.sigma_b;
            const RangeCalib *old = range_calib_table_.find(cal.self_id, cal.anchor_id);
            cal.s_cal = kv.second.s;
            cal.k_cal = old ? old->k_cal : 0.0;
            cal.d_min = old ? old->d_min : pload->uwb_range_min;
            cal.d_max = old ? old->d_max : pload->uwb_range_max;
            range_calib_table_.upsert(cal);
        }
        // s/b 模型：τ 固定为 0，不再估计。
        range_calib_table_.setTau(0.0, 0.0);

        if (!pload->uwb_debug_dir.empty())
        {
            const std::string path = pload->uwb_debug_dir + "/init_calib_table.csv";
            if (range_calib_table_.writeCsv(path, pload->uwb_self_id))
            {
                ROS_INFO_STREAM("UWB DYNAMIC_INIT table written: " << path);
            }
        }

        ROS_INFO_STREAM("UWB DYNAMIC_INIT PASSED (s/b model): cond=" << result.cond
                        << " residual_std=" << result.residual_std
                        << " m; " << message);
    }
    else
    {
        ROS_WARN_STREAM("UWB DYNAMIC_INIT FAILED: " << message
                        << "; cond=" << result.cond
                        << " residual_std=" << result.residual_std
                        << " m; using fallback table/defaults");
    }

    for (const auto &kv : result.links)
    {
        ROS_INFO_STREAM("  UWB init link " << kv.first
                        << ": n=" << kv.second.n
                        << " b=" << kv.second.b
                        << " sigma_b=" << kv.second.sigma_b
                        << " s=" << kv.second.s
                        << " sigma_s=" << kv.second.sigma_s
                        << " res_std=" << kv.second.residual_std
                        << " ok=" << kv.second.ok);
    }

    dynamic_init_active_ = false;
    dynamic_init_pending_ = false;
    range_update_enabled_ = pload->is_range_using;
    range_init_calibrator_.reset();
}

void KfNav::gnss_ins_thread()
{
    assert(pload->ca_timelen > 0);

    IMU imu1, imu2;
    GNSS gnss;
    BARO baro;
    RANGE range;

    CoarseAlignI0 ca;
    CoarseAlignCompass ca_compass;
    const auto num_ca_sample = static_cast<size_t>(pload->ca_timelen * pload->imudatarate);
    while (main_imu_buf.size() < num_ca_sample)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    LOG_INFO("IMU data enough, start initial alignment.");
    for (size_t i = 0; i < num_ca_sample; i++)
    {
        imu1 = ImuCommon::imuCalibration(main_imu_buf.at(i), imu_calib);
        ROS_INFO_ONCE("Init IMU data used.");
        align_start_time = std::min(align_start_time, imu1.time);
        ca_end_time = std::max(ca_end_time, imu1.time);
        ca.update(imu1);
        ca_compass.addImuData(imu1);
    }

    Eigen::Vector3d pos_mean;
    {
        std::vector<GNSS> gnssvec;
        gnssvec.clear();
        printf("###Wait for GNSS data ready to calculate the initial position...\n");
        while (gnss_origin_buf.empty() || gnss_origin_buf.back().time < ca_end_time)
        {
            // 10 ms 粒度：减少 CA 与主循环之间的数据积压，
            // 让 nav 起点由 ca_end_time 决定，而不是墙钟。
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        while (!gnss_origin_buf.empty() && gnss_origin_buf.front().time < align_start_time)
        {
            waitGNSS_Origin();
        }
        for (size_t i = 0; i < gnss_origin_buf.size() && gnss_origin_buf.at(i).time <= ca_end_time; i++)
        {
            gnss = gnss_origin_buf.at(i);
            ROS_INFO_ONCE("Init GNSS data used.");
            //printf("blh:%f %f %f",gnss.blh(0),gnss.blh(1),gnss.blh(2));
            gnssvec.push_back(gnss);
        }
        LOG_INFO("GNSS during CA num: " << gnssvec.size());

        Eigen::Vector3d pos_sum = Eigen::Vector3d::Zero();
        for (auto gnss_item : gnssvec)
        {
            pos_sum += gnss_item.blh;
        }
        pos_mean = pos_sum / gnssvec.size();
    }
    dispVector("Init Position mean: ", pos_mean.cwiseProduct(Eigen::Vector3d(R2D, R2D, 1.0)));

    ca.set(pos_mean[0], pos_mean[2], 1.0 / pload->imudatarate);
    auto cai0_atti = ca.calc();
    const auto compass_euler = ca_compass.getEuler(false);
    const auto i0_euler = cai0_atti.euler;
    cai0_atti.euler[0] = compass_euler[0];
    cai0_atti.euler[1] = compass_euler[1];
    cai0_atti.cbn = Rotation::euler2matrix(cai0_atti.euler);
    cai0_atti.qbn = Rotation::euler2quaternion(cai0_atti.euler);
    ROS_INFO_STREAM("Initial roll/pitch replaced by CoarseAlignCompass. I0 roll/pitch[deg]: "
                    << i0_euler[0] * R2D << ", " << i0_euler[1] * R2D
                    << "; compass roll/pitch[deg]: " << compass_euler[0] * R2D << ", "
                    << compass_euler[1] * R2D);
    if (pload->is_mag_yaw_using)
    {
        int mag_wait_cnt = 0;
        while ((mag_buf.empty() || mag_buf.back().time < ca_end_time) && ros::ok() && mag_wait_cnt < 100)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            mag_wait_cnt++;
        }
    }
    double mag_yaw = 0;
    if (magYawInWindow(align_start_time, ca_end_time, cai0_atti.euler, mag_yaw))
    {
        const double coarse_yaw = cai0_atti.euler[2];
        cai0_atti.euler[2] = mag_yaw;
        cai0_atti.cbn = Rotation::euler2matrix(cai0_atti.euler);
        cai0_atti.qbn = Rotation::euler2quaternion(cai0_atti.euler);
        ROS_INFO_STREAM("Initial yaw replaced by magnetometer. coarse yaw[deg]: "
                        << coarse_yaw * R2D << ", mag yaw[deg]: " << mag_yaw * R2D);
    }
    else if (pload->is_mag_yaw_using)
    {
        ROS_WARN("Magnetometer yaw requested, but no valid MAG samples were available in the CA window. "
                 "Using coarse alignment yaw.");
    }
    if (pload->is_initial_yaw_override)
    {
        const double aligned_yaw = cai0_atti.euler[2];
        cai0_atti.euler[2] = std::remainder(pload->initial_yaw_deg * D2R, 2.0 * M_PI);
        cai0_atti.cbn = Rotation::euler2matrix(cai0_atti.euler);
        cai0_atti.qbn = Rotation::euler2quaternion(cai0_atti.euler);
        ROS_WARN_STREAM("Initial yaw override enabled. aligned yaw[deg]: " << aligned_yaw * R2D
                        << ", configured yaw[deg]: " << cai0_atti.euler[2] * R2D);
    }
    dispVector("CA Euler: ", cai0_atti.euler * R2D);
    std::cout << "CA Duration: [ " << align_start_time << ", " << ca_end_time << "]" << std::endl;

    NavState initstate(config["initstate"]);
    {
        initstate.euler = cai0_atti.euler;
        initstate.vel = Eigen::Vector3d::Zero();
        initstate.pos = pos_mean;
        initstate.imuerror.gyrbias = Eigen::Vector3d::Zero();
        initstate.imuerror.accbias = Eigen::Vector3d::Zero();
    }

    KFOptions initoptions;
    {
        initoptions.initstate = initstate;
        initoptions.initstate_std = NavState(config["initstd"]);
        initoptions.prop_noise = ImuRw(config["prop_noise"]);
    }
    InsPvStekf15states gi_kf(initoptions);
    NavState gistate;
    uint64_t update_cnt = 0;
    double rms_norm_omega;
    std::vector<IMU> imuvec;
    Eigen::Vector2d rnre = Earth::meridianPrimeVerticalRadius(pos_mean(0));
    Eigen::Vector2d rnhreh = rnre + Eigen::Vector2d::Ones() * pos_mean(2);
    double radiusMeridian = rnhreh(0);
    double radiusLatiCircle = rnhreh(1) * cos(pos_mean(0));
    std::cout << "local radiusMeridian: " << radiusMeridian << std::endl;
    std::cout << "local radiusLatiCircle: " << radiusLatiCircle << std::endl;
    imuvec.clear();
    // 按时间裁剪到 CA 窗口结束，而不是清空当前所有积压：
    // 原实现的清除量取决于墙钟，导致每次运行的 nav 起点漂移。
    auto trim_to_ca_end = [t_end = ca_end_time](auto &buf) {
        while (!buf.empty() && buf.front().time <= t_end) {
            buf.pop();
        }
    };
    trim_to_ca_end(main_imu_buf);
    trim_to_ca_end(gnss_origin_buf);
    trim_to_ca_end(range_buf);
    trim_to_ca_end(mag_buf);
    trim_to_ca_end(baro_buf);
    bool is_updating = true;
    bool is_gnss_update = true;
    bool is_baro_using = pload->is_baro_using;
    bool is_baro_using_kf = pload->is_baro_using_kf;
    bool is_baro_update = true;
    bool is_range_using = pload->is_range_using;
    bool is_range_update = true;
    bool is_gnss_using = true;
    uint64_t skipped_gnss_pv_cnt = 0;
    uint64_t used_gnss_pv_cnt = 0;
    double sum_sq_n2 = 0;
    double sum_sq_e2 = 0;
    uint64_t predict_cnt = 0;
    uint64_t imu_step = 0;

    range_update_enabled_ = is_range_using;
    if (pload->uwb_comp_enable)
    {
        private_nh_.getParam("is_gnss_using", is_gnss_using);

        if (!pload->uwb_calib_file.empty())
        {
            std::string msg;
            if (range_calib_table_.loadCsv(pload->uwb_calib_file, pload->uwb_self_id, &msg))
            {
                ROS_INFO_STREAM("UWB calib table loaded: " << msg);
            }
            else
            {
                ROS_WARN_STREAM("UWB calib table load failed: " << msg);
            }
        }
        // s/b 模型：τ 固定 0，CSV 的 tau 列仅保留格式兼容，不参与解算。
        range_calib_table_.setTau(0.0, 0.0);

        if (pload->uwb_dynamic_init_enable && is_range_using && is_gnss_using)
        {
            dynamic_init_pending_ = true;
            dynamic_init_active_ = false;
            range_update_enabled_ = false;
            dynamic_init_start_ns_ =
                static_cast<int64_t>(ca_end_time) +
                static_cast<int64_t>(pload->uwb_dynamic_init_start_offset * 1e9);
            dynamic_init_duration_ns_ =
                static_cast<int64_t>(pload->uwb_dynamic_init_duration * 1e9);
            ROS_INFO_STREAM("UWB DYNAMIC_INIT pending: CA end " << ca_end_time
                            << " ns, offset " << pload->uwb_dynamic_init_start_offset
                            << " s, start " << dynamic_init_start_ns_
                            << " ns, duration " << pload->uwb_dynamic_init_duration << " s");
        }
        else
        {
            ROS_INFO_STREAM("UWB compensation: dynamic init disabled (enable="
                            << pload->uwb_dynamic_init_enable << ", range=" << is_range_using
                            << ", gnss=" << is_gnss_using << "); table size="
                            << range_calib_table_.size() << ", tau="
                            << range_calib_table_.tau());
        }

        // Phase 4b：一致性检查配置（硬门限 + 距离率 + 启动窗口中位数）。
        RangeConsistencyConfig ccfg;
        ccfg.enable = pload->uwb_consistency_enable;
        ccfg.rate_frames = pload->uwb_consistency_rate_frames;
        ccfg.rate_sigma = pload->uwb_consistency_rate_sigma;
        ccfg.median_window = pload->uwb_consistency_median_window;
        ccfg.median_sigma = pload->uwb_consistency_median_sigma;
        ccfg.bias_weight = pload->uwb_consistency_bias_weight;
        range_checker_.configure(ccfg);
        ROS_INFO_STREAM("UWB consistency: enabled=" << ccfg.enable
                        << ", rate_frames=" << ccfg.rate_frames
                        << ", rate_sigma=" << ccfg.rate_sigma
                        << ", median_window=" << ccfg.median_window
                        << ", median_sigma=" << ccfg.median_sigma
                        << ", bias_weight=" << ccfg.bias_weight);

        // Phase 5：在线 δb/δs（独立估计器，导航 EKF 保持 15 维）。
        RangeBiasEstimatorConfig bcfg;
        bcfg.enable_b = pload->uwb_online_bias_enable;
        bcfg.enable_s = pload->uwb_online_scale_enable;
        bcfg.q_b = pload->uwb_q_b;
        bcfg.q_s = pload->uwb_q_s;
        bcfg.sigma_b0 = pload->uwb_sigma_b0;
        bcfg.sigma_s0 = pload->uwb_sigma_s0;
        bcfg.bias_clamp = pload->uwb_bias_clamp;
        bcfg.scale_clamp = pload->uwb_scale_clamp;
        bcfg.min_dpred_std = pload->uwb_obs_min_dpred_std;
        bcfg.freeze_cov_when_unobservable = pload->uwb_bias_freeze_cov;
        bcfg.p_bb_max = pload->uwb_bias_p_bb_max;
        bcfg.p_ss_max = pload->uwb_bias_p_ss_max;
        range_bias_estimator_.configure(bcfg);
        ROS_INFO_STREAM("UWB online bias/scale: " << bcfg.enable_b << " / " << bcfg.enable_s
                        << ", q_b=" << bcfg.q_b << ", sigma_b0=" << bcfg.sigma_b0
                        << ", clamp=" << bcfg.bias_clamp
                        << ", freeze_cov=" << bcfg.freeze_cov_when_unobservable
                        << ", p_bb_max=" << bcfg.p_bb_max
                        << ", obs(min_anchors=" << pload->uwb_obs_min_anchors
                        << ", max_pos_sigma=" << pload->uwb_obs_max_pos_sigma
                        << ", min_dpred_std=" << pload->uwb_obs_min_dpred_std
                        << ", cond_max=" << pload->uwb_obs_cond_max
                        << ", geom_frames=" << pload->uwb_obs_geom_frames
                        << ", geom_max_gap=" << pload->uwb_obs_geom_max_gap << ")");
    }

    while (ros::ok())
    {
        imu1 = waitIMU_main();
        imu2 = waitIMU_main();

        if (pload->zupt_timelength > 0)
        {
            imuvec.push_back(imu1);
            imuvec.push_back(imu2);
        }

        gi_kf.insPropagation(imu1, imu2, 0.5 * (imu1.dt + imu2.dt));
        predict_cnt++;
        imu_step++;

        gistate = gi_kf.getNavState();

        if (dynamic_init_pending_ &&
            static_cast<int64_t>(gi_kf.timestamp()) >= dynamic_init_start_ns_)
        {
            dynamic_init_pending_ = false;
            dynamic_init_active_ = true;
            ROS_INFO_STREAM("UWB DYNAMIC_INIT collect start at " << gi_kf.timestamp() << " ns");
        }

        if (imu_step % (pload->imudatarate / 2 / pload->nav_pub_rate) == 0)
        {
            Eigen::Matrix3d cbn = gi_kf.getPVA().att.cbn;
            Eigen::Matrix3d cmb;
            cmb << 0, -1, 0, 1, 0, 0, 0, 0, 1;
            Eigen::Matrix3d cmn = cbn * cmb;

            NavState publishstate = gistate;
            publishstate.euler = Rotation::matrix2euler(cmn);

            if (gi_kf.timestamp() > ca_end_time)
            {
                publishNavState(gistate, gi_kf.getPositionSigmaNed());
            }
            writeNavResult(update_cnt, predict_cnt, gistate, gnss, gi_kf.getCovariance(), rms_norm_omega);
        }

        if (is_redirect_from_file && imu_step > pload->calc_timelen * pload->imudatarate / 2)
        {
            ROS_INFO_STREAM("calc stop");
            ros::shutdown();
        }

        if (!gnss_origin_buf.empty() && gnss_origin_buf.front().time < std::max(imu1.time, imu2.time))
        {
            gnss = waitGNSS_Origin();
            is_gnss_update = true;
        }
        else
        {
            is_gnss_update = false;
        }

        if (!baro_buf.empty() && baro_buf.front().time < std::max(imu1.time, imu2.time))
        {
            baro = waitBARO();
            is_baro_update = true;
        }
        else
        {
            is_baro_update = false;
        }

        if (!range_buf.empty() && range_buf.front().time < std::max(imu1.time, imu2.time))
        {
            range = waitRANGE();
            is_range_update = true;
        }
        else
        {
            is_range_update = false;
        }

        if (imu_step > pload->gnss_timelen * pload->imudatarate / 2)
        {
            is_updating = false;
        }

        private_nh_.getParam("is_gnss_using", is_gnss_using);
        private_nh_.getParam("is_range_using", is_range_using);

        ROS_INFO_STREAM_ONCE("is_gnss_using: " << is_gnss_using << ", is_updating: " << is_updating << ", is_gnss_update: " << is_gnss_update);

        if (is_gnss_using && is_updating && is_gnss_update)
        {   
            // printf("gnss time: %.1f s   ", gnss.time / 1e9);
            if (gnss.flag_utc)
            {
                gi_kf.setUtcNs(gnss.utc_time);
            }

            if (gnss.flag_pos)
            {
                if (1)
                {
                    gi_kf.posUpdate(gnss.blh, pload->gnss_pos_std);
                }
                else
                {
                    //printf("blh:%f %f %f \n",gnss.blh(0)*R2D,gnss.blh(1)*R2D,gnss.blh(2));
                    gi_kf.latiUpdate(gnss.blh(0), pload->gnss_pos_std[0]);
                    gi_kf.longiUpdate(gnss.blh(1), pload->gnss_pos_std[1]);
                    gi_kf.altiUpdate(gnss.blh(2), pload->gnss_pos_std[2]);
                }
            }
            if (gnss.flag_vel)
            {
                gi_kf.velUpdate(gnss.vel, gnss.vstd);
            }
            update_cnt++;
            used_gnss_pv_cnt++;
            predict_cnt = 0;
            sum_sq_n2 = 0;
            sum_sq_e2 = 0;
            skipped_gnss_pv_cnt = 0;
        }

        if (is_baro_update && is_baro_using)
        {
            // printf("baro time: %.1f s   ", baro.time / 1e9);
            double alti_baro = baro.pressure + pos_mean[2];

            if (is_baro_using_kf)
            {
                gi_kf.altiUpdate(alti_baro, pload->baro_std);
            }
            else
            {
                gi_kf.setAltitude(alti_baro);
            }
        }

        // 先存 GNSS/baro 更新后的状态；range 插值应读 posterior，而不是传播前的 prior。
        if (pload->uwb_comp_enable)
        {
            const int64_t t_ns = static_cast<int64_t>(gi_kf.timestamp());
            uwb_pva_history_.push(t_ns, gi_kf.getPVA());
            uwb_pva_history_.prune(t_ns, 3000000000LL);
        }

        if (is_range_update &&
            (pload->uwb_comp_enable ? (range_update_enabled_ || dynamic_init_active_)
                                    : is_range_using))
        {
            // 标定门控：uwb_calib_gate 0=off；1=prefer（有已标定链路时跳过未标定）；
            // 2=strict（未标定链路一律跳过）。几何门控与更新路径共用同一策略。
            auto anchor_has_valid_calib = [&](const auto &a) -> bool {
                const RangeCalib *c = range_calib_table_.find(pload->uwb_self_id, a.tag);
                return c && a.range >= c->d_min && a.range <= c->d_max;
            };
            bool any_calib_link = false;
            if (pload->uwb_calib_gate > 0)
            {
                for (const auto &a : range.anchors)
                {
                    if (anchor_has_valid_calib(a))
                    {
                        any_calib_link = true;
                        break;
                    }
                }
            }
            auto skip_uncalibrated_link = [&](const RangeCalib *cal) -> bool {
                if (pload->uwb_calib_gate == 2)
                {
                    return cal == nullptr && range_calib_table_.size() > 0;
                }
                if (pload->uwb_calib_gate == 1)
                {
                    return cal == nullptr && any_calib_link;
                }
                return false;
            };

            // Phase 5 可观测性门控：
            //   GNSS 正在使用且水平位置 σ 足够小；或有效锚点数 >= 3、视线几何条件数足够好，
            //   且该几何连续保持 N 帧（单帧闪开不算）。
            //   不满足时冻结 δb/δs 状态，并在估计器内冻结 P 的增长（可配置）。
            bool observable_b = false;
            bool observable_s = false;
            int geom_level = 0;
            int geom_los = 0;
            double geom_ratio = 0.0;
            {
                const Eigen::Vector3d pos_sigma_pre = gi_kf.getPositionSigmaNed();
                const double pos_sigma_h = std::sqrt(pos_sigma_pre(0) * pos_sigma_pre(0) +
                                                     pos_sigma_pre(1) * pos_sigma_pre(1));
                const bool gnss_ok = is_gnss_using && is_updating &&
                                     pos_sigma_h < pload->uwb_obs_max_pos_sigma;
                bool geom_raw = false;
                if (!gnss_ok)
                {
                    int n_valid = 0;
                    Eigen::MatrixXd U(3, static_cast<int>(range.anchors.size()));
                    const PVA pva_now = gi_kf.getPVA();
                    for (const auto &a : range.anchors)
                    {
                        const RangeCalib *cal = range_calib_table_.find(pload->uwb_self_id, a.tag);
                        const double dmin = cal ? cal->d_min : pload->uwb_range_min;
                        const double dmax = cal ? cal->d_max : pload->uwb_range_max;
                        if (a.range < dmin || a.range > dmax)
                        {
                            continue;
                        }
                        if (skip_uncalibrated_link(cal))
                        {
                            continue;
                        }
                        RangeModelResult m;
                        if (!RangeMeasurementModel::predict(
                                pva_now, RangeMeasurementModel::normalizeAnchorBlh(a.position),
                                pload->uwb_lever_arm, m))
                        {
                            continue;
                        }
                        U.col(n_valid++) = m.u_ned;
                    }
                    if (n_valid >= pload->uwb_obs_min_anchors && n_valid >= 3)
                    {
                        U.conservativeResize(3, n_valid);
                        Eigen::JacobiSVD<Eigen::MatrixXd> svd(
                            U, Eigen::ComputeThinU | Eigen::ComputeThinV);
                        const auto &sv = svd.singularValues();
                        geom_raw = sv.size() >= 3 && sv(2) > 1e-6 &&
                                   sv(0) / sv(2) < pload->uwb_obs_cond_max;
                    }
                }

                // 连续帧门控：geom_raw 必须连续保持 N 帧；帧间隔过大也清零。
                bool geom_ok = false;
                const int64_t t_range_ns = (range.time_ns > 0)
                                               ? static_cast<int64_t>(range.time_ns)
                                               : static_cast<int64_t>(gi_kf.timestamp());
                const int64_t gap_ns = static_cast<int64_t>(
                    std::max(0.0, pload->uwb_obs_geom_max_gap) * 1e9);
                if (!gnss_ok)
                {
                    if (obs_prev_gnss_ok_)
                    {
                        obs_geom_streak_ = 0;
                        obs_geom_last_ns_ = 0;
                    }
                    if (geom_raw)
                    {
                        if (obs_geom_last_ns_ > 0 &&
                            (t_range_ns <= obs_geom_last_ns_ ||
                             (gap_ns > 0 && t_range_ns - obs_geom_last_ns_ > gap_ns)))
                        {
                            obs_geom_streak_ = 0;
                        }
                        obs_geom_streak_ = std::min(obs_geom_streak_ + 1, 1000000);
                        obs_geom_last_ns_ = t_range_ns;
                    }
                    else
                    {
                        obs_geom_streak_ = 0;
                        obs_geom_last_ns_ = 0;
                    }
                    const int need_frames = std::max(1, pload->uwb_obs_geom_frames);
                    geom_ok = obs_geom_streak_ >= need_frames;
                }
                else
                {
                    // GNSS 可用时不需要几何分支；GNSS 丢失后从 0 重新计数。
                    obs_geom_streak_ = 0;
                    obs_geom_last_ns_ = 0;
                }
                obs_prev_gnss_ok_ = gnss_ok;

                observable_b = gnss_ok || geom_ok;
                observable_s = observable_b && pload->uwb_online_scale_enable;
            }

            // 弱几何检测：J = Σ u_i u_iᵀ，特征值 λ_min/λ_max 过小或有效 LOS<=1
            // 时进入弱几何模式。弱几何下放大 UWB 的 R、关闭自适应放宽门限、
            // 屏蔽测距对 IMU 零偏的更新，并暂停在线 b/s 更新。
            const bool dp_proj_requested = (pload->uwb_geom_dp_alpha_mode == "projection");
            // Position update mode: 0=initial/disabled fallback,
            // 1=conservative/projected, 2=normal.  Candidate mode 0
            // intentionally falls back to mode 1 to avoid inertial drift
            // during weak LOS periods.
            // This is deliberately separate from bias/scale observability.
            int position_mode = 2;
            Eigen::Matrix3d geom_dp_proj = Eigen::Matrix3d::Identity();
            Eigen::Matrix3d position_Jwin = Eigen::Matrix3d::Zero();
            int geom_dp_keep_mask = 7;
            double geom_dp_eig_ratios[3] = {1.0, 1.0, 1.0};
            Eigen::Vector3d geom_pdp1 = Eigen::Vector3d::Zero();
            Eigen::Vector3d geom_pdp4 = Eigen::Vector3d::Zero();
            double geom_pdp1_frac = 0.0;
            double geom_pdp4_frac = 0.0;
            if (pload->uwb_geom_weak_enable || dp_proj_requested)
            {
                Eigen::Matrix3d J = Eigen::Matrix3d::Zero();
                std::vector<Eigen::Vector3d> los;
                const PVA pva_geom = gi_kf.getPVA();
                for (const auto &a : range.anchors)
                {
                    const RangeCalib *cal = range_calib_table_.find(pload->uwb_self_id, a.tag);
                    const double dmin = cal ? cal->d_min : pload->uwb_range_min;
                    const double dmax = cal ? cal->d_max : pload->uwb_range_max;
                    if (a.range < dmin || a.range > dmax) continue;
                    if (skip_uncalibrated_link(cal)) continue;
                    RangeModelResult m;
                    if (!RangeMeasurementModel::predict(
                            pva_geom, RangeMeasurementModel::normalizeAnchorBlh(a.position),
                            pload->uwb_lever_arm, m)) continue;
                    J += m.u_ned * m.u_ned.transpose();
                    los.push_back(m.u_ned);
                }
                const int n_los = static_cast<int>(los.size());
                geom_los = n_los;
                if (n_los == 1)
                {
                    geom_ratio = 0.0;
                    geom_level = 2;  // L2：单锚点，严重不足
                }
                else if (n_los == 2)
                {
                    const double dot = std::fabs(los[0].dot(los[1]));
                    geom_ratio = (1.0 - dot) / (1.0 + dot + 1e-12);
                    // L1：两条 LOS 接近同向（夹角小于约 18°）
                    geom_level = (dot > pload->uwb_geom_weak_dot_threshold) ? 1 : 0;
                }
                else if (n_los >= 3)
                {
                    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(J);
                    const Eigen::Vector3d ev = es.eigenvalues();
                    geom_ratio = (ev(2) > 1e-12) ? ev(0) / ev(2) : 0.0;
                    geom_level = (geom_ratio < pload->uwb_geom_weak_eig_ratio) ? 1 : 0;
                }
                if (dp_proj_requested)
                {
                    // 滑动窗口 LOS 统计：当前帧 + 过去 window 秒的 LOS，
                    // 避免单帧锚点增减导致特征子空间跳变。
                    const int64_t t_now_ns = (range.time_ns > 0)
                        ? static_cast<int64_t>(range.time_ns)
                        : static_cast<int64_t>(gi_kf.timestamp());
                    const int64_t win_ns = static_cast<int64_t>(
                        std::max(0.0, pload->uwb_geom_dp_proj_window) * 1e9);
                    if (win_ns <= 0)
                    {
                        dp_los_window_.clear();
                    }
                    if (!dp_los_window_.empty())
                    {
                        if (win_ns > 0)
                        {
                            while (!dp_los_window_.empty() &&
                                   t_now_ns > dp_los_window_.front().t_ns &&
                                   t_now_ns - dp_los_window_.front().t_ns > win_ns)
                            {
                                dp_los_window_.pop_front();
                            }
                        }
                    }
                    if (!los.empty())
                    {
                        DpLosSnapshot snap;
                        snap.t_ns = t_now_ns;
                        snap.los = los;
                        dp_los_window_.push_back(std::move(snap));
                        while (dp_los_window_.size() > 200)
                        {
                            dp_los_window_.pop_front();
                        }
                    }
                    Eigen::Matrix3d Jw = Eigen::Matrix3d::Zero();
                    for (const auto &snap : dp_los_window_)
                    {
                        for (const auto &u : snap.los)
                        {
                            Jw += u * u.transpose();
                        }
                    }
                    if (dp_los_window_.empty())
                    {
                        Jw = J;
                    }
                    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es_w(Jw);
                    const Eigen::Vector3d evw = es_w.eigenvalues();
                    const Eigen::Matrix3d Vw = es_w.eigenvectors();
                    const double lmax = (evw.size() > 2) ? evw(2) : 0.0;
                    if (lmax > 1e-12)
                    {
                        const double tau_lo = std::max(
                            0.0, std::min(1.0, pload->uwb_geom_dp_proj_hyst_lo));
                        const double tau_hi = std::max(
                            tau_lo, std::min(1.0, pload->uwb_geom_dp_proj_hyst_hi));
                        bool keep[3] = {false, false, false};
                        for (int k = 0; k < 3; ++k)
                        {
                            const int src = 2 - k;
                            const double ratio = evw(src) / lmax;
                            geom_dp_eig_ratios[k] = ratio;
                            if (!dp_proj_initialized_)
                            {
                                keep[k] = (ratio >= tau_hi);
                            }
                            else if (dp_proj_keep_[k])
                            {
                                keep[k] = (ratio >= tau_lo);
                            }
                            else
                            {
                                keep[k] = (ratio > tau_hi);
                            }
                        }
                        keep[0] = true;  // λ_max 方向始终保留
                        geom_dp_proj.setZero();
                        geom_dp_keep_mask = 0;
                        for (int k = 0; k < 3; ++k)
                        {
                            const int src = 2 - k;
                            if (keep[k])
                            {
                                geom_dp_proj += Vw.col(src) * Vw.col(src).transpose();
                                geom_dp_keep_mask |= (1 << k);
                            }
                            dp_proj_keep_[k] = keep[k];
                        }
                        dp_proj_initialized_ = true;

                        const RangeCalib *cal1 =
                            range_calib_table_.find(pload->uwb_self_id, 1);
                        const RangeCalib *cal4 =
                            range_calib_table_.find(pload->uwb_self_id, 4);
                        if (cal1 != nullptr)
                        {
                            const Eigen::Vector3d dp1(cal1->dp_n, cal1->dp_e, cal1->dp_d);
                            geom_pdp1 = geom_dp_proj * dp1;
                            geom_pdp1_frac = (dp1.norm() > 1e-9)
                                ? geom_pdp1.norm() / dp1.norm() : 0.0;
                        }
                        if (cal4 != nullptr)
                        {
                            const Eigen::Vector3d dp4(cal4->dp_n, cal4->dp_e, cal4->dp_d);
                            geom_pdp4 = geom_dp_proj * dp4;
                            geom_pdp4_frac = (dp4.norm() > 1e-9)
                                ? geom_pdp4.norm() / dp4.norm() : 0.0;
                        }
                    }
                }
            }
            // Range messages often contain one link per message. Use a short
            // LOS window to collect unique links, but always keep the newest
            // LOS for each anchor. This window also defines the weak-geometry
            // level used by sigma/observability protection below.
            if (pload->uwb_position_degradation_enable) {
                const int64_t t_now_ns = range.time_ns > 0
                    ? static_cast<int64_t>(range.time_ns)
                    : static_cast<int64_t>(gi_kf.timestamp());
                const int64_t win_ns = static_cast<int64_t>(
                    std::max(0.0, pload->uwb_position_los_window_sec) * 1e9);
                if (win_ns <= 0) {
                    position_los_window_.clear();
                } else {
                    while (!position_los_window_.empty() &&
                           t_now_ns > position_los_window_.front().t_ns &&
                           t_now_ns - position_los_window_.front().t_ns > win_ns) {
                        position_los_window_.pop_front();
                    }
                }
                for (const auto &a : range.anchors) {
                    const RangeCalib *cal = range_calib_table_.find(pload->uwb_self_id, a.tag);
                    const double dmin = cal ? cal->d_min : pload->uwb_range_min;
                    const double dmax = cal ? cal->d_max : pload->uwb_range_max;
                    if (a.range < dmin || a.range > dmax || skip_uncalibrated_link(cal)) continue;
                    RangeModelResult m;
                    if (RangeMeasurementModel::predict(
                            gi_kf.getPVA(), RangeMeasurementModel::normalizeAnchorBlh(a.position),
                            pload->uwb_lever_arm, m)) {
                        position_los_window_.push_back({t_now_ns, a.tag, m.u_ned});
                    }
                }
                if (win_ns > 0) {
                    while (!position_los_window_.empty() &&
                           t_now_ns > position_los_window_.front().t_ns &&
                           t_now_ns - position_los_window_.front().t_ns > win_ns) {
                        position_los_window_.pop_front();
                    }
                }
                std::vector<std::pair<int, Eigen::Vector3d>> latest;
                for (const auto &entry : position_los_window_) {
                    bool found = false;
                    for (auto &old : latest) {
                        if (old.first == entry.anchor_id) {
                            old.second = entry.los;  // keep newest sample
                            found = true;
                            break;
                        }
                    }
                    if (!found) latest.emplace_back(entry.anchor_id, entry.los);
                }
                geom_los = static_cast<int>(latest.size());
                position_Jwin.setZero();
                for (const auto &entry : latest) {
                    position_Jwin += entry.second * entry.second.transpose();
                }
                geom_ratio = 0.0;
                geom_level = 0;
                if (geom_los == 1) {
                    geom_level = 2;  // single LOS
                } else if (geom_los == 2) {
                    const double dot = std::fabs(latest[0].second.dot(latest[1].second));
                    geom_ratio = (1.0 - dot) / (1.0 + dot + 1e-12);
                    geom_level = (dot > pload->uwb_geom_weak_dot_threshold) ? 1 : 0;
                } else if (geom_los >= 3) {
                    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> ew(position_Jwin);
                    const Eigen::Vector3d ev = ew.eigenvalues();
                    geom_ratio = ev(2) > 1e-12 ? ev(0) / ev(2) : 0.0;
                    geom_level = (geom_ratio < pload->uwb_geom_weak_eig_ratio) ? 1 : 0;
                }
            }
            if (geom_level > 0) {
                observable_b = false;
                observable_s = false;
            }
            // A single accepted LOS cannot constrain a 2-D horizontal position.
            // With two non-collinear LOS, retain only the observed subspace and
            // use a larger range sigma. Three or more well-conditioned LOS use
            // the normal update. The mode is based on links passing the same
            // range/calibration screening as the update path.
            if (!pload->uwb_position_degradation_enable) {
                position_mode = 2;
            } else {
                int candidate_mode = 2;
                if (geom_los < 2) {
                    candidate_mode = 0;
                } else if (geom_los == 2) {
                    candidate_mode = (geom_ratio > 0.0) ? 1 : 0;
                } else if (geom_ratio < pload->uwb_geom_weak_eig_ratio) {
                    candidate_mode = (geom_ratio > 1.0 / pload->uwb_obs_cond_max) ? 1 : 0;
                }
                const int64_t t_mode_ns = range.time_ns > 0
                    ? static_cast<int64_t>(range.time_ns)
                    : static_cast<int64_t>(gi_kf.timestamp());
                const int64_t enter_ns = static_cast<int64_t>(
                    std::max(0.0, pload->uwb_position_enter_normal_sec) * 1e9);
                const int64_t exit_ns = static_cast<int64_t>(
                    std::max(0.0, pload->uwb_position_exit_normal_sec) * 1e9);
                if (candidate_mode == 0) {
                    // Keep a weak projected update during short link losses.
                    // Full disabling caused inertial drift in the long replay.
                    position_good_start_ns_ = 0;
                    if (position_mode_state_ == 2) {
                        if (position_bad_start_ns_ == 0) position_bad_start_ns_ = t_mode_ns;
                        if (exit_ns == 0 || t_mode_ns - position_bad_start_ns_ >= exit_ns) {
                            position_mode_state_ = 1;
                            position_bad_start_ns_ = 0;
                        }
                    } else {
                        position_bad_start_ns_ = 0;
                        position_mode_state_ = 1;
                    }
                } else if (candidate_mode == 1) {
                    position_good_start_ns_ = 0;
                    if (position_mode_state_ == 2) {
                        if (position_bad_start_ns_ == 0) position_bad_start_ns_ = t_mode_ns;
                        if (exit_ns == 0 || t_mode_ns - position_bad_start_ns_ >= exit_ns) {
                            position_mode_state_ = 1;
                            position_bad_start_ns_ = 0;
                        }
                    } else {
                        position_bad_start_ns_ = 0;
                        position_mode_state_ = 1;
                    }
                } else {
                    position_bad_start_ns_ = 0;
                    if (position_mode_state_ == 2) {
                        position_good_start_ns_ = 0;
                        position_mode_state_ = 2;
                    } else {
                        if (position_good_start_ns_ == 0) position_good_start_ns_ = t_mode_ns;
                        if (enter_ns == 0 || t_mode_ns - position_good_start_ns_ >= enter_ns) {
                            position_mode_state_ = 2;
                            position_good_start_ns_ = 0;
                        } else if (position_mode_state_ == 0) {
                            position_mode_state_ = 1;
                        }
                    }
                }
                position_mode = position_mode_state_;
            }
            if (position_mode == 1 && !dp_proj_requested) {
                // Build the observed LOS projector for the conservative mode
                // from the same windowed LOS statistics used for mode decision.
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> esp(position_Jwin);
                const Eigen::Vector3d evp = esp.eigenvalues();
                const double lpmax = evp(2);
                if (lpmax > 1e-12) {
                    geom_dp_proj.setZero();
                    geom_dp_keep_mask = 0;
                    for (int k = 0; k < 3; ++k) {
                        if (evp(k) >= 0.1 * lpmax) {
                            geom_dp_proj += esp.eigenvectors().col(k) * esp.eigenvectors().col(k).transpose();
                            geom_dp_keep_mask |= (1 << (2 - k));
                        }
                    }
                }
            }
            if (position_mode == 0) {
                ROS_WARN_STREAM_THROTTLE(2.0, "UWB position update disabled: valid_los="
                                         << geom_los << " ratio=" << geom_ratio);
            }
            const bool geom_weak = geom_level > 0;
            double geom_sigma_scale = 1.0;
            bool geom_zero_bias = false;
            double geom_dp_weight = 1.0;
            if (geom_level == 1)
            {
                geom_sigma_scale = pload->uwb_geom_weak_sigma_scale_l1;
                geom_zero_bias = pload->uwb_geom_weak_zero_bias_l1;
            }
            else if (geom_level == 2)
            {
                geom_sigma_scale = pload->uwb_geom_weak_sigma_scale_l2;
                geom_zero_bias = pload->uwb_geom_weak_zero_bias_l2;
            }
            if (dp_proj_requested || position_mode == 1)
            {
                // 投影模式：修正方向由 P_obs 决定，不再使用标量权重。
                geom_dp_weight = 1.0;
            }
            else if (pload->uwb_geom_dp_alpha_mode == "continuous")
            {
                if (geom_los <= 1)
                {
                    geom_dp_weight = pload->uwb_geom_dp_alpha_min;
                }
                else
                {
                    const double lo = pload->uwb_geom_dp_alpha_ratio_lo;
                    const double hi = std::max(lo + 1e-9, pload->uwb_geom_dp_alpha_ratio_hi);
                    const double t = std::max(0.0, std::min(1.0, (geom_ratio - lo) / (hi - lo)));
                    geom_dp_weight = pload->uwb_geom_dp_alpha_min +
                                     (1.0 - pload->uwb_geom_dp_alpha_min) * t;
                }
            }
            else if (geom_level == 1)
            {
                geom_dp_weight = pload->uwb_geom_weak_dp_weight_l1;
            }
            else if (geom_level == 2)
            {
                geom_dp_weight = pload->uwb_geom_weak_dp_weight_l2;
            }
            geom_dp_weight = std::max(0.0, std::min(1.0, geom_dp_weight));
            if (position_mode == 1)
                geom_sigma_scale = std::max(geom_sigma_scale, 2.0);
            if (geom_weak)
            {
                ROS_INFO_STREAM_THROTTLE(1.0, "UWB weak geometry: level=" << geom_level
                                        << " sigma_scale=" << geom_sigma_scale
                                        << " zero_bias=" << geom_zero_bias
                                        << " ratio=" << geom_ratio
                                        << " dp_weight=" << geom_dp_weight
                                        << " proj_keep=" << geom_dp_keep_mask
                                        << " eig_ratios=" << geom_dp_eig_ratios[0]
                                        << "," << geom_dp_eig_ratios[1]
                                        << "," << geom_dp_eig_ratios[2]
                                        << " pdp1=" << geom_pdp1.transpose()
                                        << " pdp4=" << geom_pdp4.transpose()
                                        << " pdp1_f=" << geom_pdp1_frac
                                        << " pdp4_f=" << geom_pdp4_frac);
            }
            else if (dp_proj_requested && geom_dp_keep_mask != 7)
            {
                ROS_INFO_STREAM_THROTTLE(1.0, "UWB dp projection: keep=" << geom_dp_keep_mask
                                        << " eig_ratios=" << geom_dp_eig_ratios[0]
                                        << "," << geom_dp_eig_ratios[1]
                                        << "," << geom_dp_eig_ratios[2]
                                        << " pdp1_f=" << geom_pdp1_frac
                                        << " pdp4_f=" << geom_pdp4_frac);
            }
            const double range_sigma_use = (position_mode == 0)
                ? 1.0e6 : pload->uwb_range_sigma * geom_sigma_scale;
            if (pload->uwb_batch_update && pload->uwb_comp_enable && !dynamic_init_active_)
            {
                struct BatchCtx {
                    int anchor_id = -1;
                    int64_t t_range_ns = 0;
                    double range_raw = 0.0;
                    double d_corr = 0.0;
                    double b_used = 0.0;
                    double s_used = 1.0;
                    double tau = 0.0;
                    double v_r = 0.0;
                    double elev = 0.0;
                    double k_i = 0.0;
                    double d_pred = 0.0;
                    double residual = 0.0;
                    double pos_var_los = 0.0;
                    double consistency_weight = 1.0;
                    int consistency_reason = 0;
                    bool consistency_pass = true;
                    bool recovery_mode = false;
                    bool have_model = false;
                    RangeBatchItem item;
                };

                std::vector<BatchCtx> ctxs;
                ctxs.reserve(range.anchors.size());

                for (auto &anchor : range.anchors)
                {
                    if (anchor.range < 1.0)
                    {
                        continue;
                    }
                    const RangeCalib *cal = range_calib_table_.find(pload->uwb_self_id, anchor.tag);
                    const double cal_dmin = cal ? cal->d_min : pload->uwb_range_min;
                    const double cal_dmax = cal ? cal->d_max : pload->uwb_range_max;
                    if (anchor.range < cal_dmin || anchor.range > cal_dmax)
                    {
                        continue;
                    }
                    if (skip_uncalibrated_link(cal))
                    {
                        continue;
                    }

                    const int64_t t_range_ns = static_cast<int64_t>(
                        anchor.time_ns > 0 ? anchor.time_ns : range.time_ns);

                    PVA pva_use = gi_kf.getPVA();
                    if (pload->uwb_time_align_enable && t_range_ns > 0)
                    {
                        PVA pva_interp;
                        if (uwb_pva_history_.interp(t_range_ns, pva_interp))
                        {
                            pva_use = pva_interp;
                        }
                    }

                    const Eigen::Vector3d anchor_rad =
                        RangeMeasurementModel::normalizeAnchorBlh(anchor.position);
                    const Eigen::Vector3d anchor_ecef = Earth::blh2ecef(anchor_rad);
                    uwb_anchor_vel_.add(anchor.tag, t_range_ns, anchor_ecef);
                    Eigen::Vector3d v_anchor = Eigen::Vector3d::Zero();
                    if (!uwb_anchor_vel_.velocity(anchor.tag, t_range_ns, v_anchor))
                    {
                        v_anchor.setZero();
                    }

                    RangeModelResult model_r;
                    const bool have_model_r = RangeMeasurementModel::predict(
                        pva_use, anchor_rad, pload->uwb_lever_arm, model_r);
                    double v_r = 0.0;
                    double elev = 0.0;
                    if (have_model_r)
                    {
                        const Eigen::Vector3d v_tag_ecef = Earth::cne(pva_use.pos) * pva_use.vel;
                        v_r = model_r.u_ecef.dot(v_tag_ecef - v_anchor);
                        elev = model_r.elev;
                    }

                    if (!range_update_enabled_ || !have_model_r)
                    {
                        continue;
                    }

                    const double b_init = cal ? cal->b_init : 0.0;
                    const double s_cal = (cal && cal->s_cal > 1e-6) ? cal->s_cal : 1.0;
                    const double k_i = cal ? cal->k_cal : 0.0;
                    // s/b 模型：τ 固定 0，不再估计延时。
                    const double tau = 0.0;
                    const bool online = pload->uwb_online_bias_enable ||
                                        pload->uwb_online_scale_enable;
                    range_bias_estimator_.ensureLink(anchor.tag, b_init, s_cal, t_range_ns);

                    double b_used = b_init;
                    double s_used = s_cal;
                    double d_corr = 0.0;
                    if (online)
                    {
                        const RangeBiasState *bst = range_bias_estimator_.find(anchor.tag);
                        if (bst != nullptr)
                        {
                            b_used = bst->bTotal();
                            s_used = (bst->sTotal() > 1e-6) ? bst->sTotal() : 1.0;
                        }
                        d_corr = range_bias_estimator_.correctedRange(
                            anchor.tag, anchor.range, tau, v_r, elev, k_i);
                    }
                    else
                    {
                        d_corr = (anchor.range - b_init - tau * v_r - k_i * elev) / s_cal;
                    }
                    // 几何相关零偏：range ≈ s*d + b + u_ned·dp。
                    // u_ned 用滤波器自己的 PVA 计算，与 d_pred 的几何保持一致。
                    if (cal && have_model_r)
                    {
                        const Eigen::Vector3d dp_ned(cal->dp_n, cal->dp_e, cal->dp_d);
                        const double s_dp = (s_used > 1e-6) ? s_used : 1.0;
                        if (dp_proj_requested || position_mode == 1)
                        {
                            d_corr -= model_r.u_ned.dot(geom_dp_proj * dp_ned) / s_dp;
                        }
                        else
                        {
                            d_corr -= geom_dp_weight * model_r.u_ned.dot(dp_ned) / s_dp;
                        }
                    }

                    RangeModelResult model_cur;
                    const bool have_model_cur = RangeMeasurementModel::predict(
                        gi_kf.getPVA(), anchor_rad, pload->uwb_lever_arm, model_cur);
                    double pos_var_los = 0.0;
                    if (have_model_cur)
                    {
                        const Eigen::Matrix3d P_ned = gi_kf.getPositionCovarianceNed();
                        pos_var_los = model_cur.u_ned.transpose() * P_ned * model_cur.u_ned;
                    }

                    RangeGateRecoveryState &grs = gate_recovery_[anchor.tag];
                    const bool recovery_mode = (grs.recovery_left > 0);

                    BatchCtx c;
                    c.anchor_id = anchor.tag;
                    c.t_range_ns = t_range_ns;
                    c.range_raw = anchor.range;
                    c.d_corr = d_corr;
                    c.b_used = b_used;
                    c.s_used = s_used;
                    c.tau = tau;
                    c.v_r = v_r;
                    c.elev = elev;
                    c.k_i = k_i;
                    c.d_pred = have_model_cur ? model_cur.d_pred : model_r.d_pred;
                    c.pos_var_los = pos_var_los;
                    c.have_model = have_model_cur;
                    c.recovery_mode = recovery_mode;

                    if (pload->uwb_consistency_enable && !recovery_mode)
                    {
                        if (!have_model_cur)
                        {
                            continue;
                        }
                        const RangeConsistencyResult cr = range_checker_.check(
                            anchor.tag, t_range_ns, d_corr, model_cur.d_pred,
                            pload->uwb_range_sigma, pload->uwb_range_gate);
                        c.consistency_weight = cr.weight;
                        c.consistency_reason = cr.reason;
                        c.consistency_pass = cr.accept;
                        c.residual = cr.residual;
                        c.d_pred = model_cur.d_pred;
                    }
                    else if (recovery_mode)
                    {
                        c.consistency_weight = pload->uwb_gate_recovery_weight;
                        c.consistency_reason = 4;
                    }

                    c.item.anchor_id = anchor.tag;
                    c.item.range_corr = d_corr;
                    c.item.anchor_blh = anchor.position;
                    c.item.sigma = range_sigma_use;
                    c.item.pre_weight = c.consistency_weight;
                    c.item.gate = recovery_mode ? pload->uwb_gate_recovery_gate
                                                : pload->uwb_range_gate;
                    if (position_mode == 0 && !recovery_mode)
                    {
                        c.item.gate = 0.0;
                    }
                    c.item.use_igg = pload->uwb_igg_enable;
                    c.item.igg_k0 = pload->uwb_igg_k0;
                    c.item.igg_k1 = pload->uwb_igg_k1;
                    c.item.gate_used = c.item.gate;
                    ctxs.push_back(c);
                }

                std::vector<RangeBatchItem> items;
                std::vector<int> item_ctx;
                for (int i = 0; i < static_cast<int>(ctxs.size()); ++i)
                {
                    if (ctxs[i].consistency_pass)
                    {
                        items.push_back(ctxs[i].item);
                        item_ctx.push_back(i);
                    }
                }

                RangeBatchOptions bopt;
                bopt.lever_arm_body = pload->uwb_lever_arm;
                bopt.decouple_attitude = pload->uwb_decouple_attitude;
                bopt.use_adaptive_gate = pload->uwb_gate_adaptive;
                bopt.zero_bias = geom_zero_bias;
                bopt.gate_nsigma = pload->uwb_gate_nsigma;
                bopt.gate_max = pload->uwb_gate_max;
                bopt.corr_rho = pload->uwb_range_corr_rho;
                // 可观测子空间投影实验已移除：弱几何下事后投影不稳定。
                // 当前批量测距始终走标准 KF 更新。
                bopt.project_observable = false;

                gi_kf.rangeBatchUpdateCompensated(items, bopt);

                for (size_t k = 0; k < items.size(); ++k)
                {
                    ctxs[item_ctx[k]].item = items[k];
                }

                for (auto &c : ctxs)
                {
                    RangeBatchItem &it = c.item;
                    const bool accepted = c.consistency_pass && it.accepted;
                    const int reason = c.consistency_pass ? it.reject_reason
                                                          : 10 + c.consistency_reason;

                    RangeGateRecoveryState &grs = gate_recovery_[c.anchor_id];
                    if (pload->uwb_gate_recovery_enable)
                    {
                        const bool rejected_by_gate = !accepted &&
                            (reason == 1 || reason == 11);
                        if (rejected_by_gate)
                        {
                            grs.reject_streak++;
                            grs.recent_res.push_back(c.consistency_pass ? it.residual : c.residual);
                            while (grs.recent_res.size() > 5)
                            {
                                grs.recent_res.pop_front();
                            }
                        }
                        else if (accepted)
                        {
                            grs.reject_streak = 0;
                            grs.recent_res.clear();
                        }

                        if (c.recovery_mode)
                        {
                            if (grs.recovery_left > 0)
                            {
                                grs.recovery_left--;
                            }
                        }
                        else if (grs.reject_streak >= pload->uwb_gate_recovery_frames &&
                                 grs.recent_res.size() >= 3)
                        {
                            bool same_sign = true;
                            const double s0 = (grs.recent_res.front() >= 0.0) ? 1.0 : -1.0;
                            for (double r : grs.recent_res)
                            {
                                if ((r >= 0.0 ? 1.0 : -1.0) != s0)
                                {
                                    same_sign = false;
                                    break;
                                }
                            }
                            std::vector<double> tmp(grs.recent_res.begin(), grs.recent_res.end());
                            std::sort(tmp.begin(), tmp.end());
                            const double med = tmp[tmp.size() / 2];
                            if (same_sign && std::fabs(med) < pload->uwb_gate_recovery_gate)
                            {
                                grs.recovery_left = pload->uwb_gate_recovery_duration;
                                grs.reject_streak = 0;
                                grs.recent_res.clear();
                            }
                        }
                    }

                    const bool online = pload->uwb_online_bias_enable ||
                                        pload->uwb_online_scale_enable;
                    if (online && accepted && c.have_model)
                    {
                        range_bias_estimator_.update(c.anchor_id, c.t_range_ns,
                                                     c.d_pred, c.range_raw, c.tau, c.v_r,
                                                     c.elev, c.k_i, pload->uwb_range_sigma,
                                                     c.pos_var_los, observable_b, observable_s);
                    }

                    if (filtered_range_pub_) {
                        std_msgs::Float64MultiArray fm;
                        const double w = std::max(0.05, std::min(1.0, it.pre_weight));
                        const double sigma_pub = it.sigma / std::sqrt(w);
                        fm.data = {static_cast<double>(c.t_range_ns) * 1e-9,
                                   static_cast<double>(c.anchor_id),
                                   c.item.anchor_blh(0), c.item.anchor_blh(1),
                                   c.item.anchor_blh(2),
                                   c.d_corr, sigma_pub,
                                   accepted ? 1.0 : 0.0,
                                   static_cast<double>(position_mode),
                                   c.consistency_pass ? it.residual : c.residual};
                        Eigen::Vector3d dp_eff = Eigen::Vector3d::Zero();
                        const RangeCalib *cal_p = range_calib_table_.find(
                            pload->uwb_self_id, c.anchor_id);
                        if (cal_p) {
                            const Eigen::Vector3d dp_ned(
                                cal_p->dp_n, cal_p->dp_e, cal_p->dp_d);
                            const double s_dp = (c.s_used > 1e-6) ? c.s_used : 1.0;
                            if (dp_proj_requested || position_mode == 1)
                                dp_eff = (geom_dp_proj * dp_ned) / s_dp;
                            else
                                dp_eff = (geom_dp_weight * dp_ned) / s_dp;
                        }
                        fm.data.push_back(dp_eff(0));
                        fm.data.push_back(dp_eff(1));
                        fm.data.push_back(dp_eff(2));
                        filtered_range_pub_.publish(fm);
                    }

                    if (uwb_logger_ready_)
                    {
                        const Eigen::Vector3d pos_sigma = gi_kf.getPositionSigmaNed();
                        std::vector<double> row;
                        row.reserve(22);
                        row.push_back(static_cast<double>(c.t_range_ns));
                        row.push_back(static_cast<double>(pload->uwb_self_id));
                        row.push_back(static_cast<double>(c.anchor_id));
                        row.push_back(c.range_raw);
                        row.push_back(c.d_pred);
                        row.push_back(c.d_corr);
                        row.push_back(c.b_used);
                        row.push_back(c.s_used);
                        row.push_back(c.tau);
                        row.push_back(c.v_r);
                        row.push_back(c.elev);
                        row.push_back(c.consistency_pass ? it.residual : c.residual);
                        row.push_back(it.gate_used);
                        row.push_back(it.gamma);
                        row.push_back(accepted ? 1.0 : 0.0);
                        row.push_back(static_cast<double>(reason));
                        row.push_back(std::sqrt(pos_sigma(0) * pos_sigma(0) +
                                                 pos_sigma(1) * pos_sigma(1)));
                        row.push_back(c.consistency_weight);
                        row.push_back(static_cast<double>(c.consistency_reason));
                        row.push_back(static_cast<double>(geom_los));
                        row.push_back(static_cast<double>(position_mode));
                        row.push_back(geom_ratio);
                        uwb_logger_.logRange(row);

                        if (online)
                        {
                            const RangeBiasState *bst = range_bias_estimator_.find(c.anchor_id);
                            if (bst != nullptr)
                            {
                                std::vector<double> brow;
                                brow.reserve(12);
                                brow.push_back(static_cast<double>(c.t_range_ns));
                                brow.push_back(static_cast<double>(c.anchor_id));
                                brow.push_back(bst->b_init);
                                brow.push_back(bst->delta_b);
                                brow.push_back(bst->bTotal());
                                brow.push_back(bst->s_cal);
                                brow.push_back(bst->delta_s);
                                brow.push_back(bst->sTotal());
                                brow.push_back(bst->p_bb);
                                brow.push_back(bst->p_ss);
                                brow.push_back(observable_b ? 1.0 : 0.0);
                                brow.push_back(observable_s ? 1.0 : 0.0);
                                uwb_logger_.logBias(brow);
                            }
                        }
                    }
                }
            }
            else
            {
            for (auto &anchor : range.anchors)
            {
                // printf("range_data: %d, %f,%f,%f, %f\n", anchor.tag, anchor.range, anchor.position(0), anchor.position(1), anchor.position(2));
                if (anchor.range < 1)
                {
                    continue;
                }

                if (!pload->uwb_comp_enable)
                {
                    // 旧路径：保持 Phase 0/1 行为完全不变。
                    gi_kf.rangeUpdate(anchor.range, anchor.position, pload->range_std);
                    continue;
                }

                const RangeCalib *cal = range_calib_table_.find(pload->uwb_self_id, anchor.tag);
                const double cal_dmin = cal ? cal->d_min : pload->uwb_range_min;
                const double cal_dmax = cal ? cal->d_max : pload->uwb_range_max;
                if (anchor.range < cal_dmin || anchor.range > cal_dmax)
                {
                    continue;
                }
                // 动态初始化期间仍收集所有链路样本，不在这里跳过；初始化结束后
                // 才按 uwb_calib_gate 决定是否使用未标定链路。
                if (!dynamic_init_active_ && skip_uncalibrated_link(cal))
                {
                    continue;
                }

                const int64_t t_range_ns = static_cast<int64_t>(
                    anchor.time_ns > 0 ? anchor.time_ns : range.time_ns);

                // ① 时间对齐：用 range 时刻的 PVA 计算 v_r/elev；
                //    滤波器更新仍在当前 IMU 历元，由 tau*v_r 做一阶桥接。
                PVA pva_use = gi_kf.getPVA();
                if (pload->uwb_time_align_enable && t_range_ns > 0)
                {
                    PVA pva_interp;
                    if (uwb_pva_history_.interp(t_range_ns, pva_interp))
                    {
                        pva_use = pva_interp;
                    }
                }

                const Eigen::Vector3d anchor_rad =
                    RangeMeasurementModel::normalizeAnchorBlh(anchor.position);
                const Eigen::Vector3d anchor_ecef = Earth::blh2ecef(anchor_rad);

                // 锚点速度（移动锚点用；静态锚点接近 0）
                uwb_anchor_vel_.add(anchor.tag, t_range_ns, anchor_ecef);
                Eigen::Vector3d v_anchor = Eigen::Vector3d::Zero();
                if (!uwb_anchor_vel_.velocity(anchor.tag, t_range_ns, v_anchor))
                {
                    v_anchor.setZero();
                }

                RangeModelResult model_r;
                const bool have_model_r = RangeMeasurementModel::predict(
                    pva_use, anchor_rad, pload->uwb_lever_arm, model_r);
                double v_r = 0.0;
                double elev = 0.0;
                if (have_model_r)
                {
                    const Eigen::Vector3d v_tag_ecef = Earth::cne(pva_use.pos) * pva_use.vel;
                    v_r = model_r.u_ecef.dot(v_tag_ecef - v_anchor);
                    elev = model_r.elev;
                }

                // ③ 动态初始化：只用 IMU+GNSS，收集 e = b_i + tau*v_r；不做 UWB 更新。
                // d_pred 用 range 时刻插值 PVA，避免把 range→当前滤波历元的传播
                // 误当成 b，导致 b 符号/量级错误和 tau 与 b 共线。
                if (dynamic_init_active_)
                {
                    if (!have_model_r)
                    {
                        continue;
                    }
                    RangeInitSample sample;
                    sample.anchor_id = anchor.tag;
                    sample.t = std::max(
                        0.0, static_cast<double>(t_range_ns - dynamic_init_start_ns_) * 1e-9);
                    sample.range = anchor.range;
                    sample.d_pred = model_r.d_pred;
                    sample.v_r = v_r;
                    sample.elev = model_r.elev;
                    sample.s_cal = cal ? cal->s_cal : 1.0;
                    sample.k_cal = cal ? cal->k_cal : 0.0;
                    sample.gnss_ok = is_gnss_using && is_updating;
                    range_init_calibrator_.add(sample);
                    continue;
                }

                if (!range_update_enabled_)
                {
                    continue;
                }

                // ④ 标定表：动态初始化/离线表给出的 b_i/s_i/k_i/tau。
                const double b_init = cal ? cal->b_init : 0.0;
                const double s_cal = (cal && cal->s_cal > 1e-6) ? cal->s_cal : 1.0;
                const double k_i = cal ? cal->k_cal : 0.0;
                // s/b 模型：τ 固定 0，不再估计延时。
                const double tau = 0.0;
                const bool online = pload->uwb_online_bias_enable ||
                                    pload->uwb_online_scale_enable;
                range_bias_estimator_.ensureLink(anchor.tag, b_init, s_cal, t_range_ns);

                double b_used = b_init;
                double s_used = s_cal;
                double d_corr = 0.0;
                if (online)
                {
                    const RangeBiasState *bst = range_bias_estimator_.find(anchor.tag);
                    if (bst != nullptr)
                    {
                        b_used = bst->bTotal();
                        s_used = (bst->sTotal() > 1e-6) ? bst->sTotal() : 1.0;
                    }
                    d_corr = range_bias_estimator_.correctedRange(
                        anchor.tag, anchor.range, tau, v_r, elev, k_i);
                }
                else
                {
                    d_corr = (anchor.range - b_init - tau * v_r - k_i * elev) / s_cal;
                }
                // 几何相关零偏：range ≈ s*d + b + u_ned·dp。
                // u_ned 用滤波器自己的 PVA 计算，与 d_pred 的几何保持一致。
                if (cal && have_model_r)
                {
                    const Eigen::Vector3d dp_ned(cal->dp_n, cal->dp_e, cal->dp_d);
                    const double s_dp = (s_used > 1e-6) ? s_used : 1.0;
                    if (dp_proj_requested || position_mode == 1)
                    {
                        d_corr -= model_r.u_ned.dot(geom_dp_proj * dp_ned) / s_dp;
                    }
                    else
                    {
                        d_corr -= geom_dp_weight * model_r.u_ned.dot(dp_ned) / s_dp;
                    }
                }

                // 当前滤波历元的 d_pred：一致性检查与在线 δb 估计器共用。
                RangeModelResult model_cur;
                const bool have_model_cur = RangeMeasurementModel::predict(
                    gi_kf.getPVA(), anchor_rad, pload->uwb_lever_arm, model_cur);
                double pos_var_los = 0.0;
                if (have_model_cur)
                {
                    const Eigen::Matrix3d P_ned = gi_kf.getPositionCovarianceNed();
                    pos_var_los = model_cur.u_ned.transpose() * P_ned * model_cur.u_ned;
                }

                // 门限锁死恢复：该链路是否处于软重捕窗口。
                RangeGateRecoveryState &grs = gate_recovery_[anchor.tag];
                const bool recovery_mode = (grs.recovery_left > 0);

                // ⑤ Phase 4b 一致性检查：硬门限 + 2-3 帧距离率 + 窗口残差中位数。
                //    这里用当前滤波历元的 d_pred（d_corr 已用 tau*v_r 桥接到该历元）。
                //    被拒绝的帧不进 EKF，也不进检查器历史，避免污染后续判断。
                //    恢复模式下跳过一致性层，改用大 R 软重捕。
                double consistency_weight = 1.0;
                int consistency_reason = 0;
                bool consistency_pass = true;
                double d_pred_chk = 0.0;
                double residual_chk = 0.0;
                if (recovery_mode)
                {
                    consistency_weight = pload->uwb_gate_recovery_weight;
                    consistency_reason = 4; // gate recovery
                }
                else if (pload->uwb_consistency_enable)
                {
                    if (!have_model_cur)
                    {
                        continue;
                    }
                    const RangeConsistencyResult cr = range_checker_.check(
                        anchor.tag, t_range_ns, d_corr, model_cur.d_pred,
                        pload->uwb_range_sigma, pload->uwb_range_gate);
                    d_pred_chk = model_cur.d_pred;
                    residual_chk = cr.residual;
                    consistency_weight = cr.weight;
                    consistency_reason = cr.reason;
                    consistency_pass = cr.accept;
                }

                RangeUpdateOptions opt;
                opt.lever_arm_body = pload->uwb_lever_arm;
                opt.gate = pload->uwb_range_gate;
                if (position_mode == 0)
                    opt.gate = 0.0;
                opt.sigma = range_sigma_use;
                opt.gate_nsigma = pload->uwb_gate_nsigma;
                opt.gate_max = pload->uwb_gate_max;
                opt.use_adaptive_gate = pload->uwb_gate_adaptive;
                opt.zero_bias = geom_zero_bias;
                opt.use_attitude_jacobian = pload->uwb_use_attitude_jacobian;
                opt.use_igg = pload->uwb_igg_enable;
                opt.igg_k0 = pload->uwb_igg_k0;
                opt.igg_k1 = pload->uwb_igg_k1;
                opt.pre_weight = consistency_weight;
                opt.decouple_attitude = pload->uwb_decouple_attitude;
                if (recovery_mode)
                {
                    opt.gate = pload->uwb_gate_recovery_gate;
                    opt.pre_weight = pload->uwb_gate_recovery_weight;
                }

                RangeUpdateDebug dbg;
                if (consistency_pass)
                {
                    gi_kf.rangeUpdateCompensated(d_corr, anchor.position, opt, &dbg);
                }
                else
                {
                    dbg.d_pred = d_pred_chk;
                    dbg.range_corr = d_corr;
                    dbg.residual = residual_chk;
                    dbg.gate_used = pload->uwb_range_gate;
                    dbg.sigma = range_sigma_use;
                    dbg.gamma = 1.0;
                    dbg.accepted = false;
                    dbg.reject_reason = 10 + consistency_reason;
                }

                // 门限锁死恢复状态机：连续拒绝 -> 软重捕窗口；恢复帧用大 R。
                if (pload->uwb_gate_recovery_enable)
                {
                    const bool rejected_by_gate =
                        !dbg.accepted && (dbg.reject_reason == 1 || dbg.reject_reason == 11);
                    if (rejected_by_gate)
                    {
                        grs.reject_streak++;
                        grs.recent_res.push_back(dbg.residual);
                        while (grs.recent_res.size() > 5)
                        {
                            grs.recent_res.pop_front();
                        }
                    }
                    else if (dbg.accepted)
                    {
                        grs.reject_streak = 0;
                        grs.recent_res.clear();
                    }

                    if (recovery_mode)
                    {
                        if (grs.recovery_left > 0)
                        {
                            grs.recovery_left--;
                        }
                    }
                    else if (grs.reject_streak >= pload->uwb_gate_recovery_frames &&
                             grs.recent_res.size() >= 3)
                    {
                        // 要求残差同号且中位数在恢复门限内，避免把随机野值当成锁死。
                        bool same_sign = true;
                        const double s0 = (grs.recent_res.front() >= 0.0) ? 1.0 : -1.0;
                        for (double r : grs.recent_res)
                        {
                            if ((r >= 0.0 ? 1.0 : -1.0) != s0)
                            {
                                same_sign = false;
                                break;
                            }
                        }
                        std::vector<double> tmp(grs.recent_res.begin(), grs.recent_res.end());
                        std::sort(tmp.begin(), tmp.end());
                        const double med = tmp[tmp.size() / 2];
                        if (same_sign && std::fabs(med) < pload->uwb_gate_recovery_gate)
                        {
                            grs.recovery_left = pload->uwb_gate_recovery_duration;
                            grs.reject_streak = 0;
                            grs.recent_res.clear();
                            ROS_WARN_STREAM_THROTTLE(1.0, "UWB gate recovery triggered: anchor "
                                                    << anchor.tag << " residual median " << med);
                        }
                    }
                }

                // Publish the EKF's compensated and screened observation for
                // the smoother. Layout: t, aid, anchor BLH, corrected range,
                // sigma, accepted, position mode, residual, effective dp NED.
                if (filtered_range_pub_) {
                    std_msgs::Float64MultiArray fm;
                    const double sigma_pub = (dbg.sigma > 0.0) ? dbg.sigma : range_sigma_use;
                    fm.data = {static_cast<double>(t_range_ns) * 1e-9,
                               static_cast<double>(anchor.tag),
                               anchor.position(0), anchor.position(1), anchor.position(2),
                               d_corr, sigma_pub,
                               dbg.accepted ? 1.0 : 0.0,
                               static_cast<double>(position_mode), dbg.residual};
                    Eigen::Vector3d dp_eff = Eigen::Vector3d::Zero();
                    if (cal) {
                        const Eigen::Vector3d dp_ned(cal->dp_n, cal->dp_e, cal->dp_d);
                        const double s_dp = (s_used > 1e-6) ? s_used : 1.0;
                        if (dp_proj_requested || position_mode == 1)
                            dp_eff = (geom_dp_proj * dp_ned) / s_dp;
                        else
                            dp_eff = (geom_dp_weight * dp_ned) / s_dp;
                    }
                    fm.data.push_back(dp_eff(0));
                    fm.data.push_back(dp_eff(1));
                    fm.data.push_back(dp_eff(2));
                    filtered_range_pub_.publish(fm);
                }

                // Phase 5：导航更新后再更新 δb/δs，新值从下一帧开始生效，
                // 避免同一帧既用它算 d_corr 又用它吸收自己的新息。
                if (online && dbg.accepted && have_model_cur)
                {
                    range_bias_estimator_.update(anchor.tag, t_range_ns,
                                                 model_cur.d_pred, anchor.range, tau, v_r,
                                                 elev, k_i, pload->uwb_range_sigma,
                                                 pos_var_los, observable_b, observable_s);
                }

                if (uwb_logger_ready_)
                {
                    const Eigen::Vector3d pos_sigma = gi_kf.getPositionSigmaNed();
                    std::vector<double> row;
                    row.reserve(22);
                    row.push_back(static_cast<double>(t_range_ns));
                    row.push_back(static_cast<double>(pload->uwb_self_id));
                    row.push_back(static_cast<double>(anchor.tag));
                    row.push_back(anchor.range);
                    row.push_back(dbg.d_pred);
                    row.push_back(d_corr);
                    row.push_back(b_used);
                    row.push_back(s_used);
                    row.push_back(tau);
                    row.push_back(v_r);
                    row.push_back(elev);
                    row.push_back(dbg.residual);
                    row.push_back(dbg.gate_used);
                    row.push_back(dbg.gamma);
                    row.push_back(dbg.accepted ? 1.0 : 0.0);
                    row.push_back(static_cast<double>(dbg.reject_reason));
                    row.push_back(std::sqrt(pos_sigma(0) * pos_sigma(0) +
                                             pos_sigma(1) * pos_sigma(1)));
                    row.push_back(consistency_weight);
                    row.push_back(static_cast<double>(consistency_reason));
                    row.push_back(static_cast<double>(geom_los));
                    row.push_back(static_cast<double>(position_mode));
                    row.push_back(geom_ratio);
                    uwb_logger_.logRange(row);

                    if (online)
                    {
                        const RangeBiasState *bst = range_bias_estimator_.find(anchor.tag);
                        if (bst != nullptr)
                        {
                            std::vector<double> brow;
                            brow.reserve(12);
                            brow.push_back(static_cast<double>(t_range_ns));
                            brow.push_back(static_cast<double>(anchor.tag));
                            brow.push_back(bst->b_init);
                            brow.push_back(bst->delta_b);
                            brow.push_back(bst->bTotal());
                            brow.push_back(bst->s_cal);
                            brow.push_back(bst->delta_s);
                            brow.push_back(bst->sTotal());
                            brow.push_back(bst->p_bb);
                            brow.push_back(bst->p_ss);
                            brow.push_back(observable_b ? 1.0 : 0.0);
                            brow.push_back(observable_s ? 1.0 : 0.0);
                            uwb_logger_.logBias(brow);
                        }
                    }
                }
            }
            } // else: 逐锚点路径
        }

        // range 更新后再覆盖同一历元快照，供后续 range 插值使用。
        if (pload->uwb_comp_enable)
        {
            const int64_t t_ns = static_cast<int64_t>(gi_kf.timestamp());
            uwb_pva_history_.push(t_ns, gi_kf.getPVA());
            uwb_pva_history_.prune(t_ns, 3000000000LL);
        }

        if (dynamic_init_active_ &&
            static_cast<int64_t>(gi_kf.timestamp()) - dynamic_init_start_ns_ >=
                dynamic_init_duration_ns_)
        {
            finishDynamicInit();
        }

        auto pos_err = Eigen::Vector3d(radiusMeridian, radiusLatiCircle, 1).cwiseProduct(gistate.pos - gnss.blh);
        auto pos_err_horiz = sqrt(pos_err(0) * pos_err(0) + pos_err(1) * pos_err(1));
        auto pos_err_3d = sqrt(pos_err_horiz * pos_err_horiz + pos_err(2) * pos_err(2));
        
        // Find the closest GNSS reference position by timestamp
        if (!(is_gnss_using && is_updating) && is_gnss_update)
        {
            used_gnss_pv_cnt = 0;
            skipped_gnss_pv_cnt++;
            sum_sq_n2 += pos_err(0) * pos_err(0);
            sum_sq_e2 += pos_err(1) * pos_err(1);
            double cep = 0.59 * (sqrt(sum_sq_n2 / skipped_gnss_pv_cnt) + sqrt(sum_sq_e2 / skipped_gnss_pv_cnt));
            if (skipped_gnss_pv_cnt % pload->precisionEchoEpoch == 0)
            {
                ROS_INFO_STREAM("Navigation time: "
                                       << std::fixed << std::setprecision(secSigniDigit)
                                       << static_cast<double>(imu_step) / (pload->imudatarate / 2)
                                       << " Dead reckoning time: "
                                       << std::fixed << std::setprecision(secSigniDigit)
                                       << static_cast<double>(predict_cnt) / (pload->imudatarate / 2)
                                       << " sec, skipped GNSS data: " << skipped_gnss_pv_cnt << std::endl
                                       << "Estimated position: [Lat[deg]: " << std::setprecision(degreeSigniDigit)
                                       << gistate.pos(0) * R2D << ", Lon[deg]: " << gistate.pos(1) * R2D << ", Alt[m]: "
                                       << std::setprecision(meterSigniDigit) << gistate.pos(2) << "]" << std::endl
                                       << "Reference position: [Lat[deg]: " << std::setprecision(degreeSigniDigit)
                                       << gnss.blh(0) * R2D << ", Lon[deg]: " << gnss.blh(1) * R2D << ", Alt[m]: "
                                       << std::setprecision(meterSigniDigit) << gnss.blh(2) << "]" << std::endl
                                       << std::setprecision(meterSigniDigit) << "Position error[m]: [North: " << pos_err(1)
                                       << ", East: " << pos_err(0) << ", Alt: " << pos_err(2) << "]" << std::endl
                                       << "Horizontal position error[m]: " << pos_err_horiz << std::endl
                                       << "3D position error[m]: " << pos_err_3d << std::endl
                                       << "Horizontal CEP[m]: " << cep);
            }
        }

        if ((is_gnss_using && is_updating) && is_gnss_update && gi_kf.timestamp() > ca_end_time)
        {
            if (update_cnt % pload->precisionEchoEpoch == 0)
            {
                // Calculate error using current GNSS reference
                Eigen::Vector3d used_pos_err = Eigen::Vector3d(radiusMeridian, radiusLatiCircle, 1).cwiseProduct(gistate.pos - gnss.blh);
                double used_pos_err_horiz = sqrt(used_pos_err(0) * used_pos_err(0) + used_pos_err(1) * used_pos_err(1));
                double used_pos_err_3d = sqrt(used_pos_err_horiz * used_pos_err_horiz + used_pos_err(2) * used_pos_err(2));
                
                ROS_INFO_STREAM("Navigation time: "
                                       << std::fixed << std::setprecision(secSigniDigit)
                                       << static_cast<double>(imu_step) / (pload->imudatarate / 2)
                                       << " sec, GNSS data used: " << used_gnss_pv_cnt << std::endl
                                       << "Estimated position: [Lat[deg]: " << std::setprecision(degreeSigniDigit)
                                       << gistate.pos(0) * R2D << ", Lon[deg]: " << gistate.pos(1) * R2D << ", Alt[m]: "
                                       << std::setprecision(meterSigniDigit) << gistate.pos(2) << "]" << std::endl
                                       << "Reference position: [Lat[deg]: " << std::setprecision(degreeSigniDigit)
                                       << gnss.blh(0) * R2D << ", Lon[deg]: " << gnss.blh(1) * R2D << ", Alt[m]: "
                                       << std::setprecision(meterSigniDigit) << gnss.blh(2) << "]" << std::endl
                                       << std::setprecision(meterSigniDigit) << "Position error[m]: [North: " << used_pos_err(1)
                                       << ", East: " << used_pos_err(0) << ", Alt: " << used_pos_err(2) << "]" << std::endl
                                       << "Horizontal position error[m]: " << used_pos_err_horiz << std::endl
                                       << "3D position error[m]: " << used_pos_err_3d << std::endl);
            }
        }

        if (imuvec.size() == 200)
        {
            std::vector<double> norFIX2_omega_seq;
            std::transform(imuvec.begin(), imuvec.end(), std::back_inserter(norFIX2_omega_seq),
                           [](const IMU &imu)
                           { return (imu.dtheta * pload->imudatarate * R2D).cwiseAbs2().sum(); });
            rms_norm_omega =
                sqrt(std::accumulate(norFIX2_omega_seq.begin(), norFIX2_omega_seq.end(), 0.0) / norFIX2_omega_seq.size());
            imuvec.clear();
            if (is_updating && imu_step < static_cast<uint64_t>(pload->zupt_timelength * pload->imudatarate / 2) &&
                rms_norm_omega < pload->omega_threshold)
            {
                ROS_INFO_STREAM_ONCE("Zero speed measurement used. ");
                gi_kf.velUpdate(Eigen::Vector3d::Zero(), pload->velstd);
                update_cnt++;
                predict_cnt = 0;
            }
        }
        if (is_redirect_from_file && replay_rate != 0 && gi_kf.timestamp() > ca_end_time)
        {
            std::this_thread::sleep_for(
                std::chrono::microseconds(static_cast<uint64_t>(1e6 / pload->imudatarate * 2 / replay_rate)));
        }
    }
}

void KfNav::publishNavState(const NavState &nav_state, const Eigen::Vector3d &pos_sigma)
{
    std_msgs::Float64MultiArray navstate_msg;
    navstate_msg.data.clear();
    navstate_msg.data.push_back(static_cast<double>(nav_state.timestamp / u1e9) +
                                static_cast<double>(nav_state.timestamp % u1e9) / 1e9);
    navstate_msg.data.push_back(static_cast<double>(nav_state.utc_ns / u1e9) +
                                static_cast<double>(nav_state.utc_ns % u1e9) / 1e9);
    navstate_msg.data.push_back(static_cast<double>(nav_state.raw_sn));
    navstate_msg.data.push_back(nav_state.euler[0] * R2D);
    navstate_msg.data.push_back(nav_state.euler[1] * R2D);
    navstate_msg.data.push_back(nav_state.euler[2] * R2D);
    navstate_msg.data.push_back(nav_state.vel[0]);
    navstate_msg.data.push_back(nav_state.vel[1]);
    navstate_msg.data.push_back(nav_state.vel[2]);
    navstate_msg.data.push_back(nav_state.pos[0] * R2D);
    navstate_msg.data.push_back(nav_state.pos[1] * R2D);
    navstate_msg.data.push_back(nav_state.pos[2]);
    // Appended for the optional factor-graph smoother. Existing consumers can
    // keep reading the first 12 fields. Biases are raw SI units, sigma is NED.
    for (int i = 0; i < 3; ++i)
    {
        navstate_msg.data.push_back(nav_state.imuerror.gyrbias[i]);
    }
    for (int i = 0; i < 3; ++i)
    {
        navstate_msg.data.push_back(nav_state.imuerror.accbias[i]);
    }
    for (int i = 0; i < 3; ++i)
    {
        navstate_msg.data.push_back(pos_sigma[i]);
    }
    gi_pub.publish(navstate_msg);
}

void KfNav::dispVector(std::string title, const Eigen::Vector3d &vec)
{
    std::cout << "    " << title << ": " << std::fixed << std::setprecision(10) << vec[0] << " " << vec[1] << " "
              << vec[2] << std::endl;
}

void KfNav::dispNavState(std::string title, const NavState &nav_state)
{
    std::cout << "--- " << title << std::endl;

    dispVector("Euler", nav_state.euler * R2D);
    dispVector("Velocity", nav_state.vel);
    dispVector("Position", nav_state.pos.cwiseProduct(Eigen::Vector3d(R2D, R2D, 1.0)));
    dispVector("AcclBias", nav_state.imuerror.accbias / 9.79e-9);
    dispVector("GyroBias", nav_state.imuerror.gyrbias * RS2DH);

    std::cout << "-\n\n";
}

void KfNav::writeNavResult(uint64_t update_cnt, uint64_t predict_cnt, const NavState &navstate, const GNSS &gnss,
                           const Eigen::MatrixXd &cov, double omega_rms)
{

    std::vector<double> result;

    result.clear();
    result.push_back(static_cast<double>(update_cnt));
    result.push_back(static_cast<double>(predict_cnt));
    result.push_back(static_cast<double>(navstate.timestamp / u1e9) +
                     static_cast<double>(navstate.timestamp % u1e9) / 1e9);
    result.push_back(static_cast<double>(navstate.utc_ns / u1e9) +
                     static_cast<double>(navstate.utc_ns % u1e9) / 1e9);
    result.push_back(static_cast<double>(navstate.raw_sn));
    result.push_back(navstate.euler[0] * R2D);
    result.push_back(navstate.euler[1] * R2D);
    result.push_back(navstate.euler[2] * R2D);
    result.push_back(navstate.vel[0]);
    result.push_back(navstate.vel[1]);
    result.push_back(navstate.vel[2]);
    result.push_back(navstate.pos[0] * R2D);
    result.push_back(navstate.pos[1] * R2D);
    result.push_back(navstate.pos[2]);
    result.push_back(navstate.imuerror.gyrbias[0] * RS2DH);
    result.push_back(navstate.imuerror.gyrbias[1] * RS2DH);
    result.push_back(navstate.imuerror.gyrbias[2] * RS2DH);
    result.push_back(navstate.imuerror.accbias[0] / 9.79e-6);
    result.push_back(navstate.imuerror.accbias[1] / 9.79e-6);
    result.push_back(navstate.imuerror.accbias[2] / 9.79e-6);

    result.push_back(gnss.blh[0] * R2D);
    result.push_back(gnss.blh[1] * R2D);
    result.push_back(gnss.blh[2]);
    result.push_back(gnss.vel[0]);
    result.push_back(gnss.vel[1]);
    result.push_back(gnss.vel[2]);

    auto cov_diag = cov.diagonal();
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::PHI_ID + 0]) * R2D);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::PHI_ID + 1]) * R2D);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::PHI_ID + 2]) * R2D);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::V_ID + 0]));
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::V_ID + 1]));
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::V_ID + 2]));
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::P_ID + 0]) * R2D);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::P_ID + 1]) * R2D);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::P_ID + 2]));
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::BG_ID + 0]) * RS2DH);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::BG_ID + 1]) * RS2DH);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::BG_ID + 2]) * RS2DH);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::BA_ID + 0]) / 9.79e-6);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::BA_ID + 1]) / 9.79e-6);
    result.push_back(sqrt(cov_diag[InsPvStekf15states::StateID::BA_ID + 2]) / 9.79e-6);
    result.push_back(omega_rms);

    fs.set_columns(result.size());
    fs.dump(result);
}

void KfNav::sendNavState(const NavState &nav_state)
{
    pvat_t data;
    auto quat = Rotation::euler2quaternion(nav_state.euler);
    data.q0 = quat.w();
    data.q1 = quat.x();
    data.q2 = quat.y();
    data.q3 = quat.z();
    data.roll = nav_state.euler[0];
    data.pitch = nav_state.euler[1];
    data.yaw = nav_state.euler[2];
    data.vel_n = nav_state.vel[0];
    data.vel_e = nav_state.vel[1];
    data.vel_d = nav_state.vel[2];
    data.latitude = nav_state.pos[0] * R2D;
    data.longitude = nav_state.pos[1] * R2D;
    data.altitude = nav_state.pos[2];
    data.pos_x = 0;
    data.pos_y = 0;
    data.pos_z = 0;

    uint64_t uinx_timestamp = nav_state.utc_ns / u1e9;
    std::tm *now_tm = std::localtime((std::time_t *)&uinx_timestamp);

    data.year = now_tm->tm_year + 1900;
    data.month = now_tm->tm_mon + 1;
    data.day = now_tm->tm_mday;

    auto sec = (now_tm->tm_hour * 60 + now_tm->tm_min) * 60 + now_tm->tm_sec;
    data.second = sec + (nav_state.utc_ns % u1e9) / 1e9;
    context.send_struct(sizeof(data), (char *)(&data));
}
