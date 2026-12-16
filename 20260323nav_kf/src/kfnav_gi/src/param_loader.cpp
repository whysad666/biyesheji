#include <param_loader.h>
std::shared_ptr<ParamLoader> pload;

bool ParamLoader::load(const std::string &filename) {

    std::cout << " -- param_loader file: " << filename << std::endl;
    YAML::Node config = YAML::LoadFile(filename);

    // IMU freq
    imudatarate = config["imu_freq"].as<uint64_t>(200);
    std::cout << " -- imudatarate       :" << imudatarate << std::endl;

    // Nav state pub freq
    nav_pub_rate = config["nav_pub_rate"].as<uint64_t>(1);
    std::cout << " -- nav_pub_rate       :" << nav_pub_rate << std::endl;

        // Nav state print freq
        precisionEchoEpoch = config["precisionEchoEpoch"].as<uint64_t>(1);
        std::cout << " -- precisionEchoEpoch       :" << precisionEchoEpoch << std::endl;

    // ca timelength
    ca_timelen = config["ca_timelength"].as<uint64_t>(60);
    std::cout << " -- CA timelength     :" << ca_timelen << std::endl;
    // GNSS-INS integral time
    gnss_timelen = config["gnss_timelength"].as<double>(INFINITY);
    std::cout << " -- gnss-int timelength:" << gnss_timelen << std::endl;
    // Navigation Calc time
    calc_timelen = config["calc_timelength"].as<double>(INFINITY);
    std::cout << " -- nav calc timelength:" << calc_timelen << std::endl;

    // 零速观测
    // static threshold
    // ZUPT timelength
    zupt_timelength = config["zupt_timelength"].as<uint64_t>(600);
    std::cout << " -- zupt_timelen        :" << zupt_timelength << std::endl;
    // static velocity threshold
    omega_threshold = config["omega_threshold"].as<double>(0);
    std::cout << " -- omega_threshold     :" << omega_threshold << "[deg/s]" << std::endl;
    // static velocity noise
    velstd = ParamCommon::getVector3d(config["velstd"], Eigen::Vector3d(0.1, 0.1, 0.1));
    std::cout << " -- velstd              :" << velstd.transpose() << std::endl;
    //range ID 1-3
    range_id_1_3 = ParamCommon::getVector3d(config["range_id_1_3"], Eigen::Vector3d(1,2,3));
    std::cout << " -- range_id_1_3        :" << range_id_1_3.transpose() << std::endl;
    //range ID 4-6
    range_id_4_6 = ParamCommon::getVector3d(config["range_id_4_6"], Eigen::Vector3d(4,5,6));
    std::cout << " -- range_id_4_6        :" << range_id_4_6.transpose() << std::endl;
    //range ID 7-9
    range_id_7_9 = ParamCommon::getVector3d(config["range_id_7_9"], Eigen::Vector3d(7,8,9));
    std::cout << " -- range_id_7_9        :" << range_id_7_9.transpose() << std::endl;
    //range ID 10-12
    range_id_10_12 = ParamCommon::getVector3d(config["range_id_10_12"], Eigen::Vector3d(10,11,12));
    std::cout << " -- range_id_10_12        :" << range_id_10_12.transpose() << std::endl;
    //anchor_id_1_3
    anchor_id_1_3 = ParamCommon::getVector3d(config["anchor_id_1_3"], Eigen::Vector3d(1,2,3));
    std::cout << " -- anchor_id_1_3        :" << anchor_id_1_3.transpose() << std::endl;


    //baro noise
    baro_std = config["baro_std"].as<double>(0.5);
    std::cout << " -- baro_std              :" << baro_std << std::endl;
    //is_baro_using
    is_baro_using = config["is_baro_using"].as<bool>(false);
    std::cout << " -- is_baro_using              :" << is_baro_using << std::endl;
    //is_baro_using_kf
    is_baro_using_kf = config["is_baro_using_kf"].as<bool>(false);
    std::cout << " -- is_baro_using_kf              :" << is_baro_using_kf << std::endl;
    //range noise,Vector3d
    range_std = ParamCommon::getVector3d(config["range_std"], Eigen::Vector3d(0.5,0.5,0.5));
    std::cout << " -- range_std              :" << range_std.transpose() << std::endl;
    //gnss_pos noise
    gnss_pos_std = ParamCommon::getVector3d(config["gnss_pos_std"], Eigen::Vector3d(2,2,5));
    std::cout << " -- gnss_pos_std        :" << gnss_pos_std.transpose() << std::endl;

    //is_range_using
    is_range_using = config["is_range_using"].as<bool>(false);
    std::cout << " -- is_range_using              :" << is_range_using << std::endl;

    //is_mag_yaw_using
    is_mag_yaw_using = config["is_mag_yaw_using"].as<bool>(false);
    std::cout << " -- is_mag_yaw_using              :" << is_mag_yaw_using << std::endl;

    // Optional fixed initial yaw. This is applied after coarse/magnetic alignment.
    is_initial_yaw_override = config["is_initial_yaw_override"].as<bool>(false);
    initial_yaw_deg = config["initial_yaw_deg"].as<double>(0.0);
    std::cout << " -- is_initial_yaw_override       :" << is_initial_yaw_override << std::endl;
    std::cout << " -- initial_yaw_deg               :" << initial_yaw_deg << std::endl;

    // ------------------------------------------------------------------
    // UWB 测距补偿参数（Phase 1：只加载；uwb_comp_enable=false 时行为不变）
    // ------------------------------------------------------------------
    uwb_comp_enable = config["uwb_comp_enable"].as<bool>(false);
    uwb_batch_update = config["uwb_batch_update"].as<bool>(false);
    uwb_project_observable = config["uwb_project_observable"].as<bool>(false);
    uwb_project_epsilon = config["uwb_project_epsilon"].as<double>(1.0e-6);
    uwb_self_id = config["uwb_self_id"].as<int>(-1);
    uwb_lever_arm = ParamCommon::getVector3d(config["uwb_lever_arm"], Eigen::Vector3d::Zero());
    uwb_calib_file = config["uwb_calib_file"].as<std::string>("");
    // 相对路径按配置文件所在目录解析，方便整包移植到样机。
    if (!uwb_calib_file.empty() && uwb_calib_file.front() != '/')
    {
        const auto slash = filename.find_last_of('/');
        if (slash != std::string::npos)
        {
            uwb_calib_file = filename.substr(0, slash + 1) + uwb_calib_file;
        }
    }

    // 新键缺失时回退到旧的 range_std，保证旧配置可复现。
    uwb_range_sigma = config["uwb_range_sigma"].as<double>(range_std[0] > 0.0 ? range_std[0] : 0.5);
    uwb_range_corr_rho = config["uwb_range_corr_rho"].as<double>(0.0);
    uwb_range_gate = config["uwb_range_gate"].as<double>(range_std[1] > 0.0 ? range_std[1] : 5.0);
    uwb_init_gate = config["uwb_init_gate"].as<double>(5.0);
    uwb_range_min = config["uwb_range_min"].as<double>(1.0);
    uwb_range_max = config["uwb_range_max"].as<double>(300.0);
    uwb_gate_adaptive = config["uwb_gate_adaptive"].as<bool>(true);
    uwb_gate_nsigma = config["uwb_gate_nsigma"].as<double>(3.0);
    uwb_gate_max = config["uwb_gate_max"].as<double>(30.0);
    uwb_use_attitude_jacobian = config["uwb_use_attitude_jacobian"].as<bool>(false);
    uwb_decouple_attitude = config["uwb_decouple_attitude"].as<bool>(false);

    uwb_gate_recovery_enable = config["uwb_gate_recovery_enable"].as<bool>(false);
    uwb_gate_recovery_frames = config["uwb_gate_recovery_frames"].as<int>(8);
    uwb_gate_recovery_duration = config["uwb_gate_recovery_duration"].as<int>(12);
    uwb_gate_recovery_gate = config["uwb_gate_recovery_gate"].as<double>(500.0);
    uwb_gate_recovery_weight = config["uwb_gate_recovery_weight"].as<double>(0.01);

    uwb_time_align_enable = config["uwb_time_align_enable"].as<bool>(false);
    uwb_dynamic_init_enable = config["uwb_dynamic_init_enable"].as<bool>(false);
    uwb_dynamic_init_start_offset = config["uwb_dynamic_init_start_offset"].as<double>(0.0);
    uwb_dynamic_init_duration = config["uwb_dynamic_init_duration"].as<double>(40.0);
    uwb_dynamic_init_min_samples = config["uwb_dynamic_init_min_samples"].as<int>(300);
    uwb_init_residual_std_max = config["uwb_init_residual_std_max"].as<double>(0.5);
    uwb_init_cond_max = config["uwb_init_cond_max"].as<int>(1000);
    uwb_init_est_scale = config["uwb_init_est_scale"].as<bool>(true);
    uwb_init_min_dstd = config["uwb_init_min_dstd"].as<double>(2.0);
    uwb_init_scale_sigma_max = config["uwb_init_scale_sigma_max"].as<double>(0.05);
    uwb_init_scale_clamp = config["uwb_init_scale_clamp"].as<double>(0.05);

    uwb_consistency_enable = config["uwb_consistency_enable"].as<bool>(false);
    uwb_consistency_rate_frames = config["uwb_consistency_rate_frames"].as<int>(2);
    uwb_consistency_rate_sigma = config["uwb_consistency_rate_sigma"].as<double>(3.0);
    uwb_consistency_median_window = config["uwb_consistency_median_window"].as<int>(7);
    uwb_consistency_median_sigma = config["uwb_consistency_median_sigma"].as<double>(2.0);
    uwb_consistency_bias_weight = config["uwb_consistency_bias_weight"].as<double>(0.5);

    uwb_igg_enable = config["uwb_igg_enable"].as<bool>(false);
    uwb_igg_k0 = config["uwb_igg_k0"].as<double>(1.5);
    uwb_igg_k1 = config["uwb_igg_k1"].as<double>(3.0);

    uwb_online_bias_enable = config["uwb_online_bias_enable"].as<bool>(false);
    uwb_online_scale_enable = config["uwb_online_scale_enable"].as<bool>(false);
    uwb_q_b = config["uwb_q_b"].as<double>(0.01);
    uwb_q_s = config["uwb_q_s"].as<double>(1.0e-4);
    uwb_sigma_b0 = config["uwb_sigma_b0"].as<double>(0.5);
    uwb_sigma_s0 = config["uwb_sigma_s0"].as<double>(0.01);
    uwb_bias_clamp = config["uwb_bias_clamp"].as<double>(3.0);
    uwb_scale_clamp = config["uwb_scale_clamp"].as<double>(0.05);
    uwb_bias_freeze_cov = config["uwb_bias_freeze_cov"].as<bool>(true);
    uwb_bias_p_bb_max = config["uwb_bias_p_bb_max"].as<double>(1.0);
    uwb_bias_p_ss_max = config["uwb_bias_p_ss_max"].as<double>(1.0e-4);
    uwb_calib_gate = config["uwb_calib_gate"].as<int>(0);

    uwb_geom_weak_enable = config["uwb_geom_weak_enable"].as<bool>(false);
    uwb_geom_weak_eig_ratio = config["uwb_geom_weak_eig_ratio"].as<double>(0.02);
    uwb_geom_weak_dot_threshold = config["uwb_geom_weak_dot_threshold"].as<double>(0.95);
    uwb_geom_weak_sigma_scale_l1 = config["uwb_geom_weak_sigma_scale_l1"].as<double>(1.25);
    uwb_geom_weak_sigma_scale_l2 = config["uwb_geom_weak_sigma_scale_l2"].as<double>(1.25);
    uwb_geom_weak_zero_bias_l1 = config["uwb_geom_weak_zero_bias_l1"].as<bool>(false);
    uwb_geom_weak_zero_bias_l2 = config["uwb_geom_weak_zero_bias_l2"].as<bool>(false);
    uwb_geom_weak_dp_weight_l1 = config["uwb_geom_weak_dp_weight_l1"].as<double>(0.5);
    uwb_geom_weak_dp_weight_l2 = config["uwb_geom_weak_dp_weight_l2"].as<double>(0.0);
    uwb_geom_dp_alpha_mode = config["uwb_geom_dp_alpha_mode"].as<std::string>("fixed");
    uwb_geom_dp_alpha_min = config["uwb_geom_dp_alpha_min"].as<double>(0.0);
    uwb_geom_dp_alpha_ratio_lo = config["uwb_geom_dp_alpha_ratio_lo"].as<double>(0.005);
    uwb_geom_dp_alpha_ratio_hi = config["uwb_geom_dp_alpha_ratio_hi"].as<double>(0.05);
    uwb_geom_dp_proj_threshold = config["uwb_geom_dp_proj_threshold"].as<double>(0.2);
    uwb_geom_dp_proj_hyst_lo = config["uwb_geom_dp_proj_hyst_lo"].as<double>(
        0.5 * uwb_geom_dp_proj_threshold);
    uwb_geom_dp_proj_hyst_hi = config["uwb_geom_dp_proj_hyst_hi"].as<double>(
        uwb_geom_dp_proj_threshold);
    uwb_geom_dp_proj_window = config["uwb_geom_dp_proj_window"].as<double>(5.0);
    if (uwb_geom_dp_proj_hyst_hi < uwb_geom_dp_proj_hyst_lo)
    {
        uwb_geom_dp_proj_hyst_hi = uwb_geom_dp_proj_hyst_lo;
    }
    uwb_geom_dp_proj_window = std::max(0.0, uwb_geom_dp_proj_window);

    uwb_obs_min_anchors = config["uwb_obs_min_anchors"].as<int>(3);
    uwb_obs_max_pos_sigma = config["uwb_obs_max_pos_sigma"].as<double>(1.0);
    uwb_obs_min_dpred_std = config["uwb_obs_min_dpred_std"].as<double>(2.0);
    uwb_obs_cond_max = config["uwb_obs_cond_max"].as<double>(100.0);
    uwb_obs_geom_frames = config["uwb_obs_geom_frames"].as<int>(8);
    uwb_obs_geom_max_gap = config["uwb_obs_geom_max_gap"].as<double>(0.5);
    uwb_position_degradation_enable = config["uwb_position_degradation_enable"].as<bool>(false);
    uwb_position_enter_normal_sec = config["uwb_position_enter_normal_sec"].as<double>(3.0);
    uwb_position_exit_normal_sec = config["uwb_position_exit_normal_sec"].as<double>(1.0);
    uwb_position_los_window_sec = std::max(
        0.0, config["uwb_position_los_window_sec"].as<double>(5.0));
    uwb_max_links = config["uwb_max_links"].as<int>(32);

    uwb_debug_dir = config["uwb_debug_dir"].as<std::string>("");

    std::cout << " -- uwb_comp_enable        :" << uwb_comp_enable << std::endl;
    std::cout << " -- uwb_batch_update       :" << uwb_batch_update << std::endl;
    std::cout << " -- uwb_project_observable :" << uwb_project_observable
              << " (epsilon " << uwb_project_epsilon << ")" << std::endl;
    std::cout << " -- uwb_self_id            :" << uwb_self_id << std::endl;
    std::cout << " -- uwb_lever_arm [m,FRD]  :" << uwb_lever_arm.transpose() << std::endl;
    std::cout << " -- uwb_calib_file         :" << uwb_calib_file << std::endl;
    std::cout << " -- uwb_range_sigma/gate   :" << uwb_range_sigma << " / " << uwb_range_gate
              << " (corr_rho " << uwb_range_corr_rho << ")" << std::endl;
    std::cout << " -- uwb_init_gate          :" << uwb_init_gate << std::endl;
    std::cout << " -- uwb_range_min/max      :" << uwb_range_min << " / " << uwb_range_max << std::endl;
    std::cout << " -- uwb_gate_adaptive      :" << uwb_gate_adaptive
              << " (nsigma " << uwb_gate_nsigma << ", max " << uwb_gate_max << ")" << std::endl;
    std::cout << " -- uwb_attitude_jacobian  :" << uwb_use_attitude_jacobian << std::endl;
    std::cout << " -- uwb_decouple_attitude  :" << uwb_decouple_attitude << std::endl;
    std::cout << " -- uwb_gate_recovery      :" << uwb_gate_recovery_enable
              << " (frames " << uwb_gate_recovery_frames
              << ", duration " << uwb_gate_recovery_duration
              << ", gate " << uwb_gate_recovery_gate
              << ", weight " << uwb_gate_recovery_weight << ")" << std::endl;
    std::cout << " -- uwb_time_align_enable  :" << uwb_time_align_enable << std::endl;
    std::cout << " -- uwb_dynamic_init       :" << uwb_dynamic_init_enable
              << " (offset " << uwb_dynamic_init_start_offset
              << " s, duration " << uwb_dynamic_init_duration << " s, min_samples "
              << uwb_dynamic_init_min_samples << ", est_scale " << uwb_init_est_scale
              << ", min_dstd " << uwb_init_min_dstd
              << ", sigma_s_max " << uwb_init_scale_sigma_max
              << ", s_clamp " << uwb_init_scale_clamp << ")" << std::endl;
    std::cout << " -- uwb_consistency/igg    :" << uwb_consistency_enable << " / " << uwb_igg_enable
              << " (bias_weight " << uwb_consistency_bias_weight << ")" << std::endl;
    std::cout << " -- uwb_online_bias/scale  :" << uwb_online_bias_enable << " / " << uwb_online_scale_enable
              << " (q_b " << uwb_q_b << ", sigma_b0 " << uwb_sigma_b0
              << ", clamp " << uwb_bias_clamp
              << ", freeze_cov " << uwb_bias_freeze_cov
              << ", p_bb_max " << uwb_bias_p_bb_max
              << ", p_ss_max " << uwb_bias_p_ss_max
              << ", calib_gate " << uwb_calib_gate << ")" << std::endl;
    std::cout << " -- uwb_position_degrad    : " << uwb_position_degradation_enable
              << " (enter " << uwb_position_enter_normal_sec
              << " s, exit " << uwb_position_exit_normal_sec
              << " s, los_window " << uwb_position_los_window_sec << " s)" << std::endl;
    std::cout << " -- uwb_geom_weak          : " << uwb_geom_weak_enable
              << " (eig_ratio " << uwb_geom_weak_eig_ratio
              << ", dot_thr " << uwb_geom_weak_dot_threshold
              << ", L1 scale/zero_bias " << uwb_geom_weak_sigma_scale_l1
              << "/" << uwb_geom_weak_zero_bias_l1
              << ", L2 scale/zero_bias " << uwb_geom_weak_sigma_scale_l2
              << "/" << uwb_geom_weak_zero_bias_l2
              << ", dp_weight L1/L2 " << uwb_geom_weak_dp_weight_l1
              << "/" << uwb_geom_weak_dp_weight_l2
              << ", dp_alpha_mode " << uwb_geom_dp_alpha_mode
              << " (min " << uwb_geom_dp_alpha_min
              << ", ratio " << uwb_geom_dp_alpha_ratio_lo
              << ".." << uwb_geom_dp_alpha_ratio_hi
              << ", proj_tau " << uwb_geom_dp_proj_threshold
              << ", proj_hyst " << uwb_geom_dp_proj_hyst_lo
              << ".." << uwb_geom_dp_proj_hyst_hi
              << ", proj_win " << uwb_geom_dp_proj_window << " s))" << std::endl;
    std::cout << " -- uwb_obs_gate           : min_anchors " << uwb_obs_min_anchors
              << ", max_pos_sigma " << uwb_obs_max_pos_sigma
              << ", min_dpred_std " << uwb_obs_min_dpred_std
              << ", cond_max " << uwb_obs_cond_max
              << ", geom_frames " << uwb_obs_geom_frames
              << ", geom_max_gap " << uwb_obs_geom_max_gap << " s" << std::endl;
    std::cout << " -- uwb_debug_dir          :" << uwb_debug_dir << std::endl;

    if (uwb_comp_enable && uwb_self_id <= 0)
    {
        std::cout << " [WARN] uwb_comp_enable=true but uwb_self_id is not set; calibration lookup will fall back." << std::endl;
    }


    // 输入输出话题
    // topics
    imu_topic = config["topic"]["imu"].as<std::string>("/imu/data");
    std::cout << " -- imu_topic         :" << imu_topic << std::endl;
    gnss_origin_topic = config["topic"]["gnss_origin"].as<std::string>("/gps/fix");
    std::cout << " -- gnss_origin_topic        :" << gnss_origin_topic << std::endl;
    gnss_pv_topic = config["topic"]["gnss_pv"].as<std::string>("unuse");
    std::cout << " -- gnss_pv_topic        :" << gnss_pv_topic << std::endl;
    mag_topic = config["topic"]["mag"].as<std::string>("/mag_origin");
    std::cout << " -- mag_topic        :" << mag_topic << std::endl;
    //baro
    baro_topic = config["topic"]["baro"].as<std::string>("/baro/data");
    std::cout << " -- baro_topic        :" << baro_topic << std::endl;
    //range
    range_topic = config["topic"]["range"].as<std::string>("/range/data");
    std::cout << " -- range_topic        :" << range_topic << std::endl;

    // output
    gi_topic = config["topic"]["gi_nav"].as<std::string>("/kfnav_gi/output");
    std::cout << " -- gi_topic        :" << gi_topic << std::endl;

    return true;
}
