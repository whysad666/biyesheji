#include "uwb_debug_logger.h"

#include <iomanip>
#include <iostream>

UwbDebugLogger::~UwbDebugLogger() {
    close();
}

bool UwbDebugLogger::open(const std::string &dir, const std::string &prefix) {
    if (dir.empty()) {
        enabled_ = false;
        return false;
    }

    const std::string base = dir + "/" + prefix;
    range_.open(base + "_range_debug.csv", std::ios::out | std::ios::trunc);
    bias_.open(base + "_bias_scale.csv", std::ios::out | std::ios::trunc);
    init_.open(base + "_init_calib.csv", std::ios::out | std::ios::trunc);

    if (!range_.is_open() || !bias_.is_open() || !init_.is_open()) {
        std::cerr << "[UwbDebugLogger] cannot open debug CSV under: " << dir << std::endl;
        close();
        return false;
    }

    range_ << "t_ns,self_id,anchor_id,range_raw,d_pred,d_corr,b_total,s_total,tau,v_r,elev,"
              "residual,gate,gamma,accepted,reason,pos_sigma_h,"
              "consistency_weight,consistency_reason,valid_anchor_count,position_mode,geom_ratio\n";
    bias_ << "t_ns,anchor_id,b_init,delta_b,b_total,s_cal,delta_s,s_total,"
              "P_bb,P_ss,observable_b,observable_s\n";
    init_ << "self_id,anchor_id,b_init,tau_init,sigma_b,sigma_tau,s_cal,k_cal,"
              "n,cond,residual_std,half_tau_diff,ok,site,date\n";

    // 表头立即落盘，便于运行中查看。
    range_.flush();
    bias_.flush();
    init_.flush();

    enabled_ = true;
    return true;
}

void UwbDebugLogger::writeRow_(std::ofstream &stream, const std::vector<double> &row) {
    if (!stream.is_open()) {
        return;
    }
    for (size_t i = 0; i < row.size(); ++i) {
        if (i > 0) {
            stream << ',';
        }
        stream << std::setprecision(12) << row[i];
    }
    stream << '\n';
    stream.flush();
}

void UwbDebugLogger::logRange(const std::vector<double> &row) {
    if (!enabled_) {
        return;
    }
    writeRow_(range_, row);
}

void UwbDebugLogger::logBias(const std::vector<double> &row) {
    if (!enabled_) {
        return;
    }
    writeRow_(bias_, row);
}

void UwbDebugLogger::logInit(const std::vector<double> &row) {
    if (!enabled_) {
        return;
    }
    writeRow_(init_, row);
}

void UwbDebugLogger::close() {
    if (range_.is_open()) {
        range_.flush();
        range_.close();
    }
    if (bias_.is_open()) {
        bias_.flush();
        bias_.close();
    }
    if (init_.is_open()) {
        init_.flush();
        init_.close();
    }
    enabled_ = false;
}
