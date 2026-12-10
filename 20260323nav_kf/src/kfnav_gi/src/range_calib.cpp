#include "range_calib.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace {

std::string trim(const std::string &s) {
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) {
        return "";
    }
    const auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

std::vector<std::string> splitCsv(const std::string &line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
        out.push_back(trim(tok));
    }
    return out;
}

double toDouble(const std::string &s, double fallback) {
    try {
        return std::stod(s);
    } catch (...) {
        return fallback;
    }
}

int toInt(const std::string &s, int fallback) {
    try {
        return std::stoi(s);
    } catch (...) {
        return fallback;
    }
}

double median(std::vector<double> v) {
    if (v.empty()) {
        return 0.0;
    }
    std::sort(v.begin(), v.end());
    const size_t n = v.size();
    return (n % 2 == 1) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

} // namespace

bool RangeCalibTable::loadCsv(const std::string &path, int self_id, std::string *message) {
    if (path.empty()) {
        if (message) {
            *message = "calib path is empty";
        }
        return false;
    }

    std::ifstream in(path);
    if (!in.is_open()) {
        if (message) {
            *message = "cannot open " + path;
        }
        return false;
    }

    std::vector<double> taus;
    std::vector<double> sigma_taus;
    size_t rows = 0;
    std::string line;
    while (std::getline(in, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#') {
            continue;
        }
        if (line.find("self_id") != std::string::npos) {
            continue; // header
        }
        const auto f = splitCsv(line);
        if (f.size() < 10) {
            continue;
        }
        const int sid = toInt(f[0], -1);
        const int aid = toInt(f[1], -1);
        if (sid != self_id || aid < 0) {
            continue;
        }
        RangeCalib cal;
        cal.self_id = sid;
        cal.anchor_id = aid;
        cal.b_init = toDouble(f[2], 0.0);
        const double tau = toDouble(f[3], 0.0);
        cal.sigma_b = toDouble(f[4], 0.5);
        const double sigma_tau = toDouble(f[5], 0.0);
        cal.s_cal = toDouble(f[6], 1.0);
        cal.k_cal = toDouble(f[7], 0.0);
        cal.d_min = toDouble(f[8], 1.0);
        cal.d_max = toDouble(f[9], 300.0);
        // 可选几何项：旧 CSV 没有这三列时保持 0，行为不变。
        if (f.size() >= 15) {
            cal.dp_n = toDouble(f[12], 0.0);
            cal.dp_e = toDouble(f[13], 0.0);
            cal.dp_d = toDouble(f[14], 0.0);
        }
        if (!(cal.s_cal > 1e-6)) {
            cal.s_cal = 1.0;
        }
        table_[{sid, aid}] = cal;
        taus.push_back(tau);
        sigma_taus.push_back(sigma_tau);
        ++rows;
    }

    if (rows == 0) {
        if (message) {
            *message = "no rows for self_id " + std::to_string(self_id);
        }
        return false;
    }

    tau_ = median(taus);
    sigma_tau_ = median(sigma_taus);
    has_tau_ = true;
    if (message) {
        *message = "loaded " + std::to_string(rows) + " rows, tau=" + std::to_string(tau_);
    }
    return true;
}

const RangeCalib *RangeCalibTable::find(int self_id, int anchor_id) const {
    const auto it = table_.find({self_id, anchor_id});
    return (it == table_.end()) ? nullptr : &it->second;
}

void RangeCalibTable::upsert(const RangeCalib &cal) {
    table_[{cal.self_id, cal.anchor_id}] = cal;
}

void RangeCalibTable::setTau(double tau, double sigma_tau) {
    tau_ = tau;
    sigma_tau_ = sigma_tau;
    has_tau_ = true;
}

std::vector<RangeCalib> RangeCalibTable::entries() const {
    std::vector<RangeCalib> out;
    out.reserve(table_.size());
    for (const auto &kv : table_) {
        out.push_back(kv.second);
    }
    return out;
}

bool RangeCalibTable::writeCsv(const std::string &path, int self_id,
                               const std::string &site, const std::string &date) const {
    if (path.empty()) {
        return false;
    }
    std::ofstream out(path);
    if (!out.is_open()) {
        return false;
    }

    std::string date_str = date;
    if (date_str.empty()) {
        std::time_t now = std::time(nullptr);
        std::tm tm_now{};
        localtime_r(&now, &tm_now);
        char buf[32];
        std::strftime(buf, sizeof(buf), "%Y-%m-%d", &tm_now);
        date_str = buf;
    }

    out << "self_id,anchor_id,b_init,tau_init,sigma_b,sigma_tau,s_cal,k_cal,d_min,d_max,site,date,dp_n,dp_e,dp_d\n";
    out << std::setprecision(9);
    for (const auto &cal : entries()) {
        if (cal.self_id != self_id) {
            continue;
        }
        out << cal.self_id << ','
            << cal.anchor_id << ','
            << cal.b_init << ','
            << tau_ << ','
            << cal.sigma_b << ','
            << sigma_tau_ << ','
            << cal.s_cal << ','
            << cal.k_cal << ','
            << cal.d_min << ','
            << cal.d_max << ','
            << site << ','
            << date_str << ','
            << cal.dp_n << ','
            << cal.dp_e << ','
            << cal.dp_d << '\n';
    }
    return true;
}
