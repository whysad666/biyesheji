#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "range_types.h"

/**
 * @brief 按 (self_id, anchor_id) 查询的 UWB 标定表。
 *
 * CSV 列：
 *   self_id,anchor_id,b_init,tau_init,sigma_b,sigma_tau,s_cal,k_cal,d_min,d_max,site,date
 *
 * tau_init 列仅为旧 CSV 格式兼容保留；当前 s/b 模型不估计 τ，解算时恒用 0
 * （加载后由 kfnav 显式 setTau(0,0)）。
 */
class RangeCalibTable {
public:
    bool loadCsv(const std::string &path, int self_id, std::string *message = nullptr);

    const RangeCalib *find(int self_id, int anchor_id) const;

    void upsert(const RangeCalib &cal);
    void setTau(double tau, double sigma_tau);

    double tau() const { return tau_; }
    double sigmaTau() const { return sigma_tau_; }
    bool hasTau() const { return has_tau_; }
    size_t size() const { return table_.size(); }

    std::vector<RangeCalib> entries() const;

    bool writeCsv(const std::string &path, int self_id,
                  const std::string &site = "",
                  const std::string &date = "") const;

private:
    std::map<std::pair<int, int>, RangeCalib> table_;
    double tau_ = 0.0;
    double sigma_tau_ = 0.0;
    bool has_tau_ = false;
};
