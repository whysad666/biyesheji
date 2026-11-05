#pragma once

#include <fstream>
#include <string>
#include <vector>

/**
 * @brief UWB 补偿调试日志。
 *
 * Phase 1 只提供骨架，不参与导航逻辑；uwb_debug_dir 为空时完全不创建文件。
 * 三个 CSV 的列顺序在实现文件里固定，Phase 2+ 可直接调用 logRange/logBias/logInit。
 */
class UwbDebugLogger {
public:
    UwbDebugLogger() = default;
    ~UwbDebugLogger();

    // dir 必须已存在；prefix 用于区分架次/配置。
    bool open(const std::string &dir, const std::string &prefix);

    bool enabled() const { return enabled_; }

    void logRange(const std::vector<double> &row);
    void logBias(const std::vector<double> &row);
    void logInit(const std::vector<double> &row);

    void close();

private:
    void writeRow_(std::ofstream &stream, const std::vector<double> &row);

    std::ofstream range_;
    std::ofstream bias_;
    std::ofstream init_;
    bool enabled_ = false;
};
