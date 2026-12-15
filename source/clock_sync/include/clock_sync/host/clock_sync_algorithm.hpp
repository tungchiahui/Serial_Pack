#pragma once

#include "clock_sync/common/sync_types.hpp"
#include <optional>
#include <vector>
#include <deque>
#include <cstddef> // 为了提供std::size_t
#include <chrono>

namespace clock_sync
{

// 单轮时间同步测量结果
struct SyncMeasurement
{
    // Host 与 Remote 的时间偏差，单位 ns
    int64_t offset_ns = 0;

    // 扣除 Remote 处理时间后的往返延迟，单位 ns
    uint64_t rtt_ns = 0;

    // Host 本轮同步的时间中点，单位 ns
    uint64_t host_midpoint_ns = 0;

    // Remote 本轮同步的时间中点，单位 ns
    uint64_t remote_midpoint_ns = 0;
};

// 时钟同步模型
struct ClockModel
{
    // Remote 参考时间，单位 ns
    uint64_t remote_reference_ns = 0;

    // 对应的 Host 参考时间，单位 ns
    uint64_t host_reference_ns = 0;

    // Host 与 Remote 的时钟速率比例
    fp64 rate_ratio = 1.0;

    // 是否已经完成时钟频率偏差估计
    bool drift_estimated = false;

    // 最近参与模型拟合的 Host 样本时间中点，单位 ns
    uint64_t latest_sample_host_ns = 0;
};

class ClockSyncAlgorithm
{
public:

    // 计算单轮四时间戳的同步结果
    static std::optional<SyncMeasurement> calculate(const SyncResponse& response,uint64_t t4_host_ns);

    // 计算并添加一轮同步样本
    bool add_sample(const SyncResponse& response,uint64_t t4_host_ns);

    // 获取经过 RTT 筛选后的样本
    std::vector<SyncMeasurement> get_filtered_samples() const;

    // 获取当前缓存的样本数量
    std::size_t get_sample_count() const;

    // 重置时间同步算法
    void reset();

    // 获取当前时钟模型
    std::optional<ClockModel> get_clock_model() const;

    // 将 Remote 微秒时间戳转换为 Host 纳秒时间戳
    std::optional<uint64_t> to_host_ns(uint64_t remote_timestamp_us) const;

    // 将 Remote 微秒时间戳转换为 Host 单调时钟时间点
    std::optional<std::chrono::steady_clock::time_point> to_host_steady_time(uint64_t remote_timestamp_us) const;

private:

    // 最大历史样本数量
    static constexpr std::size_t MAX_SAMPLES = 128;

    // RTT 容许偏差，单位 ns，暂定为 1ms
    static constexpr uint64_t RTT_TOLERANCE_NS = 1000000;

    // 历史同步样本队列
    std::deque<SyncMeasurement> samples_;

    // 建立固定 Offset 模型所需的最少样本数
    static constexpr std::size_t MIN_OFFSET_SAMPLES = 3;

    // 估计 Drift 所需的最少样本数
    static constexpr std::size_t MIN_DRIFT_SAMPLES = 8;

    // 估计 Drift 所需的最小时间跨度，单位 s
    static constexpr fp64 MIN_DRIFT_SPAN_SEC = 60.0;

    // 允许的最大绝对频率偏差，单位 ppm
    static constexpr fp64 MAX_DRIFT_PPM = 500.0;

    // 当前时钟模型
    std::optional<ClockModel> clock_model_;

    // 根据历史样本估计时钟模型
    std::optional<ClockModel> estimate_clock_model() const;
};

} // namespace clock_sync
