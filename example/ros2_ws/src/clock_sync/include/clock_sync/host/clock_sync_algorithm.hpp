#pragma once

#include "clock_sync/common/sync_types.hpp"
#include <optional>
#include <vector>
#include <deque>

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

private:

    // 最大历史样本数量
    static constexpr std::size_t MAX_SAMPLES = 128;

    // RTT 容许偏差，单位 ns，暂定为 1ms
    static constexpr uint64_t RTT_TOLERANCE_NS = 1000000;

    // 历史同步样本队列
    std::deque<SyncMeasurement> samples_;
};

} // namespace clock_sync
