#pragma once

#include "clock_sync/common/sync_types.hpp"
#include <optional>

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
    std::optional<SyncMeasurement> calculate(const SyncResponse& response,uint64_t t4_host_ns);
};

} // namespace clock_sync
