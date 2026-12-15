#include "clock_sync/host/clock_sync_algorithm.hpp"
#include <limits>
#include <numeric> // 为了提供std::midpoint

namespace clock_sync
{

std::optional<SyncMeasurement> ClockSyncAlgorithm::calculate(const SyncResponse& response,uint64_t t4_host_ns)
{
    // 1us = 1000ns
    constexpr uint64_t NS_PER_US = 1000;

    // 后续需要使用 int64_t 进行有符号时间差计算
    // 记录最大的 uint64_t 数值
    constexpr uint64_t MAX_TIMESTAMP_NS = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());

    //==================================================
    // 检查时间戳范围，防止乘法和类型转换溢出
    //==================================================

    if (response.t1_host_ns > MAX_TIMESTAMP_NS ||
        t4_host_ns > MAX_TIMESTAMP_NS ||
        response.t2_remote_us > MAX_TIMESTAMP_NS / NS_PER_US ||
        response.t3_remote_us > MAX_TIMESTAMP_NS / NS_PER_US)
    {
        return std::nullopt;
    }

    //==================================================
    // 将四个时间戳统一转换为 ns
    //==================================================

    int64_t t1 = static_cast<int64_t>(response.t1_host_ns);

    int64_t t2 = static_cast<int64_t>(response.t2_remote_us * NS_PER_US);

    int64_t t3 = static_cast<int64_t>(response.t3_remote_us * NS_PER_US);

    int64_t t4 = static_cast<int64_t>(t4_host_ns);

    //==================================================
    // 检查同一时钟域内的时间先后顺序
    //==================================================

    // host 发出请求的时间不能比收到响应的时间快
    // remote 接收到请求的时间不能比发送响应的时间快
    if (t4 < t1 || t3 < t2)
    {
        return std::nullopt;
    }

    //==================================================
    // 计算两端经过的时间
    //==================================================

    // Host 从发出请求到收到回复的总时间
    int64_t host_elapsed = t4 - t1;

    // Remote 从收到请求到发送回复的处理时间
    int64_t remote_elapsed = t3 - t2;

    // 拒绝计算结果为负 RTT 的样本（因为host的elapsed时间就包含remote的elapsed的时间了，不可能更小）
    if (host_elapsed < remote_elapsed)
    {
        return std::nullopt;
    }

    //==================================================
    // 计算单轮同步结果
    //==================================================

    SyncMeasurement measurement;

    // Offset = ((T1 - T2) + (T4 - T3)) / 2
    measurement.offset_ns = std::midpoint(t1 - t2, t4 - t3);

    // RTT = (T4 - T1) - (T3 - T2)
    measurement.rtt_ns = static_cast<uint64_t>(host_elapsed - remote_elapsed);

    // Host 时间中点
    measurement.host_midpoint_ns = static_cast<uint64_t>(std::midpoint(t1, t4));

    // Remote 时间中点
    measurement.remote_midpoint_ns = static_cast<uint64_t>(std::midpoint(t2, t3));

    return measurement;
}

} // namespace clock_sync
