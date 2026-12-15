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



//======================================================
// 添加同步样本
//======================================================

bool ClockSyncAlgorithm::add_sample(const SyncResponse& response,uint64_t t4_host_ns)
{
    // 调用四时间戳计算函数
    auto measurement = calculate(response, t4_host_ns);

    // 如果本轮时间戳不合法，则不保存(返回了std::nullopt)
    if (!measurement.has_value())
    {
        return false;
    }

    // 将最新的同步样本添加到队列末尾
    samples_.push_back(measurement.value());

    // 如果超过最大样本数量，则删除最早的样本
    if (samples_.size() > MAX_SAMPLES)
    {
        samples_.pop_front();
    }

    return true;
}


//======================================================
// RTT 滤波
//======================================================

std::vector<SyncMeasurement> ClockSyncAlgorithm::get_filtered_samples() const
{
    // 用于保存通过筛选的样本
    std::vector<SyncMeasurement> filtered_samples;

    // 没有历史样本时，直接返回空容器
    if (samples_.empty())
    {
        return filtered_samples;
    }

    //==================================================
    // 寻找最小 RTT
    //==================================================

    uint64_t min_rtt_ns = samples_.front().rtt_ns;

    for (const auto& sample : samples_)
    {
        if (sample.rtt_ns < min_rtt_ns)
        {
            min_rtt_ns = sample.rtt_ns;
        }
    }

    //==================================================
    // 筛选低 RTT 样本
    //==================================================

    for (const auto& sample : samples_)
    {
        // RTT 与最小 RTT 的差值不能超过容许偏差
        if (sample.rtt_ns - min_rtt_ns <= RTT_TOLERANCE_NS)
        {
            filtered_samples.push_back(sample);
        }
    }

    return filtered_samples;
}

// 获取当前历史样本数量
std::size_t ClockSyncAlgorithm::get_sample_count() const
{
    return samples_.size();
}

// 清空历史同步样本
void ClockSyncAlgorithm::reset()
{
    samples_.clear();
}


} // namespace clock_sync
