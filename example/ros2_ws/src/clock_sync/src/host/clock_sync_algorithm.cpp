#include "clock_sync/host/clock_sync_algorithm.hpp"
#include <limits>
#include <numeric> // 为了提供std::midpoint
#include <cmath>
#include <algorithm>
#include <ratio>
#include <utility>

namespace clock_sync
{

std::optional<SyncMeasurement> ClockSyncAlgorithm::calculate(const SyncResponse& response,uint64_t t4_host_ns)
{
    // 1us = 1000ns
    constexpr uint64_t NS_PER_US = 1000;

    // 后续需要使用 int64_t 进行有符号时间差计算
    // 记录 int64_t 所支持的最大的数值，但用uint64_t保存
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

    // 根据最新的历史样本估计候选时钟模型
    auto new_model = estimate_clock_model();

    // 只有成功估计出新模型时，才考虑更新
    if (new_model.has_value())
    {

        // 根据最新的历史样本估计候选时钟模型
        auto new_model = estimate_clock_model();

        if (new_model.has_value())
        {
            // 判断候选模型是否包含更新的有效测量信息
            bool is_newer =
                !clock_model_.has_value() ||
                new_model->latest_sample_host_ns >
                clock_model_->latest_sample_host_ns;

            // 判断模型是否发生退化
            bool is_not_degraded =
                !clock_model_.has_value() ||
                !clock_model_->drift_estimated ||
                new_model->drift_estimated;

            // 只有模型包含更新的测量信息，
            // 并且没有发生退化时，才允许更新
            if (is_newer && is_not_degraded)
            {
                clock_model_ = new_model;
            }
        }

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

// 清空历史同步样本和时钟模型
void ClockSyncAlgorithm::reset()
{
    samples_.clear();

    clock_model_.reset();
}


//======================================================
// 时钟模型估计
//======================================================

std::optional<ClockModel> ClockSyncAlgorithm::estimate_clock_model() const
{
    // 获取 RTT 滤波后的样本
    auto filtered_samples = get_filtered_samples();

    // 样本数量不足，暂时不建立时钟模型
    if (filtered_samples.size() < MIN_OFFSET_SAMPLES)
    {
        return std::nullopt;
    }

    constexpr fp64 NS_PER_SEC = 1000000000.0;

    //==================================================
    // 选择参考时间
    //==================================================

    // 选择最近加入且通过 RTT 滤波的样本作为参考
    const auto& reference = filtered_samples.back();

    int64_t remote_reference =
        static_cast<int64_t>(reference.remote_midpoint_ns);

    int64_t host_reference =
        static_cast<int64_t>(reference.host_midpoint_ns);

    // 将绝对纳秒时间戳转换为相对秒数
    auto relative_seconds = [](uint64_t timestamp,
                               int64_t reference_ns) -> fp64
    {
        // 先进行整数减法，再转换为浮点数
        int64_t delta_ns =
            static_cast<int64_t>(timestamp) - reference_ns;

        return static_cast<fp64>(delta_ns) / NS_PER_SEC;
    };

    //==================================================
    // 计算 x 和 y 的平均值
    //==================================================

    fp64 sum_x = 0.0;
    fp64 sum_y = 0.0;

    fp64 min_x = 0.0;
    fp64 max_x = 0.0;

    for (const auto& sample : filtered_samples)
    {
        fp64 x = relative_seconds(
            sample.remote_midpoint_ns, remote_reference);

        fp64 y = relative_seconds(
            sample.host_midpoint_ns, host_reference);

        sum_x += x;
        sum_y += y;

        // 记录 Remote 样本的时间范围
        min_x = std::min(min_x, x);
        max_x = std::max(max_x, x);
    }

    fp64 count =
        static_cast<fp64>(filtered_samples.size());

    fp64 mean_x = sum_x / count;
    fp64 mean_y = sum_y / count;

    //==================================================
    // 最小二乘法估计时钟速率比例
    //==================================================

    // 默认使用固定 Offset 模型
    fp64 a = 1.0;

    bool drift_estimated = false;

    // 判断是否满足 Drift 估计条件
    if (filtered_samples.size() >= MIN_DRIFT_SAMPLES &&
        max_x - min_x >= MIN_DRIFT_SPAN_SEC)
    {
        fp64 covariance = 0.0;
        fp64 variance = 0.0;

        for (const auto& sample : filtered_samples)
        {
            fp64 x = relative_seconds(
                sample.remote_midpoint_ns, remote_reference);

            fp64 y = relative_seconds(
                sample.host_midpoint_ns, host_reference);

            fp64 dx = x - mean_x;
            fp64 dy = y - mean_y;

            // 最小二乘法公式的分子
            covariance += dx * dy;

            // 最小二乘法公式的分母
            variance += dx * dx;
        }

        // 防止除以零
        if (variance > 0.0)
        {
            // 计算候选时钟速率比例
            fp64 candidate = covariance / variance;

            // 将频率偏差转换为 ppm
            fp64 drift_ppm =
                (candidate - 1.0) * 1000000.0;

            // 检查估计结果是否有效
            if (std::isfinite(candidate) &&
                std::abs(drift_ppm) <= MAX_DRIFT_PPM)
            {
                a = candidate;

                drift_estimated = true;
            }
        }
    }

    //==================================================
    // 计算拟合直线的截距
    //==================================================

    // y = ax + b
    fp64 b = mean_y - a * mean_x;

    // 将截距从秒转换为纳秒，并四舍五入
    fp64 correction = std::round(b * NS_PER_SEC);

    //==================================================
    // 检查参考时间修正值的范围
    //==================================================

    // 2^63，用于检查 int64_t 转换范围
    constexpr fp64 INT64_LIMIT = 0x1p63;

    if (!std::isfinite(correction) ||
        correction <= -INT64_LIMIT ||
        correction >= INT64_LIMIT)
    {
        return std::nullopt;
    }

    int64_t correction_ns =
        static_cast<int64_t>(correction);

    // 防止参考时间修正时出现负数或整数溢出
    if (correction_ns < -host_reference ||
        correction_ns >
        std::numeric_limits<int64_t>::max() - host_reference)
    {
        return std::nullopt;
    }

    //==================================================
    // 建立最终时钟模型
    //==================================================

    ClockModel model;

    model.remote_reference_ns =
        static_cast<uint64_t>(remote_reference);

    model.host_reference_ns =
        static_cast<uint64_t>(
            host_reference + correction_ns);

    model.rate_ratio = a;

    model.drift_estimated = drift_estimated;

    // 记录最近参与模型拟合的 Host 样本时间中点
    model.latest_sample_host_ns = reference.host_midpoint_ns;
    
    return model;
}

// 获取当前时钟模型
std::optional<ClockModel> ClockSyncAlgorithm::get_clock_model() const
{
    return clock_model_;
}


//======================================================
// Remote 时间戳转换为 Host 纳秒时间戳
//======================================================
std::optional<uint64_t> ClockSyncAlgorithm::to_host_ns(uint64_t remote_timestamp_us) const
{
    // 尚未建立时钟模型，无法进行时间转换
    if (!clock_model_.has_value())
    {
        return std::nullopt;
    }

    // 1us = 1000ns
    constexpr uint64_t NS_PER_US = 1000;

    // 允许参与计算的最大时间戳
    constexpr uint64_t MAX_TIMESTAMP_NS =
        static_cast<uint64_t>(
            std::numeric_limits<int64_t>::max());

    // 防止微秒转换为纳秒时发生溢出
    if (remote_timestamp_us > MAX_TIMESTAMP_NS / NS_PER_US)
    {
        return std::nullopt;
    }

    // 获取当前时钟模型
    const auto& model = *clock_model_;

    //==================================================
    // 计算 Remote 相对于参考时间的时间差
    //==================================================

    // 将 Remote 时间戳转换为 ns
    int64_t remote_ns =
        static_cast<int64_t>(
            remote_timestamp_us * NS_PER_US);

    // Remote 时间差 = Tr - R0
    int64_t remote_delta_ns =
        remote_ns -
        static_cast<int64_t>(model.remote_reference_ns);

    //==================================================
    // 进行时钟频率偏差补偿
    //==================================================

    // Host 时间差 = a * (Tr - R0)
    fp64 mapped_delta = std::round(
        model.rate_ratio *
        static_cast<fp64>(remote_delta_ns));

    //==================================================
    // 检查浮点数转换为整数时是否溢出
    //==================================================

    // 2^63
    constexpr fp64 INT64_LIMIT = 0x1p63;

    if (!std::isfinite(mapped_delta) ||
        mapped_delta <= -INT64_LIMIT ||
        mapped_delta >= INT64_LIMIT)
    {
        return std::nullopt;
    }

    int64_t host_delta_ns =
        static_cast<int64_t>(mapped_delta);

    int64_t host_reference_ns =
        static_cast<int64_t>(model.host_reference_ns);

    //==================================================
    // 检查最终 Host 时间戳的范围
    //==================================================

    // 防止结果为负数或者整数加法溢出
    if (host_delta_ns < -host_reference_ns ||
        host_delta_ns >
        std::numeric_limits<int64_t>::max() - host_reference_ns)
    {
        return std::nullopt;
    }

    // Th = H0 + a * (Tr - R0)
    return static_cast<uint64_t>(
        host_reference_ns + host_delta_ns);
}


//======================================================
// Remote 时间戳转换为 Host 单调时钟时间点
//======================================================
std::optional<std::chrono::steady_clock::time_point> ClockSyncAlgorithm::to_host_steady_time(uint64_t remote_timestamp_us) const
{
    // 调用纳秒时间戳转换接口
    auto host_ns = to_host_ns(remote_timestamp_us);

    // 转换失败
    if (!host_ns.has_value())
    {
        return std::nullopt;
    }

    // 简化类型名称
    using Clock = std::chrono::steady_clock;

    // 计算 steady_clock 每个计时单位对应多少纳秒
    using TickNs =
        std::ratio_divide<Clock::period, std::nano>;

    // 当前实现要求原生计时单位为整数纳秒
    static_assert(
        TickNs::den == 1,
        "steady_clock ticks must be whole nanoseconds");

    // 将纳秒转换为 steady_clock 原生计数值
    uint64_t ticks =
        host_ns.value() /
        static_cast<uint64_t>(TickNs::num);

    // 防止转换为原生计数类型时溢出
    if (!std::in_range<Clock::rep>(ticks))
    {
        return std::nullopt;
    }

    // 构造 Host 单调时钟时间点
    return Clock::time_point(
        Clock::duration(
            static_cast<Clock::rep>(ticks)));
}

} // namespace clock_sync
