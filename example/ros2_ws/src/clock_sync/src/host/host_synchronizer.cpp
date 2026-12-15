#include "clock_sync/host/host_synchronizer.hpp"
#include <limits>

namespace clock_sync
{

//======================================================
// 创建同步请求
//======================================================

std::optional<SyncRequest> HostSynchronizer::make_request(uint64_t t1_host_ns)
{
    std::lock_guard<std::mutex> lock(mutex_);

    // 如果上一轮请求还没有结束，则不创建新请求
    if (pending_request_.has_value())
    {
        return std::nullopt;
    }

    // 检查时间戳是否在模块 B 支持的范围内
    constexpr uint64_t MAX_TIMESTAMP_NS = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());

    if (t1_host_ns > MAX_TIMESTAMP_NS)
    {
        return std::nullopt;
    }

    // 创建同步请求
    SyncRequest request;

    // 分配当前序列号
    request.seq = next_seq_;

    // 记录 Host 发送时间 T1
    request.t1_host_ns = t1_host_ns;

    // 更新下一轮请求的序列号
    ++next_seq_;

    // 保存本轮待处理请求
    pending_request_ = request;

    // 将请求返回给外部通信层
    return request;
}

//======================================================
// 判断是否存在待处理请求
//======================================================

bool HostSynchronizer::has_pending_request() const
{
    std::lock_guard<std::mutex> lock(mutex_);

    return pending_request_.has_value();
}

//======================================================
// 取消当前待处理请求
//======================================================

void HostSynchronizer::cancel_pending_request()
{
    std::lock_guard<std::mutex> lock(mutex_);

    pending_request_.reset();
}


//======================================================
// 检查同步请求是否超时
//======================================================

bool HostSynchronizer::check_timeout(uint64_t now_host_ns)
{
    std::lock_guard<std::mutex> lock(mutex_);

    return check_timeout_unlocked(now_host_ns);
}

bool HostSynchronizer::check_timeout_unlocked(uint64_t now_host_ns)
{
    // 当前没有待处理请求
    if (!pending_request_.has_value())
    {
        return false;
    }

    // 检查时间戳范围
    constexpr uint64_t MAX_TIMESTAMP_NS =
        static_cast<uint64_t>(
            std::numeric_limits<int64_t>::max());

    if (now_host_ns > MAX_TIMESTAMP_NS)
    {
        return false;
    }

    // 获取本轮请求的发送时间
    uint64_t t1 = pending_request_->t1_host_ns;

    // 防止无符号整数减法发生回绕
    if (now_host_ns < t1)
    {
        return false;
    }

    // 计算当前已经等待的时间
    uint64_t elapsed_ns = now_host_ns - t1;

    // 判断是否达到超时时间
    if (elapsed_ns >= REQUEST_TIMEOUT_NS)
    {
        // 清除已经超时的请求
        pending_request_.reset();

        return true;
    }

    return false;
}


//======================================================
// 处理 Remote 返回的同步响应
//======================================================

bool HostSynchronizer::handle_response(const SyncResponse& response,uint64_t t4_host_ns)
{
    std::lock_guard<std::mutex> lock(mutex_);

    // 当前没有待处理请求，拒绝响应
    if (!pending_request_.has_value())
    {
        return false;
    }

    // 检查响应序列号是否一致
    if (response.seq != pending_request_->seq)
    {
        return false;
    }

    // 检查 Remote 返回的 T1 是否一致
    if (response.t1_host_ns != pending_request_->t1_host_ns)
    {
        return false;
    }

    // 检查 T4 是否在支持的时间戳范围内
    constexpr uint64_t MAX_TIMESTAMP_NS = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());

    if (t4_host_ns > MAX_TIMESTAMP_NS)
    {
        return false;
    }

    // T4 不应该早于 T1
    if (t4_host_ns < pending_request_->t1_host_ns)
    {
        return false;
    }

    // 检查响应到达时，请求是否已经超时
    if (check_timeout_unlocked(t4_host_ns))
    {
        return false;
    }


    // 响应匹配成功，结束本轮同步请求
    pending_request_.reset();

    // 防止跨轮次的 Host 时间发生倒退
    if (last_accepted_t4_host_ns_.has_value() &&
        t4_host_ns < last_accepted_t4_host_ns_.value())
    {
        return false;
    }

    //======================================================
    // 检查 Remote 时钟纪元
    //======================================================

    if (!remote_boot_id_.has_value())
    {
        remote_boot_id_ = response.boot_id;
    }
    else if (remote_boot_id_.value() != response.boot_id)
    {
        // Remote 重启，清除旧纪元数据
        algorithm_.reset();

        last_accepted_t4_host_ns_.reset();

        remote_boot_id_ = response.boot_id;
    }

    //======================================================
    // 检查旧模型及历史样本是否已经失效
    //======================================================

    // 检查模型是否过期
    bool model_expired =
        get_sync_state_unlocked(t4_host_ns) == SyncState::Expired;

    // 检查同步样本是否长时间中断
    bool sample_gap_expired =
        last_accepted_t4_host_ns_.has_value() &&
        t4_host_ns - last_accepted_t4_host_ns_.value()
            >= MODEL_TIMEOUT_NS;

    // 如果模型过期，或者同步样本长时间中断，
    // 则清空旧数据，重新建立时钟模型
    if (model_expired || sample_gap_expired)
    {
        algorithm_.reset();

        last_accepted_t4_host_ns_.reset();
    }

    //======================================================
    // 将同步样本交给时间同步算法
    //======================================================

    if (!algorithm_.add_sample(response, t4_host_ns))
    {
        return false;
    }

    // 记录最近一次成功接收的基础合法样本时间
    last_accepted_t4_host_ns_ = t4_host_ns;

    return true;


}

// 获取当前 Remote 的启动标识
std::optional<uint32_t>
HostSynchronizer::get_remote_boot_id() const
{
    std::lock_guard<std::mutex> lock(mutex_);

    return remote_boot_id_;
}

// 获取当前时钟模型
std::optional<ClockModel>
HostSynchronizer::get_clock_model() const
{
    std::lock_guard<std::mutex> lock(mutex_);

    return algorithm_.get_clock_model();
}


//======================================================
// 获取当前时间同步状态
//======================================================

SyncState HostSynchronizer::get_sync_state(
    uint64_t now_host_ns) const
{
    std::lock_guard<std::mutex> lock(mutex_);

    return get_sync_state_unlocked(now_host_ns);
}

SyncState HostSynchronizer::get_sync_state_unlocked(
    uint64_t now_host_ns) const
{
    // 获取当前时钟模型
    auto model = algorithm_.get_clock_model();

    // 尚未建立时钟模型
    if (!model.has_value())
    {
        return SyncState::Unsynchronized;
    }

    constexpr uint64_t MAX_TIMESTAMP_NS =
        static_cast<uint64_t>(
            std::numeric_limits<int64_t>::max());

    // 检查 Host 当前时间是否合法
    if (now_host_ns > MAX_TIMESTAMP_NS ||
        now_host_ns < model->latest_sample_host_ns)
    {
        return SyncState::Expired;
    }

    // 计算距离最后一次有效采样经过的时间
    uint64_t elapsed_ns =
        now_host_ns - model->latest_sample_host_ns;

    // 检查时钟模型是否过期
    if (elapsed_ns >= MODEL_TIMEOUT_NS)
    {
        return SyncState::Expired;
    }

    // 已经完成 Drift 估计
    if (model->drift_estimated)
    {
        return SyncState::DriftSynced;
    }

    // 已经建立固定 Offset 模型
    return SyncState::OffsetSynced;
}

//======================================================
// 判断当前时钟模型是否可用
//======================================================

bool HostSynchronizer::is_synchronized(
    uint64_t now_host_ns) const
{
    SyncState state = get_sync_state(now_host_ns);

    return state == SyncState::OffsetSynced ||
           state == SyncState::DriftSynced;
}

//======================================================
// Remote 时间戳转换为 Host 纳秒时间戳
//======================================================

std::optional<uint64_t> HostSynchronizer::to_host_ns(
    uint64_t remote_timestamp_us,
    uint64_t now_host_ns) const
{
    std::lock_guard<std::mutex> lock(mutex_);

    SyncState state = get_sync_state_unlocked(now_host_ns);
    if (state != SyncState::OffsetSynced &&
        state != SyncState::DriftSynced)
    {
        return std::nullopt;
    }

    return algorithm_.to_host_ns(remote_timestamp_us);
}

//======================================================
// Remote 时间戳转换为 Host 单调时钟时间点
//======================================================

std::optional<std::chrono::steady_clock::time_point>
HostSynchronizer::to_host_steady_time(
    uint64_t remote_timestamp_us,
    uint64_t now_host_ns) const
{
    std::lock_guard<std::mutex> lock(mutex_);

    SyncState state = get_sync_state_unlocked(now_host_ns);
    if (state != SyncState::OffsetSynced &&
        state != SyncState::DriftSynced)
    {
        return std::nullopt;
    }

    return algorithm_.to_host_steady_time(remote_timestamp_us);
}

//======================================================
// 重置整个 Host 时间同步会话
//======================================================

void HostSynchronizer::reset()
{
    std::lock_guard<std::mutex> lock(mutex_);

    pending_request_.reset();
    remote_boot_id_.reset();
    last_accepted_t4_host_ns_.reset();
    algorithm_.reset();

    // 保留 next_seq_，避免旧响应与新请求发生匹配
}

} // namespace clock_sync
