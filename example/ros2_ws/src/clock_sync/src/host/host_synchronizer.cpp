#include "clock_sync/host/host_synchronizer.hpp"
#include <limits>

namespace clock_sync
{

//======================================================
// 创建同步请求
//======================================================

std::optional<SyncRequest> HostSynchronizer::make_request(uint64_t t1_host_ns)
{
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
    return pending_request_.has_value();
}

//======================================================
// 取消当前待处理请求
//======================================================

void HostSynchronizer::cancel_pending_request()
{
    pending_request_.reset();
}

} // namespace clock_sync
