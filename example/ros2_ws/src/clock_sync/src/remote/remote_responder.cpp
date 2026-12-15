#include "clock_sync/remote/remote_responder.hpp"
#include <limits>

namespace clock_sync
{

//======================================================
// 初始化 Remote 时钟纪元
//======================================================

RemoteResponder::RemoteResponder(uint32_t boot_id)
    : boot_id_(boot_id)
{
}

//======================================================
// 获取当前启动标识
//======================================================

uint32_t RemoteResponder::get_boot_id() const
{
    return boot_id_;
}

//======================================================
// 构造同步响应
//======================================================

bool RemoteResponder::make_response(
    const SyncRequest& request,
    uint64_t t2_remote_us,
    uint64_t t3_remote_us,
    SyncResponse& response) const
{
    // 1us = 1000ns
    constexpr uint64_t NS_PER_US = 1000;

    // Host 算法支持的最大纳秒时间戳
    constexpr uint64_t MAX_TIMESTAMP_NS = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());

    // 检查 Remote 时间戳范围
    if (t2_remote_us > MAX_TIMESTAMP_NS / NS_PER_US ||
        t3_remote_us > MAX_TIMESTAMP_NS / NS_PER_US)
    {
        return false;
    }

    // 发送时间不能早于接收时间
    if (t3_remote_us < t2_remote_us)
    {
        return false;
    }

    // 原样返回请求序列号
    response.seq = request.seq;

    // 当前 Remote 时钟纪元
    response.boot_id = boot_id_;

    // 原样返回 Host 发送时间
    response.t1_host_ns = request.t1_host_ns;

    // Remote 接收请求的时间
    response.t2_remote_us = t2_remote_us;

    // Remote 发送响应的时间
    response.t3_remote_us = t3_remote_us;

    return true;
}

} // namespace clock_sync
