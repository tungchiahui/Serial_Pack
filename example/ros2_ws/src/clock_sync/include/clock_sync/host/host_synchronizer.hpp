#pragma once

#include "clock_sync/common/sync_types.hpp"
#include "clock_sync/host/clock_sync_algorithm.hpp"

#include <optional>

namespace clock_sync
{

class HostSynchronizer
{
public:

    // 创建一轮时间同步请求
    std::optional<SyncRequest> make_request(uint64_t t1_host_ns);

    // 判断当前是否存在待处理请求
    bool has_pending_request() const;

    // 取消当前待处理请求
    void cancel_pending_request();

    // 处理 Remote 返回的同步响应
    bool handle_response(const SyncResponse& response,
                         uint64_t t4_host_ns);

    // 检查待处理请求是否超时
    bool check_timeout(uint64_t now_host_ns);

private:

    // 同步请求超时时间，单位 ns，暂定为 100ms
    static constexpr uint64_t REQUEST_TIMEOUT_NS = 100000000;

    // 下一轮同步请求的序列号
    uint32_t next_seq_ = 1;

    // 当前正在等待响应的请求
    std::optional<SyncRequest> pending_request_;

    // Host 时间同步算法
    ClockSyncAlgorithm algorithm_;
};

} // namespace clock_sync
