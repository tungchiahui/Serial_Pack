#pragma once

#include "clock_sync/common/sync_types.hpp"

namespace clock_sync
{

class RemoteResponder
{
public:

    // 初始化 Remote 当前的时钟纪元标识
    explicit RemoteResponder(uint32_t boot_id);

    // 获取当前启动标识
    uint32_t get_boot_id() const;

    // 根据同步请求构造同步响应
    bool make_response(
        const SyncRequest& request,
        uint64_t t2_remote_us,
        uint64_t t3_remote_us,
        SyncResponse& response) const;

private:

    // 当前时钟纪元的标识，运行期间保持不变
    const uint32_t boot_id_;
};

} // namespace clock_sync
