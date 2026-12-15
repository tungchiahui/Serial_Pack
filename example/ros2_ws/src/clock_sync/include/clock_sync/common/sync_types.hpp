#pragma once

#include "clock_sync/common/struct_typedef.h"

namespace clock_sync
{

// Host -> Remote
struct SyncRequest
{
    uint32_t seq = 0;

    // T1：Host 发送请求的时间，单位 ns
    uint64_t t1_host_ns = 0;
};

// Remote -> Host
struct SyncResponse
{
    // 序列
    uint32_t seq = 0;

    // Remote 本次启动的标识
    uint32_t boot_id = 0;

    // T1：原样返回 Host 的发送时间
    uint64_t t1_host_ns = 0;

    // T2：Remote 接收请求的时间，单位 us
    uint64_t t2_remote_us = 0;

    // T3：Remote 发送回复的时间，单位 us
    uint64_t t3_remote_us = 0;
};

} // namespace clock_sync
