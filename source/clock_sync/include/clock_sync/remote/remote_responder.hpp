#pragma once
#include "clock_sync/common/sync_types.hpp"

namespace clock_sync
{

//======================================================
// 平台适配函数（Weak Functions）
// 用户可以在自己的工程中实现同名强函数
//======================================================

// 生成 Remote 当前时钟纪元的启动标识
bool remote_generate_boot_id(uint32_t& boot_id);

// 获取 Remote 当前64位单调时钟，单位 us
bool remote_get_monotonic_time_us(uint64_t& timestamp_us);

// 对同步响应进行协议编码并提交发送
bool remote_send_response(const SyncResponse& response);


//======================================================
// Remote 时间同步应答器
//======================================================

class RemoteResponder
{
public:

    // 默认构造，需要调用 init() 完成初始化
    RemoteResponder() = default;

    // 显式构造，由外部提供 boot_id
    explicit RemoteResponder(uint32_t boot_id);

    // 调用平台弱函数生成 boot_id
    bool init();

    // 判断是否已经完成初始化
    bool is_initialized() const;

    // 获取当前启动标识
    uint32_t get_boot_id() const;

// 显式接口：外部提供 T2、T3，构造并发送同步响应
bool make_response(
    const SyncRequest& request,
    uint64_t t2_remote_us,
    uint64_t t3_remote_us) const;

// 自动接口：外部提供 T2，自动采集 T3 并发送同步响应
bool make_response(
    const SyncRequest& request,
    uint64_t t2_remote_us) const;

private:

    // 当前时钟纪元的标识
    uint32_t boot_id_ = 0;

    // 是否已经完成初始化
    bool initialized_ = false;
};

} // namespace clock_sync
