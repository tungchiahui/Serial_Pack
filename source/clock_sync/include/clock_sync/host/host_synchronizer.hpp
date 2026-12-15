#pragma once

#include "clock_sync/common/sync_types.hpp"
#include "clock_sync/host/clock_sync_algorithm.hpp"

#include <optional>
#include <chrono>
#include <mutex>

namespace clock_sync
{

// Host 时间同步状态
enum class SyncState
{
    Unsynchronized,
    OffsetSynced,
    DriftSynced,
    Expired
};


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

    // 获取当前 Remote 的启动标识
    std::optional<uint32_t> get_remote_boot_id() const;

    // 获取当前时钟模型（仅用于诊断，可能已经过期）
    std::optional<ClockModel> get_clock_model() const;

    // 获取当前时间同步状态
    SyncState get_sync_state(uint64_t now_host_ns) const;

    // 判断当前时钟模型是否可用
    bool is_synchronized(uint64_t now_host_ns) const;

    // 将 Remote 微秒时间戳转换为 Host 纳秒时间戳
    // 调用者必须确保数据属于当前 Remote 时钟纪元
    std::optional<uint64_t> to_host_ns(
        uint64_t remote_timestamp_us,
        uint64_t now_host_ns) const;

    // 将 Remote 微秒时间戳转换为 Host 单调时钟时间点
    std::optional<std::chrono::steady_clock::time_point>
    to_host_steady_time(
        uint64_t remote_timestamp_us,
        uint64_t now_host_ns) const;

    // 重置同步会话（保留序列号）
    void reset();

private:

    // 同步请求超时时间，单位 ns，暂定为 100ms
    static constexpr uint64_t REQUEST_TIMEOUT_NS = 100000000;

    // 保护所有同步会话状态及内部算法
    mutable std::mutex mutex_;

    // 下一轮同步请求的序列号
    uint32_t next_seq_ = 1;

    // 当前正在等待响应的请求
    std::optional<SyncRequest> pending_request_;

    // Host 时间同步算法
    ClockSyncAlgorithm algorithm_;

    // Remote 当前的时钟纪元标识
    std::optional<uint32_t> remote_boot_id_;

    // 时钟模型有效期，单位 ns，暂定为 10 秒
    static constexpr uint64_t MODEL_TIMEOUT_NS = 10000000000ULL;

    // 最近一次通过基础合法性检查的响应接收时间
    std::optional<uint64_t> last_accepted_t4_host_ns_;

    // 内部辅助函数，调用前必须已经持有互斥锁
    bool check_timeout_unlocked(uint64_t now_host_ns);
    SyncState get_sync_state_unlocked(uint64_t now_host_ns) const;

};

} // namespace clock_sync
