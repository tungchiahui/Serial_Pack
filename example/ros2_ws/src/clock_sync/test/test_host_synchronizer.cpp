#include "clock_sync/host/host_synchronizer.hpp"

#include <atomic>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <thread>

using namespace clock_sync;

#define CHECK(expr) do { if (!(expr)) { \
    std::cerr << "Check failed at line " << __LINE__ << ": " << #expr << '\n'; \
    std::abort(); \
} } while (false)

// 使用确定性的时间戳，模拟一轮双向通信
static void exchange(HostSynchronizer& host, uint64_t h, uint64_t r,
                     uint32_t boot = 7, uint64_t rtt = 2000000)
{
    auto req = host.make_request(h - rtt / 2);
    CHECK(req.has_value());
    SyncResponse res;
    res.seq = req->seq;
    res.t1_host_ns = req->t1_host_ns;
    res.boot_id = boot;
    res.t2_remote_us = r;
    res.t3_remote_us = r;
    CHECK(host.handle_response(res, h + rtt / 2));
}

int main()
{
    HostSynchronizer host;
    CHECK(!host.to_host_ns(900000, 1000000000));
    CHECK(!host.to_host_steady_time(900000, 1000000000));

    auto req = host.make_request(100000000);
    CHECK(req.has_value());
    CHECK(!host.make_request(110000000));
    SyncResponse res;
    res.seq = req->seq + 1;
    res.t1_host_ns = req->t1_host_ns;
    CHECK(!host.handle_response(res, 110000000));
    CHECK(host.has_pending_request());
    CHECK(!host.check_timeout(199999999));
    CHECK(host.check_timeout(200000000));
    CHECK(!host.has_pending_request());

    for (uint64_t i = 0; i < 3; ++i)
        exchange(host, 1000000000ULL + i * 2000000000ULL,
                 900000ULL + i * 2000000ULL);

    CHECK(host.get_sync_state(5001000000ULL) == SyncState::OffsetSynced);
    CHECK(host.to_host_ns(4900000, 5001000000ULL) == 5000000000ULL);
    auto tp = host.to_host_steady_time(4900000, 5001000000ULL);
    CHECK(tp.has_value());
    CHECK(std::chrono::duration_cast<std::chrono::nanoseconds>(
        tp->time_since_epoch()).count() == 5000000000LL);
    CHECK(!host.to_host_ns(std::numeric_limits<uint64_t>::max(), 5001000000ULL));

    // 高 RTT 样本不刷新已有模型的有效期
    for (uint64_t i = 0; i < 4; ++i)
        exchange(host, 7000000000ULL + i * 2000000000ULL,
                 6900000ULL + i * 2000000ULL, 7, 20000000);
    CHECK(host.get_clock_model()->latest_sample_host_ns == 5000000000ULL);
    CHECK(host.is_synchronized(14999999999ULL));
    CHECK(host.get_sync_state(15000000000ULL) == SyncState::Expired);
    CHECK(!host.to_host_ns(4900000, 15000000000ULL));
    CHECK(!host.to_host_steady_time(4900000, 15000000000ULL));

    // 过期后重新建立 Offset 模型
    for (uint64_t i = 0; i < 3; ++i)
        exchange(host, 15200000000ULL + i * 2000000000ULL,
                 15100000ULL + i * 2000000ULL);
    CHECK(host.is_synchronized(19201000000ULL));

    // Remote 重启，旧模型立即失效
    exchange(host, 21200000000ULL, 100000, 8);
    CHECK(host.get_remote_boot_id() == 8U);
    CHECK(!host.get_clock_model());
    CHECK(!host.to_host_ns(100000, 21201000000ULL));

    // 并发读写：同步数据、模型查询和重置
    HostSynchronizer concurrent;
    std::atomic<bool> done = false;
    std::thread reader([&] {
        do {
            concurrent.get_clock_model();
            concurrent.get_remote_boot_id();
            concurrent.has_pending_request();
            concurrent.is_synchronized(100000000000ULL);
            concurrent.to_host_ns(900000, 100000000000ULL);
            concurrent.to_host_steady_time(900000, 100000000000ULL);
        } while (!done.load());
    });
    for (uint64_t i = 0; i < 100; ++i) {
        concurrent.reset();
        for (uint64_t j = 0; j < 3; ++j) {
            uint64_t h = 1000000000ULL + (i * 3 + j) * 2000000000ULL;
            exchange(concurrent, h, h / 1000 - 100000);
        }
    }
    done.store(true);
    reader.join();

    // 60 秒跨度后建立 Drift 模型
    HostSynchronizer drift;
    for (uint64_t i = 0; i <= 30; ++i)
        exchange(drift, 1000000000ULL + i * 2000000000ULL,
                 900000ULL + i * 2000000ULL);
    CHECK(drift.get_sync_state(61001000000ULL) == SyncState::DriftSynced);

    req = drift.make_request(62000000000ULL);
    CHECK(req.has_value());
    drift.reset();
    CHECK(!drift.has_pending_request());
    CHECK(!drift.get_remote_boot_id());
    CHECK(!drift.get_clock_model());
    CHECK(drift.get_sync_state(62000000000ULL) == SyncState::Unsynchronized);
    auto next = drift.make_request(63000000000ULL);
    CHECK(next.has_value());
    CHECK(next->seq == req->seq + 1);
    res.seq = req->seq;
    res.t1_host_ns = req->t1_host_ns;
    CHECK(!drift.handle_response(res, 63001000000ULL));
    CHECK(drift.has_pending_request());
    std::cout << "HostSynchronizer tests passed!\n";
}
