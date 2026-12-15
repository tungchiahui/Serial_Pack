# clock_sync

`clock_sync` 是用于 Host（上位机）与 Remote（下位机）之间的单调时钟同步库。
典型应用为 Linux / ROS 2 上位机与 STM32 MCU，通过 USB CDC、UART 等链路通信，
将下位机采集的 IMU、电机、云台等数据的微秒时间戳转换为上位机时间。

核心算法不依赖 ROS 2、Asio、STM32 HAL 或 FreeRTOS。Host 使用 C++20；
Remote 核心不需要动态内存、浮点运算或线程库，使用支持 GCC 弱符号的 C++11
工具链即可单独编译。若同时使用本仓库的 `wire_protocol`，两端均需要 C++20。

## 工作原理

Host 主动发起同步，Remote 被动应答。库不创建通信线程或同步定时器，
也不修改两端的系统时钟。

```text
Host                                      Remote
 T1  -------- SyncRequest ------------->  T2
                                             | 处理请求
 T4  <------- SyncResponse --------------  T3
```

| 时间戳 | 采集时机 | 单位 |
|---|---|---|
| T1 | Host 准备提交请求发送 | ns |
| T2 | Remote 收到完整请求帧 | us |
| T3 | Remote 准备构造并提交响应发送 | us |
| T4 | Host 收到完整响应帧 | ns |

计算时先将 T2、T3 转换为 ns：

- Offset（Host - Remote）= ((T1 - T2) + (T4 - T3)) / 2。
- RTT（往返延迟）= (T4 - T1) - (T3 - T2)。
- Host 使用低 RTT 样本估计 Offset 和 Drift（时钟频率偏差），建立仿射模型：
  `host_ns = host_reference_ns + rate_ratio * (remote_ns - remote_reference_ns)`。

Host 保存模型并执行时间映射；Remote 不进行滤波、拟合或 Host 时间计算。
Offset 公式假设双向延迟大致对称，不能自动消除固定的链路不对称误差。

### 模块划分

| 模块 | 职责 |
|---|---|
| `common/sync_types.hpp` | 公共同步请求、响应结构体 |
| `host/clock_sync_algorithm.hpp` | 四时间戳计算、RTT 筛选、模型估计、时间映射 |
| `host/host_synchronizer.hpp` | 请求管理、超时、时钟纪元、模型有效期、线程安全 |
| `remote/remote_responder.hpp` | Remote 初始化、弱函数适配、构造并发送响应 |

正常使用只需要 `HostSynchronizer` 和 `RemoteResponder`，不必直接调用算法类。

## 公共数据结构与通信约定

命名空间为 `clock_sync`，头文件：

```cpp
#include "clock_sync/common/sync_types.hpp"
```

### SyncRequest（Host -> Remote）

| 字段 | 类型 | 含义 |
|---|---|---|
| seq | uint32_t | 请求序列号 |
| t1_host_ns | uint64_t | Host 发送时间 T1，ns |

有效载荷为 12 字节。

### SyncResponse（Remote -> Host）

| 字段 | 类型 | 含义 |
|---|---|---|
| seq | uint32_t | 原样回显请求序列号 |
| boot_id | uint32_t | 当前 Remote 时钟纪元的标识 |
| t1_host_ns | uint64_t | 原样回显 T1，ns |
| t2_remote_us | uint64_t | Remote 接收时间 T2，us |
| t3_remote_us | uint64_t | Remote 发送时间 T3，us |

有效载荷为 32 字节。T4 由 Host 本地采集，不在线上传输。

`boot_id` 在一个时钟纪元内必须保持不变；Remote 重启或重新初始化计时器时，
应生成新的标识。0 是合法值，32 位随机标识存在碰撞概率。

不要直接发送结构体内存（包含潜在的填充、对齐和字节序问题）。
如果使用本仓库的 [wire_protocol](../wire_protocol/README.md)，逐字段打包即可，
整数按大端编码；请求和响应完整帧分别为 19 字节和 39 字节。
本库未规定具体 CMD 编号，请在上下位机工程中统一约定两个未占用的 CMD。
下文用 `kSyncRequest = 0xF0`、`kSyncResponse = 0xF1` 举例，**不是已分配的正式命令号**。

## Linux Host 使用方法

### 编译与依赖

在 ROS 2 工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select clock_sync wire_protocol
source install/setup.bash
```

其他 ROS 2 功能包的 package.xml：

```xml
<depend>clock_sync</depend>
<depend>wire_protocol</depend>
```

在自己的 CMakeLists.txt 中（`your_target` 是已有的目标）：

```cmake
find_package(clock_sync REQUIRED)
find_package(wire_protocol REQUIRED)

target_compile_features(your_target PRIVATE cxx_std_20)
ament_target_dependencies(your_target clock_sync wire_protocol)
```

不使用 ROS 2 时，可直接编译核心源码。例如在本功能包目录中执行：

```bash
g++ -std=c++20 -Wall -Wextra -Wpedantic -pthread \
    -I include \
    src/host/clock_sync_algorithm.cpp \
    src/host/host_synchronizer.cpp \
    test/test_host_synchronizer.cpp \
    -o /tmp/test_host_synchronizer

/tmp/test_host_synchronizer
```

正式程序将测试源文件替换为自己的 main.cpp；如果使用 wire_protocol，
还需加入该库的 include 路径和 protocol.cpp。

### HostSynchronizer public API

```cpp
#include "clock_sync/host/host_synchronizer.hpp"

clock_sync::HostSynchronizer host;
```

| 接口 | 返回值 | 用途 |
|---|---|---|
| make_request(t1_host_ns) | optional&lt;SyncRequest&gt; | 创建请求并保存 seq、T1；有未完成请求或 T1 非法时返回空 |
| handle_response(response, t4_host_ns) | bool | 校验响应、处理时钟纪元、添加合法样本；成功不等于模型已建立 |
| check_timeout(now_host_ns) | bool | 检查并清除超时请求；仅实际清除时返回 true |
| has_pending_request() | bool | 是否存在待处理请求 |
| cancel_pending_request() | void | 取消当前请求，不清除时钟模型 |
| get_remote_boot_id() | optional&lt;uint32_t&gt; | 查询已知 Remote 时钟纪元 |
| get_clock_model() | optional&lt;ClockModel&gt; | 获取诊断用模型副本，可能已过期 |
| get_sync_state(now_host_ns) | SyncState | 查询当前同步状态 |
| is_synchronized(now_host_ns) | bool | 模型当前是否可用 |
| to_host_ns(remote_timestamp_us, now_host_ns) | optional&lt;uint64_t&gt; | 转换为 Host 单调时钟 ns |
| to_host_steady_time(remote_timestamp_us, now_host_ns) | optional&lt;steady_clock::time_point&gt; | 转换为 C++ 单调时钟时间点 |
| reset() | void | 清除请求、boot_id、样本及模型，保留序列号 |

所有 public 成员接口由内部互斥锁保护，HostSynchronizer 不可复制。
但锁不保证多个独立 API 调用构成一个原子操作；发送、超时、取消、接收和重连等
通信事件仍应由同一个事件循环或 Asio strand 管理。
一台 Remote / 一个连接对应一个 HostSynchronizer 实例。

### 获取 Host 单调时钟

所有 T1、T4 和 now_host_ns 必须使用同一时钟源、同一纪元及 ns 单位。
推荐直接读取 `std::chrono::steady_clock` 的原始 epoch，不另外减去进程启动时间。

```cpp
#include <chrono>
#include <cstdint>
#include <stdexcept>

uint64_t host_now_ns()
{
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (ns < 0)
    {
        throw std::runtime_error("negative steady clock timestamp");
    }
    return static_cast<uint64_t>(ns);
}
```

在 Linux 常见实现上可直接使用此函数。
不要使用 system_clock、ROS time 或 Unix 时间戳代替它。

### 定时发送请求与接收响应

下面是使用实际 wire_protocol API 的接入示例。
代码中的 `try_submit_tx_copy()` 是需要由用户提供的通信适配函数，
它必须复制或接管发送数据，并在发送资源已就绪时立即提交；它不是 clock_sync API。
示例省略具体串口设备打开、波特率、定时器和 Asio 接线代码。

```cpp
#include "clock_sync/host/host_synchronizer.hpp"
#include "wire_protocol/protocol.hpp"
#include <span>

using namespace clock_sync;

constexpr uint8_t kSyncRequest = 0xF0;   // 示例 CMD
constexpr uint8_t kSyncResponse = 0xF1;

HostSynchronizer host;
wire_protocol::CallbackProtocol protocol;

// 由用户的串口适配层实现：成功提交时返回 true
bool try_submit_tx_copy(std::span<const uint8_t> bytes);
uint64_t host_now_ns();  // 使用上一节实现

void on_sync_response(uint32_t seq, uint32_t boot_id,
                      uint64_t t1, uint64_t t2, uint64_t t3)
{
    // 当前 CallbackProtocol 回调在帧校验、解码后触发；
    // 这里采集 T4 是便捷方案，包含少量解析延迟。
    const uint64_t t4 = host_now_ns();

    SyncResponse response;
    response.seq = seq;
    response.boot_id = boot_id;
    response.t1_host_ns = t1;
    response.t2_remote_us = t2;
    response.t3_remote_us = t3;

    if (!host.handle_response(response, t4))
    {
        // 记录拒绝的响应（超时、匹配失败或非法样本等）
    }
}

// 在开启串口接收之前调用一次，检查注册结果
bool init_sync_protocol()
{
    return protocol.set_unpack_callback(kSyncResponse, on_sync_response);
}

// 串口接收回调：支持任意长度的字节片段
void on_serial_rx(std::span<const uint8_t> bytes)
{
    protocol.feed(bytes);
}

// 定期调用；发送资源就绪时再生成请求，尽量缩短 T1 后的等待
void send_sync_request()
{
    host.check_timeout(host_now_ns());

    auto request = host.make_request(host_now_ns());
    if (!request)
    {
        return;
    }

    auto frame = protocol.pack(kSyncRequest,
                               request->seq, request->t1_host_ns);
    if (!try_submit_tx_copy(frame))
    {
        // 仅取消尚未成功提交的当前请求
        host.cancel_pending_request();
    }
}

// 外部定时器也可以单独调用，处理始终没有回复的情况
void check_sync_timeout()
{
    host.check_timeout(host_now_ns());
}
```

推荐初始化时每 200ms 发起一次，模型建立后每 2s 发起一次；这是应用层建议，
不是库内置定时器。100ms 请求超时由库检查，外部需要主动调用 check_timeout。
使用异步串口时，在实际发送资源就绪后调用 send_sync_request，而不是先采集 T1
再让请求在长队列中等待。接收端最好能在完整帧最后一个字节到达时记录 T4，
并随该帧传递；以上回调内采样只是便于接入的近似方法。
不要把一个 DMA/USB 接收片段或含有多帧的缓冲区的时间直接当作每一帧的精确 T4。

连接断开或重新连接时，在停止/隔离旧通信回调之后调用：

```cpp
host.reset();
protocol.reset();
```

这样会丢弃旧时钟模型、待处理请求及残留半帧。旧发送失败回调不能取消新连接的请求。

### 同步状态和默认参数

| 状态 | 含义 | 是否允许时间映射 |
|---|---|---|
| Unsynchronized | 尚未建立模型 | 否 |
| OffsetSynced | 已建立 Offset 模型 | 是 |
| DriftSynced | 已估计时钟速率比例 | 是 |
| Expired | 已有模型但不再有效 | 否 |

| 参数 | 当前源码中的值 |
|---|---:|
| 请求超时 | 100ms |
| 模型有效期 | 10s |
| 历史样本容量 | 128 |
| RTT 相对最小值容差 | 1ms |
| Offset 最少筛选样本 | 3 |
| Drift 最少筛选样本 | 8 |
| Drift 最小样本跨度 | 60s |
| Drift 候选频率偏差上限 | 500ppm |

这些是当前源码中的常量，不是运行时配置 API。
模型有效期从最近实际参与拟合的 Host 样本中点计算；高 RTT 响应若被筛掉，不会
直接刷新旧模型。RTT 筛选是相对最小值筛选，不是绝对延迟或精度保证。
过期后收到新匹配响应会清除旧数据、重新建模；Remote boot_id 变化时也会清除旧模型。

### 转换 MCU 数据时间戳

```cpp
void on_sensor_data(uint64_t remote_timestamp_us)
{
    auto time = host.to_host_steady_time(
        remote_timestamp_us, host_now_ns());

    if (!time)
    {
        // 未同步、模型过期或时间转换失败：按业务策略丢弃/标记数据
        return;
    }

    // 使用 *time；其类型为 std::chrono::steady_clock::time_point
}
```

如果需要整数 ns，调用 `host.to_host_ns(remote_timestamp_us, host_now_ns())`。
第二个参数是当前 Host 时间，用来检查模型是否过期，不是传感器采集时间。

调用方必须保证传感器数据属于当前 Remote 的 boot_id 对应的时钟纪元。
数据帧可携带 boot_id，或在重启/重连时清理旧数据队列；若需防止并发纪元切换，
应将纪元校验及映射与响应处理串行化。get_clock_model() 仅用于诊断，
不应该绕过有效期检查直接进行业务映射。

ROS 2 消息的 header.stamp 通常属于 ROS 时间域，而此库输出的是 steady clock。
二者不是同一 epoch。实际系统时间模式下，需额外采集对应的 steady/system 时钟锚点，
用映射后的 steady 时间减去锚点 steady 时间，再加到 system 时间锚点；
系统时钟跳变时需重新处理锚点。仿真 /clock 需要独立适配策略。
不要直接把 to_host_ns 的结果填入 ROS 消息时间戳。

## MCU Remote 使用方法

### 移植文件

只需要以下四个核心文件，不需要把 Host 或 ament_cmake 移植到单片机：

```text
include/clock_sync/common/struct_typedef.h
include/clock_sync/common/sync_types.hpp
include/clock_sync/remote/remote_responder.hpp
src/remote/remote_responder.cpp
```

将 include 加入头文件搜索路径，并将 remote_responder.cpp 作为 C++ 源文件编译。
若采用 wire_protocol，还需要移植其 protocol.hpp 和 protocol.cpp（C++20）。
Remote 使用 `__attribute__((weak))`，适用于 STM32 ARM GCC、Linux GCC/Clang
等支持相应弱符号链接语义的工具链；不保证 MSVC 等所有工具链可用。

### RemoteResponder public API

```cpp
#include "clock_sync/remote/remote_responder.hpp"

clock_sync::RemoteResponder remote;
```

| 接口 | 返回值 | 用途 |
|---|---|---|
| RemoteResponder() | — | 默认构造，需要随后 init() |
| RemoteResponder(boot_id) | — | 外部指定 boot_id，直接处于初始化状态 |
| init() | bool | 调用启动标识弱函数，成功后保存 boot_id；重复调用不改变标识 |
| is_initialized() | bool | 是否已初始化 |
| get_boot_id() | uint32_t | 查询标识；未初始化时的默认 0 不代表有效纪元 |
| make_response(request, t2_remote_us) | bool | 自动读取 T3，构造响应并调用发送钩子 |
| make_response(request, t2_remote_us, t3_remote_us) | bool | 手动提供 T2/T3，构造响应并调用发送钩子 |

两个 make_response 重载都会提交发送，没有 SyncResponse 输出参数。
true 只代表平台发送函数报告提交成功，不代表物理传输完成。
未初始化、时间戳非法、时钟读取失败或发送失败时返回 false。

### 实现三个平台弱函数

库中的默认弱函数都返回 false，防止未适配的平台误认为同步已启动。

在 MCU 工程中建立自己的 `clock_sync_port.cpp`，在 `namespace clock_sync`
内定义同签名的普通强函数，不加 weak 属性。保留库的原始源码不动。
强函数的目标文件必须确实参与最终链接；若放入静态库，注意链接器可能不会自动
提取仅用于覆盖弱符号的对象文件。

| 弱函数 | 调用者 | 适配职责 |
|---|---|---|
| bool remote_generate_boot_id(uint32_t& boot_id) | init() | 生成本时钟纪元的标识 |
| bool remote_get_monotonic_time_us(uint64_t& timestamp_us) | 通信层 / 自动应答接口 | 读取 64 位单调微秒时钟 |
| bool remote_send_response(const SyncResponse& response) | 两个 make_response 重载 | 编码并非阻塞提交发送 |

以下以 STM32 HAL 为例。CubeMX 生成的头文件名称、定时器及通信驱动需要根据
项目配置调整。硬件代码是移植参考，不是库已经提供的驱动。

#### 生成 boot_id

```cpp
#include "clock_sync/remote/remote_responder.hpp"
#include "rng.h"

namespace clock_sync
{

bool remote_generate_boot_id(uint32_t& boot_id)
{
    // 先由 CubeMX / 应用完成 RNG 初始化
    return HAL_RNG_GenerateRandomNumber(&hrng, &boot_id) == HAL_OK;
}

} // namespace clock_sync
```

没有 RNG 的 MCU 可以使用可靠的非易失性启动计数。
不要每次应答重新生成 boot_id，也不要始终返回固定值。

#### 读取 64 位单调微秒时钟

优先选择 32 位 TIM2 / TIM5；具体定时器位宽以对应芯片手册为准。
16 位 TIM 也可以使用，主要区别为溢出周期和高位移位宽度。

| 配置 | 16 位 TIM（如 TIM3） | 32 位 TIM（如 TIM2） |
|---|---:|---:|
| 计数频率 | 1MHz | 1MHz |
| 向上计数 ARR | 0xFFFF | 0xFFFFFFFF |
| 溢出周期 | 65.536ms | 4294.967296s |
| 软件扩展 | 高位左移 16 位后与 CNT 按位或 | 高位左移 32 位后与 CNT 按位或 |

预分频 PSC = TIM_CLK / 1000000 - 1，
要求实际定时器输入时钟能整除 1MHz，并且 PSC 在硬件允许范围内。
TIM_CLK 不一定等于 APB 总线时钟。开启更新中断，定时器专用且不允许随意重置 CNT。
不要直接将 16/32 位 CNT 强转为 uint64_t，也不要用 HAL_GetTick() * 1000 代替
微秒分辨率硬件计数器。

以下是单核 Cortex-M、向上计数、ARR 为最大值的移植参考，使用独占的更新中断，
同时处理 UIF 已置位但中断尚未统计的情况。若使用 16 位 TIM3，修改两个宏
及 IRQHandler 即可。此方案要求每次溢出在下一次溢出之前被处理（UIF 不是累计计数器）。

```cpp
#include "clock_sync/remote/remote_responder.hpp"
#include "tim.h"

#define REMOTE_CLOCK_TIM htim2
#define REMOTE_CLOCK_TIM_BITS 32
// 16 位示例：htim3，REMOTE_CLOCK_TIM_BITS = 16

static_assert(REMOTE_CLOCK_TIM_BITS == 16 ||
              REMOTE_CLOCK_TIM_BITS == 32, "Unsupported TIM width");

static volatile uint64_t overflow_count = 0;
static bool clock_started = false;

// CubeMX 初始化 TIM 后、开始通信前调用一次
bool remote_clock_init()
{
    if (clock_started)
    {
        return true;
    }

    overflow_count = 0;
    __HAL_TIM_SET_COUNTER(&REMOTE_CLOCK_TIM, 0);
    __HAL_TIM_CLEAR_FLAG(&REMOTE_CLOCK_TIM, TIM_FLAG_UPDATE);

    clock_started = HAL_TIM_Base_Start_IT(&REMOTE_CLOCK_TIM) == HAL_OK;
    return clock_started;
}

// 在对应的 TIM IRQHandler 中调用本函数。
// 不要再让 HAL_TIM_IRQHandler 重复处理该定时器的 UPDATE 事件。
extern "C" void remote_clock_overflow_irq()
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (__HAL_TIM_GET_FLAG(&REMOTE_CLOCK_TIM, TIM_FLAG_UPDATE) != RESET)
    {
        __HAL_TIM_CLEAR_FLAG(&REMOTE_CLOCK_TIM, TIM_FLAG_UPDATE);
        overflow_count = overflow_count + 1;
    }

    __DSB();
    __set_PRIMASK(primask);
}

namespace clock_sync
{

bool remote_get_monotonic_time_us(uint64_t& timestamp_us)
{
    if (!clock_started)
    {
        return false;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint64_t high = overflow_count;
    uint32_t low = __HAL_TIM_GET_COUNTER(&REMOTE_CLOCK_TIM);

    if (__HAL_TIM_GET_FLAG(&REMOTE_CLOCK_TIM, TIM_FLAG_UPDATE) != RESET)
    {
        // 临时补偿尚未被中断处理的一次溢出
        ++high;
        low = __HAL_TIM_GET_COUNTER(&REMOTE_CLOCK_TIM);
    }

    __set_PRIMASK(primask);

    timestamp_us = (high << REMOTE_CLOCK_TIM_BITS) |
                   static_cast<uint64_t>(low);
    return true;
}

} // namespace clock_sync
```

在 CubeMX 生成的对应 IRQHandler 中接入 remote_clock_overflow_irq()；
若中断函数在 .c 文件内，需要声明 `extern void remote_clock_overflow_irq(void);`。
例如专用 TIM2_IRQHandler 调用它，不再调用 HAL_TIM_IRQHandler 清除同一 UIF。
如果使用共享中断，还要保留其他外设的中断处理。
确保更新事件只用于实际计数回绕，不启用改变 CNT 读数的 UIF 重映射；
本例不适用于 NMI 并发读、多个内核同时读或溢出被合并的场景。
避免低功耗、调试暂停、运行中时钟切换造成计数异常。
计时器被重置时，需要生成新 boot_id 并重新构造 RemoteResponder，单独重复 init()
不会建立新纪元。硬件实际行为应通过回绕边界测试确认。

所有传感器时间戳及 T2/T3 都应读取同一个时钟源。

#### 协议编码和发送

下面使用实际 wire_protocol API。两个 CMD 和 Linux 示例必须保持一致。
这里的 `try_submit_mcu_tx_copy()` 由用户实现，不是库 API；它负责把字节复制到
长期有效、已获得所有权的发送缓冲区并立即提交 USB CDC 或 UART DMA。

```cpp
#include "clock_sync/remote/remote_responder.hpp"
#include "wire_protocol/protocol.hpp"
#include <span>

constexpr uint8_t kSyncRequest = 0xF0;   // 示例 CMD
constexpr uint8_t kSyncResponse = 0xF1;
wire_protocol::CallbackProtocol protocol;

bool try_submit_mcu_tx_copy(std::span<const uint8_t> bytes);

namespace clock_sync
{

bool remote_send_response(const SyncResponse& response)
{
    auto frame = protocol.pack(kSyncResponse,
                               response.seq,
                               response.boot_id,
                               response.t1_host_ns,
                               response.t2_remote_us,
                               response.t3_remote_us);

    return try_submit_mcu_tx_copy(frame);
}

} // namespace clock_sync
```

在自己的发送适配器中：

- 获得发送资源、复制 frame 到持久缓冲区后，根据实际接口调用
  `CDC_Transmit_FS(tx_buffer, tx_length)`（USBD_OK 表示成功提交），或者
  `HAL_UART_Transmit_DMA(&huart, tx_buffer, tx_length)`（HAL_OK 表示成功提交）。
- 若发送资源繁忙或提交失败，立即返回 false；不要在 T3 之后长时间排队。
- 缓冲区必须在发送完成回调之前保持有效且不被覆盖，失败时释放对应资源。
  不得直接将 frame.data() 或局部 response 的引用保存给异步 DMA。
- STM32H7 使用 DMA 时，根据芯片及内存配置处理 DMA 可访问性、D-Cache 一致性
  与缓存行对齐。具体 USB FS/HS 或 UART 发送接口由用户工程决定。

#### 初始化与被动接收

完成 RNG、TIM、串口/USB 外设初始化后，启动扩展时钟、初始化 Remote，再开启接收。
以下使用本节前面的 protocol 实例和时钟实现：

```cpp
using namespace clock_sync;

RemoteResponder remote;

void on_sync_request(uint32_t seq, uint64_t t1_host_ns)
{
    // 便捷接入：协议回调在完整帧校验并解码后触发
    uint64_t t2 = 0;
    if (!remote_get_monotonic_time_us(t2))
    {
        return;
    }

    SyncRequest request;
    request.seq = seq;
    request.t1_host_ns = t1_host_ns;

    // 自动读取 T3，构造响应并调用 remote_send_response()
    if (!remote.make_response(request, t2))
    {
        // 按应用需要统计失败，不需要 Remote 主动重试
    }
}

bool init_clock_sync()
{
    if (!remote_clock_init() || !remote.init())
    {
        return false;
    }

    return protocol.set_unpack_callback(kSyncRequest, on_sync_request);
}

// 由接收任务调用；同一 protocol 实例不要并发 feed/reset
void on_mcu_rx(std::span<const uint8_t> bytes)
{
    protocol.feed(bytes);
}
```

若通信驱动能在完整请求帧刚到达时准确采集 T2，应将该时间随帧传递，替换上述
回调内的采样（后者包含解析延迟）。如果需要自己控制 T3 的采样点，可调用
`remote.make_response(request, t2, t3)`；该接口同样会自动发送。
应在发送资源准备好后采集 T3，避免采样后等待长队列。

Remote 不主动发起请求，也不需要维护同步周期。初始化必须在并发接收开始前完成；
平台时钟和发送适配器的并发安全由用户保证。不要在中断中调用可能阻塞的发送驱动，
必要时在接收任务中应答，同时保留之前采集的 T2。

### 给传感器数据打时间戳

```cpp
uint64_t sample_timestamp_us = 0;
if (clock_sync::remote_get_monotonic_time_us(sample_timestamp_us))
{
    // 将 sample_timestamp_us 和传感器数据一起发送给 Host
    // 必要时同时附带 remote.get_boot_id()
}
```

时间戳应尽可能在实际传感器采样时刻取得，而不是等到数据被发送时才取得。

## 进阶：直接使用 ClockSyncAlgorithm

通常不建议业务代码绕过 HostSynchronizer。以下接口适合算法测试、离线分析或
自定义同步会话管理：

| 接口 | 用途 |
|---|---|
| calculate(response, t4_host_ns) | 静态函数，计算单轮 SyncMeasurement（Offset、RTT、两端中点） |
| add_sample(response, t4_host_ns) | 添加通过基本合法性检查的样本并尝试估计模型 |
| get_filtered_samples() | 返回 RTT 筛选后的样本副本 |
| get_sample_count() | 返回原始缓存样本数量 |
| get_clock_model() | 返回 ClockModel 副本 |
| to_host_ns(remote_timestamp_us) | 直接用模型执行 ns 映射 |
| to_host_steady_time(remote_timestamp_us) | 直接用模型执行 steady_clock 映射 |
| reset() | 清除样本和模型 |

直接使用算法类时，调用方自行管理序列号、boot_id、超时、模型有效期及线程安全。
其映射接口不检查模型是否过期。ClockModel 中 latest_sample_host_ns 是最近参与
拟合的 Host 样本中点，不同于拟合修正后的 host_reference_ns。
当前算法要求可转换为 ns 的原始时间戳处于非负 int64_t 范围内；
Remote us 的上限为 INT64_MAX / 1000。

## 测试和精度验收

ROS 2 工作区中可运行已有 Host 回归测试：

```bash
colcon test --packages-select clock_sync
colcon test-result --verbose
```

本包当前包含 test/test_host_synchronizer.cpp；Remote 强函数覆盖、真实传输链路及
硬件定时器需要在用户工程中进一步测试。接入时建议至少验证：

- 默认弱函数失败、强函数覆盖成功，发送失败能正确返回。
- 请求丢失、重复响应、非法时间戳、超时及重连。
- Remote 重启、TIM 溢出前后时间戳单调、模型过期后重新建立。
- 高 RTT 样本是否被筛选，记录 RTT、Offset、Drift 和实际时间映射误差。
- 长时间运行、CPU 负载变化、USB/串口拥塞和不同传感器采样频率下的同步精度。

1us 的 Remote 时钟分辨率不代表能够实现 1us 的同步精度。软件时间戳采样点、
线程调度、USB 调度、DMA、编解码、链路不对称都会影响误差。例如按本仓库
wire_protocol 的 19 字节请求、39 字节响应，在 115200bps、8N1 UART 下，
仅 20 字节帧长差就对应约 1.736ms 的单向传输时间差；在本文的整帧收发采样模型下，
可能引入约 0.868ms 的固定 Offset 偏差。USB CDC 不应直接套用这一 UART 计算。
若需要更高精度，应测量并校正固定延迟、优化采样位置和传输路径。

## License

Apache-2.0，详见 [LICENSE](LICENSE)。
