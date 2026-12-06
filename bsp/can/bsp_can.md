# bsp_can

> **硬件重要提示**：使用 CAN 设备时务必保证总线**只接入了 2 个终端电阻（120 Ω）**！开发板一般自带一个终端电阻，GM6020 电机、C620/C610 电调、LK 电机等也通常带有终端电阻拨码开关，请务必将多余的终端电阻全部断开。

## 文件组成

- `bsp/can/bsp_can.hpp`：`bsp::CanDevice` 类与配置结构体定义。
- `bsp/can/bsp_can.cpp`：静态注册表、硬件过滤器配置、软件发送 FIFO 与 `extern "C"` HAL 中断回调实现。

## 设计特性

- **零动态内存分配**：支持两种注册方式：
  1. **推荐**：将 `bsp::CanDevice` 作为上层模块类的成员变量或静态对象，调用 `init(const Config&)` 注册到静态注册表 `s_instances_[kMaxRegisterCount]`。
  2. **静态对象池**：调用 `CanDevice::registerInstance(const Config&)` 从内部静态池 `s_pool[kMaxRegisterCount]` 分配并初始化，不使用 `malloc`/`new`。
- **硬件 ID-List 过滤与双 FIFO 负载均衡**：每个注册实例独占一个 16-bit ID-List 过滤器（CAN1 使用 Bank `0..13`，CAN2 使用 Bank `14..27`），并按过滤器编号奇偶自动分配到 `CAN_RX_FIFO0`（奇数）或 `CAN_RX_FIFO1`（偶数）。
- **非阻塞链式发送 FIFO**：CAN1 与 CAN2 各拥有独立的软件发送环形队列（长度 `kSendFifoSize = 16`），通过 `HAL_CAN_TxMailbox0/1/2CompleteCallback` 驱动出队发送，避免任务忙等邮箱空闲。

## 类定义与关键常量

```cpp
namespace bsp {

class CanDevice {
public:
    static constexpr uint8_t kMaxRegisterCount = 16;     // 最大可注册设备数
    static constexpr uint8_t kMaxFilterCount   = 2 * 14; // 双 CAN 共 28 个硬件过滤器
    static constexpr uint8_t kDeviceCanCount   = 2;      // STM32F407 拥有 CAN1/CAN2
    static constexpr uint8_t kSendFifoSize     = 16;     // 每条 CAN 总线的发送队列深度
    static constexpr uint8_t kMaxDataLen       = 8;      // 标准 CAN 帧最大载荷长度

    using Callback = void (*)(CanDevice*);

    struct Config {
        CAN_HandleTypeDef* can_handle = nullptr; // &hcan1 或 &hcan2
        uint32_t tx_id                = 0;       // 发送标准帧 ID
        uint32_t rx_id                = 0;       // 接收标准帧 ID（用于配置硬件过滤器）
        Callback callback             = nullptr; // 接收解包回调（ISR 上下文执行）
        void* owner                   = nullptr; // 所属模块对象指针，供回调反查
    };

    bool init(const Config& config);
    static CanDevice* registerInstance(const Config& config);

    void transmit(uint8_t length);
    void transmit(const uint8_t* data, uint8_t length);

    [[nodiscard]] uint8_t* txBuff() noexcept;
    [[nodiscard]] const uint8_t* txBuff() const noexcept;
    [[nodiscard]] uint8_t* rxBuff() noexcept;
    [[nodiscard]] const uint8_t* rxBuff() const noexcept;

    [[nodiscard]] uint32_t txId() const noexcept;
    [[nodiscard]] uint32_t rxId() const noexcept;
    [[nodiscard]] uint8_t rxLen() const noexcept;
    [[nodiscard]] CAN_HandleTypeDef* canHandle() const noexcept;
    [[nodiscard]] void* owner() const noexcept;
    [[nodiscard]] bool isInitialized() const noexcept;

    void setTxId(uint32_t id) noexcept;
    void setRxId(uint32_t id) noexcept;
    void setCallback(Callback cb) noexcept;
    void setOwner(void* owner) noexcept;

    // 由 extern "C" HAL 回调调用的静态分发入口
    static void handleRxFifoCallback(CAN_HandleTypeDef* hcan, uint32_t fifo);
    static void handleTxMailboxComplete(CAN_HandleTypeDef* hcan);
};

} // namespace bsp
```

## 发送机制与中断分发

### 非阻塞发送链式驱动

调用 `transmit(length)` 或 `transmit(data, length)` 时：

1. 将发送数据与长度压入对应总线（`s_can1_fifo_` 或 `s_can2_fifo_`）的软件 FIFO（`fifoPut`）。队列满时会打印 `CAN Send FIFO full` 错误日志并丢弃队头最旧的一帧。
2. 立即尝试出队发送（`fifoTransmit`）：若硬件邮箱空闲则直接通过 `HAL_CAN_AddTxMessage` 发送并出队；若邮箱已满则保留在队列中。
3. 当任意发送邮箱完成后，触发发送完成中断，继续从队列取出下一帧发送。
4. 入队与出队均通过设置 `BASEPRI = 0x50`（屏蔽优先级 5 及以下中断）构建临界区，保护任务上下文与中断上下文之间的队列访问。

### `extern "C"` HAL 回调分发

`bsp_can.cpp` 重写了以下 5 个 HAL 弱定义回调，分别转发给 `CanDevice` 静态方法：

- `HAL_CAN_RxFifo0MsgPendingCallback` → `bsp::CanDevice::handleRxFifoCallback(hcan, CAN_RX_FIFO0)`
- `HAL_CAN_RxFifo1MsgPendingCallback` → `bsp::CanDevice::handleRxFifoCallback(hcan, CAN_RX_FIFO1)`
- `HAL_CAN_TxMailbox0CompleteCallback` → `bsp::CanDevice::handleTxMailboxComplete(hcan)`
- `HAL_CAN_TxMailbox1CompleteCallback` → `bsp::CanDevice::handleTxMailboxComplete(hcan)`
- `HAL_CAN_TxMailbox2CompleteCallback` → `bsp::CanDevice::handleTxMailboxComplete(hcan)`

首次调用 `init()`（即 `s_count_ == 0`）时，会自动调用 `serviceInit()` 启动 `hcan1` 与 `hcan2` 并使能 `CAN_IT_RX_FIFO0_MSG_PENDING`、`CAN_IT_RX_FIFO1_MSG_PENDING` 与 `CAN_IT_TX_MAILBOX_EMPTY` 中断。

## C++20 使用示例

```cpp
#include "bsp_can.hpp"

class Motor {
public:
    void init(CAN_HandleTypeDef* hcan, uint32_t tx_id, uint32_t rx_id) {
        can_.init(bsp::CanDevice::Config{
            .can_handle = hcan,
            .tx_id      = tx_id,
            .rx_id      = rx_id,
            .callback   = &Motor::onCanRx,
            .owner      = this,
        });
    }

    void sendCurrent(int16_t current) {
        uint8_t payload[8]{};
        payload[0] = static_cast<uint8_t>(current >> 8);
        payload[1] = static_cast<uint8_t>(current & 0xFF);
        can_.transmit(payload, 8);
    }

private:
    static void onCanRx(bsp::CanDevice* dev) {
        auto* self = static_cast<Motor*>(dev->owner());
        const uint8_t* rx = dev->rxBuff();
        const uint8_t len = dev->rxLen();
        self->decode(rx, len);
    }

    void decode(const uint8_t* rx, uint8_t len);
    bsp::CanDevice can_{};
};
```

## 注意事项

- **ID 冲突与超限检查**：同一条 CAN 总线上注册相同的 `rx_id`，或注册实例总数超过 `kMaxRegisterCount`（16），会在 `init()` 中打印 `LOGERROR` 并进入死循环以便开发期立即发现。
- **离线调试**：若总线上未挂载应答节点，发送帧无法收到 ACK，硬件邮箱不会释放，队列最终会满并丢弃最旧报文、输出 `CAN Send FIFO full` 日志，但**不会阻塞调用任务**。离线调试时可按需注释发送代码。
- 请勿在其他源文件中重复定义上述 5 个 `HAL_CAN_*Callback` 回调函数。
