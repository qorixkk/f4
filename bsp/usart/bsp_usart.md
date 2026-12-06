# bsp_usart

> TODO：后续可按需增加软件发送队列，解决短时间内连续调用 `send()` 时的忙冲突问题；目前调用方可在非阻塞发送前通过 `isReady()` 检查发送通道状态。

## 文件组成

- `bsp/usart/bsp_usart.hpp`：`bsp::UsartDevice` 类、`TransferMode` 枚举与 `Config` 结构体定义。
- `bsp/usart/bsp_usart.cpp`：静态注册表、乒乓双缓冲 DMA+IDLE 接收、任务上下文异步错误恢复与 `extern "C"` HAL 回调分发。

## 设计特性

- **零动态内存分配**：支持两种注册方式：
  1. **推荐**：将 `bsp::UsartDevice` 作为模块类的成员变量或静态对象，调用 `init(const Config&)` 登记到静态注册表 `s_instances_[kMaxDeviceCount]`（最大 `kMaxDeviceCount = 3`，对应 C 板最多 3 个串口）。
  2. **静态对象池**：调用 `UsartDevice::registerInstance(const Config&)` 从内部静态池 `s_pool[kMaxDeviceCount]` 分配并初始化。
- **乒乓双缓冲 DMA + IDLE 接收**：
  - 每个实例内置两块定长接收缓冲 `rx_buff_0_[kRxBuffLimit]` 与 `rx_buff_1_[kRxBuffLimit]`（`kRxBuffLimit = 256` 字节）。
  - 触发 IDLE 或 DMA 接收完成事件时，先将刚收满的缓冲指针赋给 `recv_buff_`（通过 `rxBuff()` 访问），并立即将 DMA 切换到另一块缓冲重新启动 `HAL_UARTEx_ReceiveToIdle_DMA`（同时关闭半传输中断 `DMA_IT_HT`），再调用上层解析回调。这样彻底消除了解包期间的接收盲窗，也避免新数据覆盖正在解析的帧。
- **任务上下文异步错误恢复**：
  - 发生串口错误（ORE/FE/NE/PE 等）时，`HAL_UART_ErrorCallback` 仅在 ISR 中置位 `rx_restart_pending_` 并累加 `rx_error_count_`，避免在中断中做耗时的 `HAL_UART_AbortReceive`。
  - 由周期任务（10 ~ 100 Hz）调用 `bsp::UsartDevice::recoverTask()` 在任务上下文安全中止并重启接收，同时维护 `rxErrorCount()`、`rxRestartCount()`、`rxRestartFailureCount()` 诊断计数。
- **多模式发送**：支持 `TransferMode::Blocking`（超时 100 ms）、`TransferMode::Interrupt`、`TransferMode::Dma`（若未配置 `hdmatx` 自动降级为阻塞发送）。

## 类定义与接口

```cpp
namespace bsp {

class UsartDevice {
public:
    static constexpr uint8_t kMaxDeviceCount = 3;
    static constexpr uint16_t kRxBuffLimit   = 256;

    enum class TransferMode : uint8_t {
        None = 0,
        Blocking,
        Interrupt,
        Dma,
    };

    using Callback       = void (*)(void);
    using DeviceCallback = void (*)(UsartDevice*);

    struct Config {
        uint16_t recv_buff_size          = 0;       // 单帧最大接收长度（<= kRxBuffLimit）
        UART_HandleTypeDef* usart_handle = nullptr; // 如 &huart1 / &huart3 / &huart6
        Callback callback                = nullptr; // 无参接收回调（兼容旧写法）
        DeviceCallback device_callback   = nullptr; // 带 UsartDevice* 参数的接收回调（推荐）
        void* owner                      = nullptr; // 所属模块对象指针
    };

    bool init(const Config& config);
    static UsartDevice* registerInstance(const Config& config);

    void serviceInit();
    void send(const uint8_t* send_buf, uint16_t send_size, TransferMode mode) const;
    [[nodiscard]] bool isReady() const;

    [[nodiscard]] uint8_t* rxBuff() noexcept;
    [[nodiscard]] const uint8_t* rxBuff() const noexcept;
    [[nodiscard]] uint16_t rxSize() const noexcept;
    [[nodiscard]] uint16_t rxLen() const noexcept;
    [[nodiscard]] UART_HandleTypeDef* handle() const noexcept;
    [[nodiscard]] void* owner() const noexcept;
    [[nodiscard]] bool isInitialized() const noexcept;

    [[nodiscard]] uint32_t rxErrorCount() const noexcept;
    [[nodiscard]] uint32_t rxRestartCount() const noexcept;
    [[nodiscard]] uint32_t rxRestartFailureCount() const noexcept;

    void setCallback(Callback cb) noexcept;
    void setDeviceCallback(DeviceCallback cb) noexcept;
    void setOwner(void* owner) noexcept;

    static void recoverTask(); // 任务上下文错误恢复入口（建议 10~100 Hz 调用）

    // 由 extern "C" HAL 回调调用的静态分发入口
    static void handleRxEventCallback(UART_HandleTypeDef* huart, uint16_t size);
    static void handleErrorCallback(UART_HandleTypeDef* huart);
};

} // namespace bsp
```

## `extern "C"` HAL 回调分发

`bsp_usart.cpp` 重写了以下 2 个 HAL 弱定义回调：

- `HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)` → `bsp::UsartDevice::handleRxEventCallback(huart, Size)`
- `HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)` → `bsp::UsartDevice::handleErrorCallback(huart)`

回调执行完成后，若已注册 `callback_` 或 `device_callback_`，会自动将本次已解析的 `ready_buff` 前 `size` 字节清零，防止残留旧数据影响下次解包。

## C++20 使用示例

```cpp
#include "bsp_usart.hpp"

class RefereeLink {
public:
    void init() {
        usart_.init(bsp::UsartDevice::Config{
            .recv_buff_size  = 128,
            .usart_handle    = &huart6,
            .device_callback = &RefereeLink::onRxFrame,
            .owner           = this,
        });
    }

    bool sendFrame(const uint8_t* data, uint16_t len) {
        if (!usart_.isReady()) {
            return false;
        }
        usart_.send(data, len, bsp::UsartDevice::TransferMode::Dma);
        return true;
    }

private:
    static void onRxFrame(bsp::UsartDevice* dev) {
        auto* self = static_cast<RefereeLink*>(dev->owner());
        self->parse(dev->rxBuff(), dev->rxLen());
    }

    void parse(const uint8_t* buf, uint16_t len);
    bsp::UsartDevice usart_{};
};

// 在周期性守护任务（10~100 Hz）中调用：
void DaemonTick() {
    bsp::UsartDevice::recoverTask();
}
```

## 注意事项

- 使用 `TransferMode::Interrupt` 或 `TransferMode::Dma` 发送前，请先调用 `isReady()` 确认 UART 与 TX DMA 均处于空闲状态，且发送缓冲区在传输完成前不能被释放或覆写（切勿传入短生命周期的局部变量缓冲给异步发送）。
- 接收侧依赖 DMA + IDLE 中断，CubeMX 中必须为对应 USART 开启 RX DMA 通道及 USART 全局中断。
- 同一 `UART_HandleTypeDef*` 不可重复注册，注册数量上限为 `kMaxDeviceCount`（3），超限或重复注册会打印 `LOGERROR` 并进入死循环。
- 若单帧协议长度超过 `kRxBuffLimit`（256 字节），请先增大 `bsp_usart.hpp` 中的 `kRxBuffLimit`。
