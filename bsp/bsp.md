# BSP 层架构说明

这是 BSP（Board Support Package）层的总体说明文档。

> TODO：
> 1. 增加硬件和软件 CRC 支持，统一不同 CRC 顺序与多项式的调用方式。

## 定位与职责

BSP 层负责对**片上（MCU 内部）外设**进行面向对象的 C++20 封装，向上屏蔽 STM32 HAL 库的底层细节。

- **在开发板 PCB 上集成的外围模块（蜂鸣器、加热电阻、IMU、遥控器、电机等）应放在 `modules/` 层，而非 `bsp/` 层。**
- 所有 BSP 类型均位于 `namespace bsp`（日志接口位于 `namespace bsp::log`）下。

## 核心设计原则

1. **零动态内存分配（Zero `malloc`）**：
   - 所有外设设备类均禁用拷贝与移动构造/赋值，推荐直接作为上层模块类的成员变量或静态对象声明，通过 `init(const Config&)` 完成初始化并登记到类内静态注册表（固定容量数组）。
   - `CanDevice` 与 `UsartDevice` 额外提供 `registerInstance(const Config&)`，从内部静态对象池分配实例，同样不使用堆内存。
2. **统一 `extern "C"` HAL 中断回调分发**：
   - HAL 库的弱定义中断回调（如 `HAL_CAN_RxFifo0MsgPendingCallback`、`HAL_UARTEx_RxEventCallback`、`HAL_GPIO_EXTI_Callback` 等）在各模块的 `.cpp` 文件中通过 `extern "C"` 重写，再统一分发至对应 BSP 类的静态分发方法（`handle...Callback`），最终回调上层注册的 `Callback`。
3. **C/C++ 双兼容基础服务**：
   - `bsp_dwt.h` 与 `bsp_log.h` 保留了 C 接口（`extern "C"`）和 C++20 接口（`bsp::Dwt`、`bsp::log`），供 HAL/C 源文件与 C++20 模块共同调用。

## 目录与模块总览

| 目录 / 文件 | 核心类 / 命名空间 | 说明 |
| --- | --- | --- |
| `bsp/bsp_init.hpp` | `bsp::init()` | BSP 层统一初始化入口（RTOS 启动前由 `RobotInit` 调用，初始化 DWT 与 RTT 日志） |
| `bsp/bsp_tools.hpp` / `bsp_tools.cpp` | `bsp::CallbackTask` | 基于 FreeRTOS 信号量/事件标志的异步回调任务封装 |
| `bsp/adc/bsp_adc.hpp` / `bsp_adc.cpp` | `bsp::Adc` | 轻量级 STM32 HAL ADC 轮询采样与电压换算封装 |
| `bsp/can/bsp_can.hpp` / `bsp_can.cpp` | `bsp::CanDevice` | bxCAN 硬件 ID-List 过滤、FIFO0/FIFO1 负载均衡接收、非阻塞软件 TX FIFO 发送 |
| `bsp/dwt/bsp_dwt.h` / `bsp_dwt.cpp` | `bsp::Dwt` | Cortex-M DWT 高精度周期计数、时间间隔测算、时间轴与临界区安全延时 |
| `bsp/flash/bsp_flash.hpp` / `bsp_flash.cpp` | `bsp::Flash` | STM32F4 片内 Flash 扇区擦除、单/跨扇区 32 位字写入与读取 |
| `bsp/gpio/bsp_gpio.hpp` / `bsp_gpio.cpp` | `bsp::GpioPin` | GPIO 电平读写与 EXTI 外部中断静态注册分发 |
| `bsp/iic/bsp_iic.hpp` / `bsp_iic.cpp` | `bsp::I2cDevice` | I2C 主机阻塞/中断/DMA 序列收发及寄存器读写 |
| `bsp/log/bsp_log.h` / `bsp_log.cpp` | `bsp::log` | 基于 SEGGER RTT 的分级彩色日志与浮点转字符串工具 |
| `bsp/pwm/bsp_pwm.hpp` / `bsp_pwm.cpp` | `bsp::PwmChannel` | TIM PWM 启停、周期/占空比动态设置与 DMA 脉冲完成回调 |
| `bsp/spi/bsp_spi.hpp` / `bsp_spi.cpp` | `bsp::SpiDevice` | SPI 阻塞/中断/DMA 收发、软件片选管理与总线空闲同步 |
| `bsp/usart/bsp_usart.hpp` / `bsp_usart.cpp` | `bsp::UsartDevice` | 乒乓双缓冲 DMA+IDLE 接收、多模式发送与任务上下文异步错误恢复 |
| `bsp/usb/bsp_usb.hpp` / `bsp_usb.cpp` | `bsp::UsbVcp` | USB Full-Speed 虚拟串口（CDC）单例收发封装 |

## 统一初始化入口（`bsp_init.hpp`）

```cpp
#include "bsp_init.hpp"

void RobotInit() {
    bsp::init(); // 内部依次调用 bsp::Dwt::init(168u) 与 bsp::log::init()
    // 其余基于实例的外设（CAN、USART、SPI 等）在各模块初始化时按需注册
}
```

## 回调任务工具（`bsp_tools.hpp` / `bsp_tools.cpp`）

`bsp::CallbackTask` 用于将耗时的数据解析或外设回调从中断上下文剥离到独立的 FreeRTOS 任务中执行，通过 `osSignalWait` 挂起并在中断中调用 `osSignalSet` 唤醒，从而提升系统实时性并确保高优先级任务按时调度。

```cpp
namespace bsp {

class CallbackTask {
public:
    using Callback = void (*)(void const *);
    static constexpr uint8_t kMaxSignalCount = 32u;
    static constexpr uint32_t kDefaultStackSize = 128u;

    static uint32_t create(const char *name,
                           Callback cbk,
                           void *instance,
                           osPriority priority,
                           uint32_t stack_size = kDefaultStackSize);
    static osThreadId threadId(uint8_t index) noexcept;
    static uint8_t count() noexcept;
};

} // namespace bsp
```

### 使用示例

```cpp
#include "bsp_tools.hpp"

static void SensorTaskCbk(void const *arg) {
    auto *sensor = static_cast<MySensor *>(const_cast<void *>(arg));
    sensor->process();
}

// 注册任务并获取对应的信号掩码（零堆分配，任务信息存于静态数组）
uint32_t sig = bsp::CallbackTask::create("sensor_cbk", SensorTaskCbk, &my_sensor, osPriorityAboveNormal);
osThreadId tid = bsp::CallbackTask::threadId(bsp::CallbackTask::count() - 1u);

// 在外设接收中断回调中唤醒任务
osSignalSet(tid, static_cast<int32_t>(sig));
```
