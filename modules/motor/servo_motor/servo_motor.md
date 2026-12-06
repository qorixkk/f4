# ServoMotor（总线舵机与 PWM 舵机驱动模块）

`modules/motor/servo_motor/servo_motor.hpp` / `servo_motor.cpp` 定义在 `namespace mod` 下的 `mod::ServoMotor` 类中，同时支持 **串口总线舵机（`ServoType::Bus`）** 与 **PWM 舵机（`ServoType::Pwm`）**，采用静态对象池管理（容量 `kMaxCount = 7`），零动态内存分配。

## 核心类型与接口

- **头文件**：`#include "servo_motor.hpp"`
- **协议常量（总线舵机）**：`kFrameFirst = 0x55`、`kFrameSecond = 0x55`、`kMoveCmd = 0x03`、`kUnloadCmd = 0x14`、`kPosReadCmd = 0x15`

```cpp
namespace mod {

class ServoMotor {
public:
    static constexpr std::size_t kMaxCount = 7;

    enum class ServoType : uint8_t {
        None = 0,
        Bus  = 1,
        Pwm  = 2,
    };

    struct Config {
        bsp::PwmChannel::Config pwm_init_config{};
        ServoType servo_type             = ServoType::None;
        UART_HandleTypeDef *usart_handle = nullptr;
        uint8_t servo_id                 = 0;
    };

    bool init(const Config &config);
    static ServoMotor *registerInstance(const Config &config);

    void setAngle(float angle); // Bus 类型发串口位置帧，Pwm 类型设占空比
    void requestAngleRead();    // 发送总线舵机位置读取指令（仅 Bus 类型）
    void unload();              // 发送总线舵机卸力指令（仅 Bus 类型）

    [[nodiscard]] uint8_t servoId() const noexcept;
    [[nodiscard]] float angle() const noexcept;
    [[nodiscard]] uint16_t recvAngle() const noexcept;
    [[nodiscard]] ServoType type() const noexcept;
    [[nodiscard]] bool isInitialized() const noexcept;
};

} // namespace mod
```

## 使用范例（C++20）

```cpp
#include "servo_motor.hpp"
#include "tim.h"

// 1. PWM 舵机示例（例如 50 Hz 弹舱舵机）
mod::ServoMotor::Config pwm_cfg{
    .pwm_init_config = {
        .htim      = &htim1,
        .channel   = TIM_CHANNEL_1,
        .period    = 0.02f, // 20 ms (50 Hz)
        .dutyratio = 0.075f,
    },
    .servo_type = mod::ServoMotor::ServoType::Pwm,
};
mod::ServoMotor *lid_servo = mod::ServoMotor::registerInstance(pwm_cfg);
lid_servo->setAngle(0.05f); // 设置目标占空比

// 2. 总线舵机示例
mod::ServoMotor::Config bus_cfg{
    .servo_type   = mod::ServoMotor::ServoType::Bus,
    .usart_handle = &huart1,
    .servo_id     = 1,
};
mod::ServoMotor *bus_servo = mod::ServoMotor::registerInstance(bus_cfg);
bus_servo->setAngle(500.0f);
bus_servo->requestAngleRead();
```

## PWM 舵机基础知识（以 SG90 为例）

SG90 舵机工作在 **50 Hz（周期 20 ms）** 的 PWM 信号下，高电平脉宽范围 `0.5 ms ~ 2.5 ms` 线性对应 `0° ~ 180°`：

| 高电平脉宽 | 对应角度 | 占空比 |
|---|---|---|
| `0.5 ms` | `0°` | `2.5%` |
| `1.0 ms` | `45°` | `5.0%` |
| `1.5 ms` | `90°` | `7.5%` |
| `2.0 ms` | `135°` | `10.0%` |
| `2.5 ms` | `180°` | `12.5%` |

根据定时器周期公式：

$$T_{\text{out}} = \frac{(\text{PSC} + 1) \times (\text{ARR} + 1)}{T_{\text{clk}}}$$

当定时器时钟为 `168 MHz` 时，设置 `Prescaler = 168 - 1`、`Counter Period = 20000 - 1` 即可得到 `50 Hz` PWM；例如比较值 `1200 / 20000` 对应占空比 `6%`（脉宽 `1.2 ms`），约对应 `63°`。
