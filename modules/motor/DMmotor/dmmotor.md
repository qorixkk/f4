# DmMotor（达妙 DM 系列电机驱动模块）

`modules/motor/DMmotor/dmmotor.hpp` / `dmmotor.cpp` 对达妙（DM）系列电机进行了完整的 C++20 封装，类 `mod::DmMotor` 继承自 `mod::MotorBase`，提供 **普通 PID 模式（`ControlMode::Normal`）** 与 **MIT 阻抗模式（`ControlMode::Mit`）** 两种控制方式，零动态内存分配。

## 设定值单位

1. **位置环**：弧度制（`rad`）。
2. **速度环**：角速度（`rad/s`）。
3. **力矩**：`N·m`。

## 硬件与常量配置

使用达妙调试助手连接电机时，请核对以下参数并与 `mod::DmMotor` 中的常量保持一致：

- `PMAX` / `VMAX` / `TMAX`：对应 `kPosMin/kPosMax`（默认 `±π`）、`kVelMin/kVelMax`（默认 `±45.0f`）、`kTorqueMin/kTorqueMax`（默认 `±54.0f`）；`kKpMin..kKpMax` 为 `0..500`，`kKdMin..kKdMax` 为 `0..5`。
- `id`（即 `tx_id`）：受协议限制，请不超过 `0x0F`。
- `Master id`（即 `rx_id`）：电机反馈帧标准 ID。
- `timeout`：达妙电机内置硬件看门狗，推荐设为 `2000 ~ 10000`（`0.1 ~ 0.5 s`）；发生失能或通信丢失时，驱动内部会自动尝试清错并重新使能。
- `kMaxCount = 6`（静态池容量）、`kTaskCycle = 2`（任务分频周期，单位 ms）、`kOfflineRefreshThreshold = 50`（离线判定周期阈值）。

请确保 `modules/motor/motor_task.cpp` 中的 `mod::MotorTask::control()` 周期调用了 `mod::DmMotor::task()`。

## 核心类型与接口

- **头文件**：`#include "dmmotor.hpp"`

```cpp
namespace mod {

class DmMotor : public MotorBase {
public:
    enum class ErrState : uint8_t {
        Disable = 0x0, Enable = 0x1, OverVoltage = 0x8, UnderVoltage = 0x9,
        OverCurrent = 0xA, MosOverTemp = 0xB, MotorCoilOverTemp = 0xC,
        CommLost = 0xD, Overload = 0xE,
    };
    enum class ControlMode : uint8_t { Normal = 0, Mit = 1 };
    enum class Mode : uint8_t { Enable = 0xFC, Disable = 0xFD, SetZero = 0xFE, ClearErr = 0xFB };

    struct Measure {
        ErrState state = ErrState::Disable;
        float velocity = 0.0f;
        float last_position = 0.0f;
        float position = 0.0f;
        float total_position = 0.0f;
        float torque = 0.0f;
        float t_mos = 0.0f;
        float t_rotor = 0.0f;
        int32_t total_round = 0;
    };

    // 普通模式 / MIT 模式初始化与静态池注册
    bool init(const DmMotorInitConfig &config);
    bool init(const MitInitConfig &config);
    static DmMotor *registerInstance(const DmMotorInitConfig &config);
    static DmMotor *registerInstance(const MitInitConfig &config);

    // MotorBase 统一接口
    void enable() noexcept override;
    void stop() noexcept override;
    void setRef(float ref) noexcept override;
    [[nodiscard]] bool isOnline() const noexcept override;

    // 特殊模式与普通模式扩展接口
    void setMode(Mode cmd);
    void caliEncoder(); // 将当前位置设为编码器零点（不推荐运行中频繁调用）
    void setOuterLoop(CloseLoopType type) noexcept;
    void changeFeed(CloseLoopType loop, FeedbackSource type) noexcept;

    // MIT 模式接口
    void setMitAngle(float angle) noexcept;
    void setMitSpeed(float speed) noexcept;
    void setMitTorque(float torque) noexcept;
    void setMitParams(float kp, float kd) noexcept;

    // 反馈查询与周期任务
    [[nodiscard]] const Measure &measure() const noexcept;
    [[nodiscard]] ControlMode controlMode() const noexcept;
    [[nodiscard]] int rxRefreshDt() const noexcept;
    static void task();
};

} // namespace mod
```

> 急停请调用 `stop()`（软件清零输出并复位 PID），而非直接发送失能帧；多圈累计基于两次采样间转动不超过 `kPosMax` 的假设。

## 使用范例（C++20）

### 1. 普通串级 PID 模式

```cpp
#include "dmmotor.hpp"
#include "can.h"

static float imu_yaw_angle = 0.0f;
static float ff_speed      = 0.0f;
static float ff_torque     = 0.0f;

mod::DmMotorInitConfig cfg{
    .controller_param_init_config = {
        .other_angle_feedback_ptr = &imu_yaw_angle,
        .speed_feedforward_ptr    = &ff_speed,
        .force_feedforward_ptr    = &ff_torque,
        .speed_pid = {
            .k_p     = 5.0f,
            .k_i     = 1.0f,
            .k_d     = 0.0f,
            .out_max = 50.0f,
            .d_t     = 0.002f,
        },
        .angle_pid = {
            .k_p     = 2.0f,
            .k_i     = 0.0f,
            .k_d     = 0.5f,
            .out_max = 30.0f,
            .d_t     = 0.002f,
        },
    },
    .controller_setting_init_config = {
        .outer_loop_type       = mod::CloseLoopType::AngleLoop,
        .close_loop_type       = mod::CloseLoopType::AngleLoop | mod::CloseLoopType::SpeedLoop,
        .motor_reverse_flag    = mod::MotorDirection::Normal,
        .angle_feedback_source = mod::FeedbackSource::OtherFeed,
        .speed_feedback_source = mod::FeedbackSource::MotorFeed,
        .feedforward_flag      = mod::FeedforwardType::Speed | mod::FeedforwardType::Force,
    },
    .can_init_config = {
        .can_handle = &hcan1,
        .tx_id      = 0x01, // 必须 <= 0x0F
        .rx_id      = 0x16,
    },
};

mod::DmMotor *motor1 = mod::DmMotor::registerInstance(cfg);
motor1->setRef(3.14f);

// 动态切换为速度闭环
motor1->setOuterLoop(mod::CloseLoopType::SpeedLoop);
motor1->setRef(10.0f);
```

### 2. MIT 阻抗模式

```cpp
mod::MitInitConfig mit_cfg{
    .controller_param_init_config = {.kp = 100.0f, .kd = 5.0f},
    .motor_reverse_flag           = mod::MotorDirection::Normal,
    .can_init_config              = {
        .can_handle = &hcan1,
        .tx_id      = 0x02,
        .rx_id      = 0x18,
    },
};

mod::DmMotor *motor2 = mod::DmMotor::registerInstance(mit_cfg);
motor2->setMitAngle(0.5f);
motor2->setMitSpeed(0.0f);
motor2->setMitTorque(1.0f);
```

### 3. 读取反馈

```cpp
const auto &m = motor1->measure();
float pos    = m.total_position;
float vel    = m.velocity;
float torque = m.torque;
(void)pos; (void)vel; (void)torque;
```
