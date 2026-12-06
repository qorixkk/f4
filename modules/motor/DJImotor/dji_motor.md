# DjiMotor（DJI 智能电机驱动模块）

`modules/motor/DJImotor/dji_motor.hpp` / `dji_motor.cpp` 实现了对 DJI 智能电机（`M3508`、`M2006`、`GM6020`）的 C++20 封装，类 `mod::DjiMotor` 继承自统一电机抽象基类 `mod::MotorBase`（定义于 `modules/motor/motor_def.hpp`）。

> 建议通过 RoboMaster Assistant 将电机的反馈频率统一设置为 500 Hz 或与 `mod::MotorTask::control()` 调度频率匹配，避免单条 CAN 总线负载过高导致帧错误或仲裁失败。

## 核心特性

- **继承体系**：`mod::DjiMotor : public mod::MotorBase`，统一支持 `enable()`、`stop()`、`setRef(float)`、`isOnline()`、`isEnabled()` 接口。
- **零动态内存分配**：支持作为类成员/静态对象调用 `init(const MotorInitConfig &)`，也支持通过 `registerInstance(const MotorInitConfig &)` 从静态池分配（容量 `kMaxCount = 12`）。
- **6 组 CAN 分组发送**：自动按 `CAN1/CAN2 × {0x1FF, 0x200, 0x2FF}` 分组打包发送，并检测同总线 ID 冲突。
- **三环串级控制**：内置基于 `alg::Pid` 的角度环 / 速度环 / 电流环串级计算、前馈注入、反馈源动态切换、方向翻转与一阶低通滤波（`kSpeedSmoothCoef = 0.85f`、`kCurrentSmoothCoef = 0.9f`）。
- **离线监测**：内置 `mod::Daemon` 守护对象。
- **底盘功率控制扩展**：若底盘轮毂电机需要二次功率限制模型，请使用同级 `modules/motor/power_control.hpp` 中的 `mod::PowerMotor`（同样继承自 `mod::MotorBase`）。

## 设定值与反馈单位

1. **位置环**：角度制（`angle_single_round` 为 `0 ~ 360°`，`total_angle` 为多圈累计角度，单位 `deg`）。
2. **速度环**：角速度，单位 `deg/s`（`speed_aps`）。
3. **电流/电压指令范围**：
   - `GM6020`：`-30000 ~ 30000`
   - `M3508`：`-16384 ~ 16384`（对应 `-20 A ~ 20 A`）
   - `M2006`：`-10000 ~ 10000`（对应 `-10 A ~ 10 A`）

## 核心接口

- **头文件**：`#include "dji_motor.hpp"`（通用配置结构体与枚举位于 `motor_def.hpp`）

```cpp
namespace mod {

class DjiMotor : public MotorBase {
public:
    static constexpr std::size_t kMaxCount = 12;
    static constexpr std::size_t kSenderGroupCount = 6;
    static constexpr float kSpeedSmoothCoef   = 0.85f;
    static constexpr float kCurrentSmoothCoef = 0.9f;
    static constexpr float kEcdAngleCoef      = 0.043945f; // 360.0f / 8192.0f

    struct Measure {
        uint16_t last_ecd = 0;
        uint16_t ecd = 0;
        float angle_single_round = 0.0f; // 单圈角度 (deg)
        float speed_aps = 0.0f;          // 角速度 (deg/s)
        int16_t real_current = 0;        // 实际电流
        uint8_t temperature = 0;         // 温度 (°C)
        float total_angle = 0.0f;        // 多圈累计角度 (deg)
        int32_t total_round = 0;         // 多圈累计圈数
    };

    bool init(const MotorInitConfig &config);
    static DjiMotor *registerInstance(const MotorInitConfig &config);
    static void control(); // 在 mod::MotorTask::control() 中周期调用

    void enable() noexcept override;
    void stop() noexcept override;
    void setRef(float ref) noexcept override;
    bool isOnline() const noexcept override;

    void outerLoop(CloseLoopType outer_loop) noexcept;
    void changeFeed(CloseLoopType loop, FeedbackSource source) noexcept;

    [[nodiscard]] const Measure &measure() const noexcept;
    [[nodiscard]] MotorType motorType() const noexcept;
    [[nodiscard]] float dt() const noexcept;
    [[nodiscard]] uint32_t motorId() const noexcept;
    [[nodiscard]] MotorController &controller() noexcept;
    [[nodiscard]] MotorControlSetting &settings() noexcept;
};

} // namespace mod
```

### 通用配置枚举（`motor_def.hpp`）

- `mod::MotorType`：`GM6020`、`M3508`、`M2006`
- `mod::CloseLoopType`（支持 `|` 按位组合）：`OpenLoop`、`CurrentLoop`、`SpeedLoop`、`AngleLoop`、`SpeedAndCurrentLoop`、`AngleAndSpeedLoop`、`AllThreeLoop`
- `mod::FeedbackSource`：`MotorFeed`、`OtherFeed`（使用外部反馈如 IMU 时，需同时在 `MotorControllerConfig` 中配置 `other_angle_feedback_ptr` / `other_speed_feedback_ptr`）
- `mod::MotorDirection` / `mod::FeedbackDirection`：`Normal`、`Reverse`
- `mod::FeedforwardType`（支持 `|` 按位组合）：`None`、`Current`、`Speed`、`Force`、`CurrentAndSpeed`

> 注意：`can_init_config.tx_id` 直接填写电机 ID（`1 ~ 8`，即 M3508/M2006 电调闪动次数或 GM6020 拨码值），`DjiMotor::init()` 会自动计算实际 CAN 发送分组与接收 ID（M3508/M2006 为 `0x200 + id`，GM6020 为 `0x204 + id`）。

## 使用范例（C++20）

```cpp
#include "dji_motor.hpp"
#include "can.h"

mod::MotorInitConfig cfg{
    .controller_param_init_config = {
        .speed_pid = {
            .k_p     = 10.0f,
            .k_i     = 0.5f,
            .k_d     = 0.0f,
            .out_max = 10000.0f,
            .d_t     = 0.001f,
        },
        .angle_pid = {
            .k_p     = 20.0f,
            .k_i     = 0.0f,
            .k_d     = 0.5f,
            .out_max = 500.0f,
            .d_t     = 0.001f,
        },
    },
    .controller_setting_init_config = {
        .outer_loop_type       = mod::CloseLoopType::AngleLoop,
        .close_loop_type       = mod::CloseLoopType::AngleLoop | mod::CloseLoopType::SpeedLoop,
        .motor_reverse_flag    = mod::MotorDirection::Normal,
        .angle_feedback_source = mod::FeedbackSource::MotorFeed,
        .speed_feedback_source = mod::FeedbackSource::MotorFeed,
    },
    .motor_type = mod::MotorType::GM6020,
    .can_init_config = {
        .can_handle = &hcan1,
        .tx_id      = 6, // GM6020 拨码 ID = 6
    },
};

mod::DjiMotor *yaw_motor = mod::DjiMotor::registerInstance(cfg);

// 运行时控制
yaw_motor->setRef(90.0f);
yaw_motor->changeFeed(mod::CloseLoopType::AngleLoop, mod::FeedbackSource::OtherFeed);
float cur_speed = yaw_motor->measure().speed_aps;
(void)cur_speed;
```

在 1 kHz RTOS 电机任务中调用 `mod::MotorTask::control()`（其内部调用 `mod::DjiMotor::control()`）即可自动完成所有已注册电机的串级 PID 计算与分组 CAN 下发。
