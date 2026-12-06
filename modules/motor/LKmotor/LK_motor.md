# LkMotor（瓴控 LK9025 电机驱动模块）

`modules/motor/LKmotor/LK9025.hpp` / `LK9025.cpp` 实现了瓴控 LK9025 电机的 C++20 驱动封装，类 `mod::LkMotor` 继承自 `mod::MotorBase`，内置三环 `alg::Pid` 闭环控制与 `mod::Daemon` 离线检测，零动态内存分配。

## 硬件与协议说明

- 详细协议请查阅同目录 [LK-TECH电机CAN协议说明V2_3.pdf](LK-TECH电机CAN协议说明V2_3.pdf)。
- 报文格式与反馈报文参考：
  - ![报文格式](报文格式.png)
  - ![反馈报文](反馈报文.png)
- 由于电机驱动内部已集成三环 PID 计算，通常只需使用多电机转矩/电流控制帧（`kMultiMotorTxId = 0x280U`）。
- **多电机模式限制**：单条 CAN 总线最多支持 `kMaxCount = 4` 个电机（`motor_id` 为 `1 ~ 4`），控制发送帧 ID 固定为 `0x280`，电机反馈接收 ID 为 `0x140 + id`（`kRxBaseId = 0x140U`）。请先通过串口使用 LK Motor Tool 上位机配置为多电机模式。
- **适配其他型号 LK 电机**：仅需根据目标电机的编码器位数与转矩常数调整 `kEcdAngleCoef`、`kCurrentTorqueCoef` 及 `decode()` 中的反馈解析。

## 核心类型与接口

- **头文件**：`#include "LK9025.hpp"`
- **关键常量**：
  - `kMaxCount = 4`、`kCurrentMin = -2000`、`kCurrentMax = 2000`
  - `kCurrentSmoothCoef = 0.9f`、`kSpeedSmoothCoef = 0.85f`
  - `kEcdAngleCoef = 360.0f / 65536.0f`（deg/cnt）、`kCurrentTorqueCoef = 0.00512f`
  - `kMultiMotorTxId = 0x280U`、`kRxBaseId = 0x140U`

```cpp
namespace mod {

class LkMotor : public MotorBase {
public:
    struct Measure {
        uint16_t last_ecd = 0;
        uint16_t ecd = 0;
        float angle_single_round = 0.0f; // 单圈角度 (deg)
        float speed_rads = 0.0f;         // 转速 (rad/s)
        int16_t real_current = 0;        // 实际电流
        uint8_t temperature = 0;         // 温度 (°C)
        float total_angle = 0.0f;        // 多圈累计角度 (deg)
        int32_t total_round = 0;         // 累计圈数
        float feed_dt = 0.0f;
        uint32_t feed_dwt_cnt = 0;
    };

    bool init(const MotorInitConfig &config);
    static LkMotor *registerInstance(const MotorInitConfig &config);

    void enable() noexcept override;
    void stop() noexcept override;
    void setRef(float ref) noexcept override;
    [[nodiscard]] bool isOnline() const noexcept override;

    void setOuterLoop(CloseLoopType type) noexcept;
    [[nodiscard]] const Measure &measure() const noexcept;

    static void control(); // 在 mod::MotorTask::control() 中周期调用
};

} // namespace mod
```

## 使用范例（C++20）

```cpp
#include "LK9025.hpp"
#include "can.h"

mod::MotorInitConfig cfg{
    .controller_param_init_config = {
        .speed_pid = {.k_p = 80.0f, .k_i = 5.0f, .out_max = 2000.0f, .d_t = 0.001f},
        .angle_pid = {.k_p = 15.0f, .k_d = 0.5f, .out_max = 30.0f, .d_t = 0.001f},
    },
    .controller_setting_init_config = {
        .outer_loop_type       = mod::CloseLoopType::AngleLoop,
        .close_loop_type       = mod::CloseLoopType::AngleLoop | mod::CloseLoopType::SpeedLoop,
        .motor_reverse_flag    = mod::MotorDirection::Normal,
        .angle_feedback_source = mod::FeedbackSource::MotorFeed,
        .speed_feedback_source = mod::FeedbackSource::MotorFeed,
    },
    .motor_type = mod::MotorType::LK9025,
    .can_init_config = {
        .can_handle = &hcan1,
        .tx_id      = 1, // 电机 ID (1..4)，自动映射接收 ID = 0x140 + id
    },
};

mod::LkMotor *lk = mod::LkMotor::registerInstance(cfg);
lk->setRef(45.0f);
```
