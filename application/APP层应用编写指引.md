# APP层应用编写指引

本指引面向需要在 `application/` 目录下新增应用（如抬升机构、机械臂、舵轮/平衡底盘）或适配新兵种的开发者，所有示例均基于框架当前的 **C++20 面向对象 + 零堆分配** 规范。

## 通信机制（`mod::Topic<T>`）

**应用之间不应该有任何包含关系，它们必须是平行工作的。** 框架通过 `modules/message_center/message_center.hpp` 提供的 `mod::Topic<T, Tag = void>` 模板实现类型安全、零堆分配的发布-订阅机制（**请勿使用全局变量跨应用传递数据！**）。

- `mod::Topic<T>::instance()` 为每种消息类型 `T` 提供全局唯一的静态话题通道（若同一结构体需要多个独立话题，可通过第二个模板参数 `Tag` 区分）。
- 发布者通过 `createPublisher()` 获取 `mod::Topic<T>::Publisher` 值对象，调用 `publish(msg)` 广播最新消息。
- 订阅者通过 `createSubscriber()` 获取 `mod::Topic<T>::Subscriber *`（最多 `kMaxSubscribers = 8` 个订阅者，由 `Topic` 内部 `std::array` 静态托管），调用 `pop(out)` 读取最新一帧数据。

```cpp
// 在发布方（如 app::RobotCmd::init()）
gimbal_cmd_pub_ = mod::Topic<GimbalCtrlCmd>::instance().createPublisher();
// 发布数据
gimbal_cmd_pub_.publish(gimbal_cmd_send_);

// 在订阅方（如 app::Gimbal::init()）
gimbal_sub_ = mod::Topic<GimbalCtrlCmd>::instance().createSubscriber();
// 读取最新数据（若有更新返回 true）
if (gimbal_sub_ != nullptr) {
    gimbal_sub_->pop(gimbal_cmd_recv_);
}
```

> 更多细节请参考 [message_center.md](../modules/message_center/message_center.md)。

## `robot_def.hpp`

`application/robot_def.hpp` 是整车的参数与接口契约文件，适配每台新机器人时都必须同步核对：

1. **板型与通信宏**：`ONE_BOARD` / `CHASSIS_BOARD` / `GIMBAL_BOARD`（三选一）以及 `VISION_USE_VCP` / `VISION_USE_UART`。
2. **机械与标定参数**：以 `inline constexpr` 定义在 `namespace app` 下（如 `kYawChassisAlignEcd`、`kPitchHorizonEcd`、`kWheelBase`、`kTrackWidth`、`kRadiusWheel`、`kReductionRatioWheel`、`kReductionRatioLoader`、`kNumPerCircle` 等）。
3. **强类型模式枚举**：使用 `enum class ... : uint8_t`（如 `RobotStatus`、`ChassisMode`、`GimbalMode`、`ShootMode`、`FrictionMode`、`LidMode`、`LoaderMode`、`UiMode`）。
4. **跨应用通信结构体**：用于 `mod::Topic<T>` 与 `mod::CanComm` 传输的数据结构（如 `ChassisCtrlCmd`、`ChassisUploadData`、`GimbalCtrlCmd`、`GimbalUploadData`、`ShootCtrlCmd`、`ShootUploadData`）均须使用 `#pragma pack(push, 1)` / `#pragma pack(pop)` 包裹，确保单字节对齐、便于双板 CAN 字节流直接收发：

```cpp
namespace app {

#pragma pack(push, 1)
struct LiftCtrlCmd {
    float target_height = 0.0f;
    uint8_t enable = 0;
};

struct LiftUploadData {
    float current_height = 0.0f;
    uint8_t limit_switch = 0;
};
#pragma pack(pop)

} // namespace app
```

## 应用类标准写法

每个应用放在 `application/<app_name>/` 下，遵循以下 C++20 单例模式（零堆分配、禁止拷贝与移动）：

```cpp
// application/lift/lift.hpp
#pragma once

#include "dji_motor.hpp"
#include "message_center.hpp"
#include "robot_def.hpp"

namespace app {

class Lift {
public:
    static Lift &instance() noexcept;

    Lift(const Lift &)            = delete;
    Lift &operator=(const Lift &) = delete;
    Lift(Lift &&)                 = delete;
    Lift &operator=(Lift &&)      = delete;

    void init();
    void task();

private:
    Lift() = default;

    mod::DjiMotor lift_motor_{};
    mod::Topic<LiftUploadData>::Publisher lift_pub_{};
    mod::Topic<LiftCtrlCmd>::Subscriber *lift_sub_ = nullptr;
    LiftCtrlCmd cmd_recv_{};
    LiftUploadData feed_data_{};
};

} // namespace app
```

然后在 `application/robot.cpp` 的 `app::Robot::init()` 与 `app::Robot::task()` 中按条件编译接入 `Lift::instance().init()` 与 `Lift::instance().task()` 即可。

## 四大核心应用职责

### `app::RobotCmd`（`application/cmd/`）

整车控制中枢（大脑）。汇总遥控器（`mod::RemoteControl`）、键鼠、视觉上位机（`mod::MasterProcess`）及各应用上传的反馈数据，将原始输入映射为**具体的、定量的**控制指令（速度、目标角度、发射模式等）并发布给其他应用。同时负责 `emergencyHandler()` 急停处理，在遥控器拨轮急停或关键模块掉线时切断所有执行机构输出。

### `app::Gimbal`（`application/gimbal/`）

云台应用。包含 yaw / pitch 两个 `mod::DjiMotor`（GM6020）和板载 IMU 数据指针（来自 `mod::Ins::instance().init()`）。订阅 `GimbalCtrlCmd`，根据 `GimbalMode` 切换使能/反馈源并调用 `setRef()` 设定目标值；将 IMU 姿态与 yaw 单圈编码器角度封装为 `GimbalUploadData` 发布给 `RobotCmd`。

### `app::Shoot`（`application/shoot/`）

发射机构应用。包含左右两个摩擦轮电机（M3508）、一个拨盘电机（M2006/M3508）及可选弹舱盖舵机（`mod::ServoMotor`）。拨盘初始化为 `CloseLoopType::SpeedLoop` 防止上电乱转；运行期根据 `ShootCtrlCmd` 切换 `LoaderMode`（停止 / 单发 / 三连发 / 连发 / 反转）、设定摩擦轮弹速与弹舱开合。对于双发射机构兵种，可将 `Shoot` 实例化为两份对象。

### `app::Chassis`（`application/chassis/`）

底盘应用。包含 4 个带功率限制模型的 `mod::PowerMotor`（M3508）、超级电容 `mod::SuperCap`、缓冲能量 PID `alg::Pid` 以及裁判系统 UI 任务 `mod::RefereeUiTask`。订阅 `ChassisCtrlCmd`（双板模式下通过 `mod::CanComm` 接收），完成云台系到底盘系的旋转变换、麦克纳姆轮运动学解算与功率限制，并回传 `ChassisUploadData`。

### 扩展应用示例（如工程 `lift`）

以工程机器人抬升机构为例，可在 `application/lift/` 下新增 `app::Lift`，封装气缸/电磁阀/电机/推杆等模块，在 `robot_def.hpp` 中定义 `LiftCtrlCmd` 与 `LiftUploadData`，通过 `mod::Topic` 与 `app::RobotCmd` 解耦交互。

## 双板与多板兼容

框架通过 `robot_def.hpp` 中的条件编译宏支持单板、双板及多板扩展：

- **单板（`ONE_BOARD`）**：全部 4 个应用运行在同一块主控板上，互相通过 `mod::Topic<T>` 通信。
- **双板（`GIMBAL_BOARD` + `CHASSIS_BOARD`）**：云台板运行 `RobotCmd`、`Gimbal`、`Shoot`，底盘板运行 `Chassis` 与裁判系统；`RobotCmd` 与 `Chassis` 之间自动切换为 `mod::CanComm` 跨板收发 `ChassisCtrlCmd` 与 `ChassisUploadData`。
- **多板扩展**：可在 `robot_def.hpp` 新增板型宏，并在 `robot.cpp` 与 `robot_cmd.cpp` 中增加对应的条件编译分支与 `mod::CanComm` 通道。
