# shoot（`app::Shoot`）

发射机构应用位于 `application/shoot/shoot.hpp` / `shoot.cpp`，封装为 `app::Shoot` 单例类（不可拷贝、不可移动，零堆分配；对于双发射机构兵种，也可实例化两份 `Shoot` 对象），负责控制左右摩擦轮、拨盘电机及弹舱盖。

## 类与成员概览

- **入口接口**：`app::Shoot::instance()`、`init()`、`task()`
- **执行器**：
  - 左摩擦轮：`mod::DjiMotor friction_l_`（M3508，`CAN2`，`tx_id = 1`，`MotorDirection::Normal`，速度 + 电流双环）
  - 右摩擦轮：`mod::DjiMotor friction_r_`（M3508，`CAN2`，`tx_id = 2`，`MotorDirection::Reverse`，速度 + 电流双环）
  - 拨盘电机：`mod::DjiMotor loader_`（M2006，`CAN2`，`tx_id = 3`，英雄可换 M3508；初始化为 `CloseLoopType::SpeedLoop` 防止上电乱转）
  - 弹舱盖舵机：预留 `mod::ServoMotor lid_`
- **跨应用通信**：
  - 订阅 `mod::Topic<ShootCtrlCmd>`（`shoot_sub_`）接收 `app::RobotCmd` 的发射指令
  - 发布 `mod::Topic<ShootUploadData>`（`shoot_pub_`）回传发射机构状态
- **冷却计时**：使用 `bsp::Dwt::getTimelineMs()` 配合 `hibernate_time_` 与 `dead_time_` 控制单发/三连发不应期

## 工作流程

### 1. 初始化 `Shoot::init()`

1. 配置并初始化左右摩擦轮（`friction_l_` / `friction_r_`）与拨盘电机（`loader_`），拨盘默认外环设为 `CloseLoopType::SpeedLoop`。
2. 创建 `ShootUploadData` 发布者与 `ShootCtrlCmd` 订阅者。

### 2. 周期任务 `Shoot::task()`

1. 调用 `shoot_sub_->pop(shoot_cmd_recv_)` 获取最新发射控制指令。
2. **急停判定**：若 `shoot_cmd_recv_.shoot_mode == ShootMode::Off`，对 3 个电机全部调用 `stop()`；否则调用 `enable()`。
3. **不应期检查**（按需启用）：若 `hibernate_time_ + dead_time_ > bsp::Dwt::getTimelineMs()`，直接返回等待单发/三连发冷却完成。
4. **拨盘控制（`shoot_cmd_recv_.load_mode`）**：
   - `LoaderMode::Stop`：外环切为 `SpeedLoop`，`loader_.setRef(0.0f)` 快速刹停。
   - `LoaderMode::SingleBullet`：外环切为 `AngleLoop`，参考值设为 `loader_.measure().total_angle + kOneBulletDeltaAngle`，记录 `hibernate_time_` 并设 `dead_time_ = 150.0f` ms。
   - `LoaderMode::TripleBullet`：外环切为 `AngleLoop`，参考值增加 `3.0f * kOneBulletDeltaAngle`，设 `dead_time_ = 300.0f` ms。
   - `LoaderMode::BurstFire`：外环切为 `SpeedLoop`，按射频换算角速度 `shoot_rate * 360.0f * kReductionRatioLoader / 8.0f`。
   - `LoaderMode::Reverse`：外环切为 `SpeedLoop`，用于卡弹反转退弹（预留卡弹检测）。
5. **摩擦轮控制（`shoot_cmd_recv_.friction_mode`）**：开启时根据 `mod::BulletSpeed`（`SmallAmu15` / `SmallAmu18` / `SmallAmu30`）设定摩擦轮目标转速；关闭时两轮 `setRef(0.0f)`。
6. **弹舱盖控制（`shoot_cmd_recv_.lid_mode`）**：按 `LidMode::Open` / `LidMode::Close` 驱动弹舱舵机。
7. **发布反馈**：调用 `shoot_pub_.publish(shoot_feedback_data_)`。
