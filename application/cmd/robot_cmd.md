# robot_cmd（`app::RobotCmd`）

机器人核心指令应用位于 `application/cmd/robot_cmd.hpp` / `robot_cmd.cpp`，封装为 `app::RobotCmd` 单例类（不可拷贝、不可移动，零堆分配），是整车的控制中枢。负责汇总遥控器、键鼠、视觉上位机及其他应用的反馈信息，统一解析为定量的控制指令并发布给 `Chassis`、`Gimbal`、`Shoot`。

## 类与成员概览

- **入口接口**：`app::RobotCmd::instance()`、`init()`、`task()`
- **只读状态查询**：`robotState()`、`chassisCmd()`、`gimbalCmd()`、`shootCmd()`、`zdtStepCmd()`
- **核心模块**：
  - 遥控器：`mod::RemoteControl::instance().init(&huart3)`（DT7 / DR16）
  - 视觉上位机：`mod::MasterProcess::instance().visionInit(...)`（`VISION_USE_UART` 走 `huart1`，`VISION_USE_VCP` 走 USB 虚拟串口）
  - 步进电机示例：`mod::StepMotor step_motor1_`（张大头 Emm_V5.0，`CAN1`，地址 `1`）
- **跨应用通信**：
  - 云台话题：`mod::Topic<GimbalCtrlCmd>::Publisher` / `mod::Topic<GimbalUploadData>::Subscriber *`
  - 发射话题：`mod::Topic<ShootCtrlCmd>::Publisher` / `mod::Topic<ShootUploadData>::Subscriber *`
  - 底盘通道：单板（`ONE_BOARD`）使用 `mod::Topic<ChassisCtrlCmd>` / `mod::Topic<ChassisUploadData>`；双板云台端（`GIMBAL_BOARD`）使用 `mod::CanComm cmd_can_comm_`（`CAN1`，`tx_id = 0x312`、`rx_id = 0x311`）

## 运行流程

在 `app::RobotCmd::task()`（默认 200 Hz，须高于视觉发送频率）中按顺序执行：

1. **拉取各应用反馈**：从 `chassis_feed_sub_`（或 `cmd_can_comm_.getAs<ChassisUploadData>()`）、`shoot_feed_sub_`、`gimbal_feed_sub_` 获取最新反馈数据。
2. **计算云台-底盘偏角**：调用 `calcOffsetAngle()`，根据 `gimbal_fetch_data_.yaw_motor_single_round_angle` 与 `robot_def.hpp` 中的 `kYawChassisAlignEcd` / `kYawEcdGreaterThan4096` 计算单圈对齐误差 `chassis_cmd_send_.offset_angle`。
3. **解析输入源**：读取 `mod::RemoteControl::instance().data()`，依据遥控器左侧开关决定调用 `remoteControlSet()`（左侧开关 `[下]`）或 `mouseKeySet()`（左侧开关 `[上]`）。
4. **急停与安全保护**：调用 `emergencyHandler()`。当遥控器拨轮向下打过半（`rc.rc.dial > 300`）或处于 `RobotStatus::Stop` 时，强制将 `gimbal_mode` / `chassis_mode` 设为 `ZeroForce`、`shoot_mode` / `friction_mode` 设为 `Off`、`load_mode` 设为 `Stop`；将右侧开关拨至 `[上]` 可恢复至 `RobotStatus::Ready`。
5. **步进电机控制**：调用 `step_motor1_.applySpeedCmd(zdt_step_cmd_)` 下发步进速度指令。
6. **发布控制命令**：通过 `Topic::Publisher::publish()`（以及双板下的 `cmd_can_comm_.send()`）将 `chassis_cmd_send_`、`shoot_cmd_send_`、`gimbal_cmd_send_` 推送给各执行应用。

## 操控映射说明

### 遥控器控制模式（`remoteControlSet()`）

- **左侧拨轮（`rc.rc.dial`）**：
  - 向下拨超过一半（`> 300`）：触发紧急停止（`RobotStatus::Stop`）
  - 向上拨（`< -100`）：开启摩擦轮（`FrictionMode::On`）
  - 向上拨到底（`< -500`）：开启连发拨弹（`LoaderMode::BurstFire`）
- **左侧开关（`switch_left`）**：
  - `[上]`：键鼠控制模式
  - `[中]`：视觉自瞄模式（未识别到目标时仍可使用左摇杆控制云台）
  - `[下]`：纯遥控器控制模式（左摇杆控制云台 yaw/pitch，右摇杆控制底盘 vx/vy）
- **右侧开关（`switch_right`）**：
  - `[上]`：解除急停恢复运行（`RobotStatus::Ready`，同时预留弹舱打开逻辑）
  - `[中]`：底盘云台分离（`ChassisMode::NoFollow` + `GimbalMode::FreeMode`）
  - `[下]`：底盘自旋与陀螺仪云台模式（`ChassisMode::Rotate` + `GimbalMode::GyroMode`）

### 键鼠控制模式（`mouseKeySet()`）

遥控器左侧开关拨到 `[上]` 进入键鼠控制模式：

| 按键 / 输入 | 功能 |
|---|---|
| `W` / `S` / `A` / `D` | 底盘前后左右移动 |
| 鼠标 `X` / `Y` | 云台 yaw / pitch 角度增量控制 |
| `Z` | 循环切换弹速（`SmallAmu15` / `SmallAmu18` / `SmallAmu30`） |
| `E` | 循环切换拨盘模式（`Stop` / `SingleBullet` / `TripleBullet` / `BurstFire`） |
| `R` | 切换弹舱盖开合（`LidMode::Open` / `LidMode::Close`） |
| `F` | 开关摩擦轮（`FrictionMode::Off` / `FrictionMode::On`） |
| `C` | 循环切换底盘速度挡位（`40` / `60` / `80` / `100`） |
| `Shift` | 预留超功率加速（消耗缓冲能量） |
