# chassis（`app::Chassis`）

底盘应用位于 `application/chassis/chassis.hpp` / `chassis.cpp`，封装为 `app::Chassis` 单例类（不可拷贝、不可移动，零堆分配），负责接收 `app::RobotCmd` 下发的运动控制指令，完成云台系到底盘系的坐标变换、麦克纳姆轮运动学解算与二次功率限制控制。

> 坐标系约定：右手系，平面视图中底盘正前方为 `x` 正方向，右侧为 `y` 正方向，逆时针旋转为角度正方向。  
> `@Todo`：后续通过条件编译支持麦轮 / 全向轮 / 舵轮 / 平衡底盘切换（预留头 `mecanum.h`、`steering.h`、`balance.h`）。

## 类与成员概览

- **入口接口**：`app::Chassis::instance()`、`init()`、`task()`
- **轮毂电机**：4 个 `mod::PowerMotor`（M3508，`CloseLoopType::SpeedLoop`），挂载于 `CAN1`（`motor_lf_` ID 1、`motor_rf_` ID 2、`motor_rb_` ID 3、`motor_lb_` ID 4）
- **外设与辅助模块**：
  - 裁判系统与 UI：`mod::RefereeUiTask::instance().init(&huart6, &ui_data_)`（返回 `mod::RefereeInfo *referee_data_`）
  - 超级电容：`mod::SuperCap cap_`（`CAN2`，`tx_id = 0x302`、`rx_id = 0x301`）
  - 缓冲能量 PID：`alg::Pid buffer_pid_`
- **跨应用通信**：
  - 单板模式（`ONE_BOARD`）：通过 `mod::Topic<ChassisCtrlCmd>::Subscriber *chassis_sub_` 订阅控制命令，通过 `mod::Topic<ChassisUploadData>::Publisher chassis_pub_` 发布反馈数据
  - 双板模式（`CHASSIS_BOARD`）：初始化底盘板载 IMU（`mod::Ins::instance().init()`），并通过 `mod::CanComm chassis_can_comm_`（`CAN2`，`tx_id = 0x311`、`rx_id = 0x312`）与云台板交互

## 工作流程

### 1. 初始化 `Chassis::init()`

由 `app::Robot::init()` 在关闭中断状态下调用，依次完成：
1. 配置并初始化 4 个 `mod::PowerMotor` 实例（`motor_lf_` / `motor_rf_` / `motor_lb_` / `motor_rb_`）。
2. 初始化裁判系统与 UI 任务（`huart6`）、缓冲能量 `alg::Pid` 及超级电容 `mod::SuperCap`。
3. 按 `ONE_BOARD` / `CHASSIS_BOARD` 宏初始化 `mod::Topic` 发布订阅或 `mod::CanComm` + 底盘 IMU。

### 2. 周期任务 `Chassis::task()`

由 `app::Robot::task()` 在 `robottask`（200 Hz）中周期调用：

1. **接收控制命令**：单板调用 `chassis_sub_->pop(chassis_cmd_recv_)`；双板调用 `chassis_can_comm_.getAs<ChassisCtrlCmd>()`。
2. **更新功率上限**：从 `referee_data_->game_robot_state.chassis_power_limit` 读取裁判系统当前功率限制，调用 `mod::PowerMotor::setPowerLimit(...)`。
3. **使能 / 急停判定**：当 `chassis_mode == ChassisMode::ZeroForce` 时对 4 个轮毂电机调用 `stop()`；否则调用 `enable()`。
4. **旋转角速度计算**：
   - `ChassisMode::NoFollow`：`wz = 0.0f`（底盘不转，保持全向机动）
   - `ChassisMode::FollowGimbalYaw`：按云台-底盘夹角 `offset_angle` 的二次项计算跟随角速度
   - `ChassisMode::Rotate`：小陀螺自旋模式
5. **坐标变换**：利用 `arm_cos_f32` / `arm_sin_f32` 按 `offset_angle` 将云台系速度 `(vx, vy)` 投影到底盘坐标系 `(chassis_vx_, chassis_vy_)`。
6. **正运动学解算**：调用 `mecanumCalculate()` 计算四轮目标转速 `vt_lf_`、`vt_rf_`、`vt_lb_`、`vt_rb_`。
7. **功率限制与目标下发**：调用 `limitChassisOutput()`，对 4 个 `mod::PowerMotor` 执行 `setRef()`（实际二次功率模型限幅在 1 kHz 的 `mod::PowerMotor::control()` 中执行）。
8. **速度估计与反馈发布**：调用 `estimateSpeed()`（预留逆运动学与 IMU 融合接口），随后通过 `chassis_pub_.publish(chassis_feedback_data_)` 或 `chassis_can_comm_.send(...)` 回传反馈数据。
