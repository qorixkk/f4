# gimbal（`app::Gimbal`）

云台应用位于 `application/gimbal/gimbal.hpp` / `gimbal.cpp`，封装为 `app::Gimbal` 单例类（不可拷贝、不可移动，零堆分配），负责结合板载 IMU 姿态数据驱动 yaw / pitch 双轴 GM6020 电机，并将云台姿态与 yaw 编码器单圈角度反馈给 `app::RobotCmd`。

## 类与成员概览

- **入口接口**：`app::Gimbal::instance()`、`init()`、`task()`
- **传感器与电机**：
  - 板载 IMU 数据：`const mod::AttitudeData *gimbal_imu_data_`（通过 `mod::Ins::instance().init()` 获取）
  - Yaw 轴电机：`mod::DjiMotor yaw_motor_`（GM6020，`CAN1`，`tx_id = 1`），外环角度 + 内环速度串级闭环，默认反馈指针指向 `gimbal_imu_data_->yaw_total_angle` 与 `gimbal_imu_data_->gyro[2]`
  - Pitch 轴电机：`mod::DjiMotor pitch_motor_`（GM6020，`CAN2`，`tx_id = 2`），外环角度 + 内环速度串级闭环，默认反馈指针指向 `gimbal_imu_data_->pitch` 与 `gimbal_imu_data_->gyro[0]`
- **跨应用通信**：
  - 订阅 `mod::Topic<GimbalCtrlCmd>`（`gimbal_sub_`）接收来自 `app::RobotCmd` 的控制指令
  - 发布 `mod::Topic<GimbalUploadData>`（`gimbal_pub_`）向 `app::RobotCmd` 回传 IMU 姿态与 yaw 单圈角度

## 工作流程

### 1. 初始化 `Gimbal::init()`

1. 先调用 `mod::Ins::instance().init()` 初始化 IMU，拿到姿态结构体地址并填入 `yaw_config` / `pitch_config` 的 `other_angle_feedback_ptr` 与 `other_speed_feedback_ptr`。
2. 配置 `alg::Pid::Config`（启用 `DFirst::Enable` 微分先行）与 `CloseLoopType::AngleLoop | CloseLoopType::SpeedLoop`，调用 `yaw_motor_.init()` 与 `pitch_motor_.init()`。
3. 创建 `GimbalUploadData` 发布者与 `GimbalCtrlCmd` 订阅者。

### 2. 周期任务 `Gimbal::task()`

1. 调用 `gimbal_sub_->pop(gimbal_cmd_recv_)` 获取最新云台控制命令。
2. 根据 `gimbal_cmd_recv_.gimbal_mode` 切换云台工作状态：
   - `GimbalMode::ZeroForce`：调用 `yaw_motor_.stop()` 与 `pitch_motor_.stop()` 切断输出。
   - `GimbalMode::GyroMode` / `GimbalMode::FreeMode`：调用 `enable()`，通过 `changeFeed()` 设定角度环与速度环反馈来源（当前均使用 `FeedbackSource::OtherFeed` 即 IMU 反馈），再调用 `setRef()` 下发 `gimbal_cmd_recv_.yaw` 与 `gimbal_cmd_recv_.pitch`。
3. （预留）在设定参考值后叠加 pitch 重力补偿前馈力矩。
4. 填充 `gimbal_feedback_data_`（拷贝 `*gimbal_imu_data_` 并写入 `yaw_motor_.measure().angle_single_round`），调用 `gimbal_pub_.publish(gimbal_feedback_data_)` 发布反馈。
