/**
 * @file gimbal.hpp
 * @brief 云台应用
 */

#pragma once

#include "dji_motor.hpp"
#include "ins_task.hpp"
#include "message_center.hpp"
#include "robot_def.hpp"

namespace app {

class Gimbal {
public:
    static Gimbal &instance() noexcept;

    Gimbal(const Gimbal &)            = delete;
    Gimbal &operator=(const Gimbal &) = delete;
    Gimbal(Gimbal &&)                 = delete;
    Gimbal &operator=(Gimbal &&)      = delete;

    /**
     * @brief 初始化云台，会被 Robot::init() 调用
     */
    void init();

    /**
     * @brief 云台任务
     */
    void task();

private:
    Gimbal() = default;

    const mod::AttitudeData *gimbal_imu_data_ = nullptr; // 云台 IMU 数据
    mod::DjiMotor yaw_motor_{};
    mod::DjiMotor pitch_motor_{};

    mod::Topic<GimbalUploadData>::Publisher gimbal_pub_{};           // 云台应用消息发布者（云台反馈给 cmd）
    mod::Topic<GimbalCtrlCmd>::Subscriber *gimbal_sub_ = nullptr;    // cmd 控制消息订阅者
    GimbalUploadData gimbal_feedback_data_{};                        // 回传给 cmd 的云台状态信息
    GimbalCtrlCmd gimbal_cmd_recv_{};                                // 来自 cmd 的控制信息
};

} // namespace app
