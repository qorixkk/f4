#pragma once

#include "robot_def.hpp"

#include "can_comm.hpp"
#include "master_process.hpp"
#include "message_center.hpp"
#include "remote_control.hpp"
#include "step_motor.hpp"

namespace app {

/**
 * @brief 机器人核心控制指令应用，负责遥控器/键鼠/视觉输入解析、急停处理及各应用间消息调度
 */
class RobotCmd {
public:
    RobotCmd(const RobotCmd &)            = delete;
    RobotCmd &operator=(const RobotCmd &) = delete;
    RobotCmd(RobotCmd &&)                 = delete;
    RobotCmd &operator=(RobotCmd &&)      = delete;

    /**
     * @brief 获取 RobotCmd 全局单例
     */
    static RobotCmd &instance() noexcept;

    /**
     * @brief 机器人核心控制任务初始化，由 app::Robot::init() 调用
     */
    void init();

    /**
     * @brief 机器人核心控制任务，200Hz 频率运行（必须高于视觉发送频率）
     */
    void task();

    [[nodiscard]] RobotStatus robotState() const noexcept { return robot_state_; }
    [[nodiscard]] const ChassisCtrlCmd &chassisCmd() const noexcept { return chassis_cmd_send_; }
    [[nodiscard]] const GimbalCtrlCmd &gimbalCmd() const noexcept { return gimbal_cmd_send_; }
    [[nodiscard]] const ShootCtrlCmd &shootCmd() const noexcept { return shoot_cmd_send_; }
    [[nodiscard]] volatile mod::StepMotor::SpeedCmd &zdtStepCmd() noexcept { return zdt_step_cmd_; }

private:
    RobotCmd() = default;

    /**
     * @brief 根据 gimbal app 传回的当前电机角度计算和零位的误差（单圈绝对角度 0~360）
     */
    void calcOffsetAngle();

    /**
     * @brief 控制输入为遥控器（调试时）的模式和控制量设置
     */
    void remoteControlSet();

    /**
     * @brief 输入为键鼠时模式和控制量设置
     */
    void mouseKeySet();

    /**
     * @brief 紧急停止处理（遥控器左上侧拨轮打满 / 重要模块离线 / 双板通信失效等）
     */
    void emergencyHandler();

#ifdef GIMBAL_BOARD
    mod::CanComm cmd_can_comm_{};
#endif

#ifdef ONE_BOARD
    mod::Topic<ChassisCtrlCmd>::Publisher chassis_cmd_pub_{};
    mod::Topic<ChassisUploadData>::Subscriber *chassis_feed_sub_ = nullptr;
#endif

    ChassisCtrlCmd chassis_cmd_send_{};
    ChassisUploadData chassis_fetch_data_{};

    mod::VisionRecvData *vision_recv_data_ = nullptr;

    mod::Topic<GimbalCtrlCmd>::Publisher gimbal_cmd_pub_{};
    mod::Topic<GimbalUploadData>::Subscriber *gimbal_feed_sub_ = nullptr;
    GimbalCtrlCmd gimbal_cmd_send_{};
    GimbalUploadData gimbal_fetch_data_{};

    mod::Topic<ShootCtrlCmd>::Publisher shoot_cmd_pub_{};
    mod::Topic<ShootUploadData>::Subscriber *shoot_feed_sub_ = nullptr;
    ShootCtrlCmd shoot_cmd_send_{};
    ShootUploadData shoot_fetch_data_{};

    RobotStatus robot_state_ = RobotStatus::Stop;

    mod::StepMotor step_motor1_{}; // 张大头 Emm_V5.0 步进电机（CAN1，地址 1）
    volatile mod::StepMotor::SpeedCmd zdt_step_cmd_{
        1,   // enable
        0,   // direction
        100, // speed_rpm
        10,  // acceleration
    };
};

} // namespace app
