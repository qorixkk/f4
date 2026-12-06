/**
 * @file chassis.hpp
 * @author NeoZeng
 * @brief 底盘应用，负责接收 robot_cmd 的控制命令并根据命令进行运动学解算，得到输出。
 *        注意底盘采取右手系，对于平面视图，底盘纵向运动的正前方为 x 正方向，横向运动的右侧为 y 正方向。
 */

#pragma once

#include "alg_pid.hpp"
#include "general_def.hpp"
#include "power_control.hpp"
#include "referee_task.hpp"
#include "robot_def.hpp"
#include "super_cap.hpp"

#ifdef ONE_BOARD
#include "message_center.hpp"
#endif

#ifdef CHASSIS_BOARD
#include "can_comm.hpp"
#include "ins_task.hpp"
#endif

namespace app {

class Chassis {
public:
    static constexpr float kHalfWheelBase  = kWheelBase / 2.0f;           // 半轴距
    static constexpr float kHalfTrackWidth = kTrackWidth / 2.0f;          // 半轮距
    static constexpr float kPerimeterWheel = kRadiusWheel * 2.0f * mod::kPi; // 轮子周长

    static constexpr float kLfCenter =
        (kHalfTrackWidth + kCenterGimbalOffsetX + kHalfWheelBase - kCenterGimbalOffsetY) * mod::kDeg2Rad;
    static constexpr float kRfCenter =
        (kHalfTrackWidth - kCenterGimbalOffsetX + kHalfWheelBase - kCenterGimbalOffsetY) * mod::kDeg2Rad;
    static constexpr float kLbCenter =
        (kHalfTrackWidth + kCenterGimbalOffsetX + kHalfWheelBase + kCenterGimbalOffsetY) * mod::kDeg2Rad;
    static constexpr float kRbCenter =
        (kHalfTrackWidth - kCenterGimbalOffsetX + kHalfWheelBase + kCenterGimbalOffsetY) * mod::kDeg2Rad;

    static Chassis &instance() noexcept;

    Chassis(const Chassis &)            = delete;
    Chassis &operator=(const Chassis &) = delete;
    Chassis(Chassis &&)                 = delete;
    Chassis &operator=(Chassis &&)      = delete;

    /**
     * @brief 底盘应用初始化，请在开启 RTOS 之前调用（目前会被 Robot::init() 调用）
     */
    void init();

    /**
     * @brief 底盘应用任务，放入实时系统以一定频率运行
     */
    void task();

private:
    Chassis() = default;

    /**
     * @brief 计算每个轮毂电机的输出，正运动学解算
     */
    void mecanumCalculate() noexcept;

    /**
     * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
     */
    void limitChassisOutput() noexcept;

    /**
     * @brief 根据每个轮子的速度反馈，计算底盘的实际运动速度，逆运动解算
     *        对于双板的情况，考虑增加来自底盘板 IMU 的数据
     */
    void estimateSpeed() noexcept;

#ifdef CHASSIS_BOARD
    mod::CanComm chassis_can_comm_{};                // 双板通信 CAN comm
    const mod::AttitudeData *chassis_imu_data_ = nullptr; // 底盘板载 IMU 数据
#endif

#ifdef ONE_BOARD
    mod::Topic<ChassisUploadData>::Publisher chassis_pub_{};           // 用于发布底盘的数据
    mod::Topic<ChassisCtrlCmd>::Subscriber *chassis_sub_ = nullptr;    // 用于订阅底盘的控制命令
#endif

    ChassisCtrlCmd chassis_cmd_recv_{};         // 底盘接收到的控制命令
    ChassisUploadData chassis_feedback_data_{}; // 底盘回传的反馈数据

    alg::Pid buffer_pid_{};                        // 用于底盘的缓冲能量 PID
    mod::RefereeInfo *referee_data_ = nullptr;     // 用于获取裁判系统的数据
    mod::RefereeUiTask::DisplayState ui_data_{};   // UI 数据，传入对应变量后 UI 自动检测变化并刷新

    mod::SuperCap cap_{};                                              // 超级电容
    mod::PowerMotor motor_lf_{}, motor_rf_{}, motor_lb_{}, motor_rb_{}; // left right forward back

    /* 用于自旋变速策略的时间变量 */
    // float t_ = 0.0f;

    /* 私有函数计算的中介变量 */
    float chassis_vx_ = 0.0f; // 将云台系的速度投影到底盘
    float chassis_vy_ = 0.0f;
    float vt_lf_ = 0.0f;      // 底盘速度解算后的临时输出，待进行限幅
    float vt_rf_ = 0.0f;
    float vt_lb_ = 0.0f;
    float vt_rb_ = 0.0f;
};

} // namespace app
