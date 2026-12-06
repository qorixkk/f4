/**
 * @file chassis.cpp
 * @author NeoZeng
 * @brief 底盘应用实现（麦克纳姆轮运动学解算、云台坐标系旋转映射与功率控制）
 *
 * 负责初始化四个带功率限制的 M3508 底盘电机、裁判系统 UI 与超级电容模块；
 * 周期任务中完成控制指令接收、工作模式状态机（零力/不跟随/跟随云台/小陀螺）、
 * 云台系到底盘系二维旋转变换以及麦克纳姆轮逆运动学速度分配。
 */

#include "chassis.hpp"

#include "arm_math.h"
#include "bsp_dwt.h"
#include "usart.h"

#include <cmath>

namespace app {

/**
 * @brief 获取底盘应用全局单例引用
 */
Chassis &Chassis::instance() noexcept
{
    static Chassis inst;
    return inst;
}

/**
 * @brief 初始化底盘四轮功率电机、裁判系统/UI、缓冲能量 PID、超级电容与通信通道
 */
void Chassis::init()
{
    // 四个轮子的参数一样，改 tx_id 和反转标志位即可
    mod::MotorInitConfig chassis_motor_config{};
    chassis_motor_config.can_init_config.can_handle = &hcan1;
    chassis_motor_config.controller_param_init_config.speed_pid = {
        .k_p = 4.5f, // 4.5
        .k_i = 0.0f, // 0
        .k_d = 0.0f, // 0
        .i_out_max = 3000.0f,
        .out_max = 15000.0f,
        .d_t = 0.001f,
        .d_first = alg::Pid::DFirst::Enable,
    };
    chassis_motor_config.controller_setting_init_config = {
        .outer_loop_type = mod::CloseLoopType::SpeedLoop, // 设置为速度环，电机输出由功率控制限幅
        .close_loop_type = mod::CloseLoopType::SpeedLoop,
        .motor_reverse_flag = mod::MotorDirection::Normal,
        .angle_feedback_source = mod::FeedbackSource::MotorFeed,
        .speed_feedback_source = mod::FeedbackSource::MotorFeed,
    };
    chassis_motor_config.motor_type = mod::MotorType::M3508;

    // @todo: 当前还没有设置电机的正反转，仍然需要手动添加 reference 的正负号，需要电机 module 的支持，待修改
    // 使用功率控制的电机使用 PowerMotor::init() 初始化
    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = mod::MotorDirection::Normal;
    motor_lf_.init(chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = mod::MotorDirection::Normal;
    motor_rf_.init(chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = mod::MotorDirection::Normal;
    motor_lb_.init(chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = mod::MotorDirection::Normal;
    motor_rb_.init(chassis_motor_config);

    referee_data_ = mod::RefereeUiTask::instance().init(&huart6, &ui_data_); // 裁判系统初始化，会同时初始化 UI

    /* Buffer 环暂未测试，逻辑是计算期望 buffer 与实际 buffer 的差值，转换为冗余的功率，todo：输入给功率控制部分，待完善 */
    const alg::Pid::Config buffer_pid_conf{
        .k_p = 0.1f,
        .k_i = 0.0f,
        .k_d = 0.0f,
        .i_out_max = 1000.0f,
        .out_max = 1000.0f,
        .d_t = 0.005f,
        .d_first = alg::Pid::DFirst::Enable,
    };
    buffer_pid_.init(buffer_pid_conf); // 缓冲能量 PID 初始化

    mod::SuperCap::Config cap_conf{};
    cap_conf.can_config.can_handle = &hcan2;
    cap_conf.can_config.tx_id = 0x302; // 超级电容默认接收 id
    cap_conf.can_config.rx_id = 0x301; // 超级电容默认发送 id，注意 tx 和 rx 在其他人看来是反的
    cap_.init(cap_conf);               // 超级电容初始化

    // 发布订阅初始化，如果为双板，则需要 can comm 来传递消息
#ifdef CHASSIS_BOARD
    chassis_imu_data_ = &mod::Ins::instance().init(); // 底盘 IMU 初始化

    mod::CanComm::Config comm_conf{};
    comm_conf.can_config.can_handle = &hcan2;
    comm_conf.can_config.tx_id = 0x311;
    comm_conf.can_config.rx_id = 0x312;
    comm_conf.recv_data_len = sizeof(ChassisCtrlCmd);
    comm_conf.send_data_len = sizeof(ChassisUploadData);
    chassis_can_comm_.init(comm_conf); // can comm 初始化
#endif

#ifdef ONE_BOARD // 单板控制整车，则通过 Topic 来传递消息
    chassis_sub_ = mod::Topic<ChassisCtrlCmd>::instance().createSubscriber();
    chassis_pub_ = mod::Topic<ChassisUploadData>::instance().createPublisher();
#endif
}

/**
 * @brief 麦克纳姆轮逆运动学解算：由底盘坐标系期望速度 (vx, vy, wz) 计算四轮目标转速
 */
void Chassis::mecanumCalculate() noexcept
{
    // 按 O/X 型麦轮布局将平移分量 (chassis_vx_, chassis_vy_) 与旋转分量 (wz * 轮心距系数) 合成至四轮
    vt_lf_ = -chassis_vx_ - chassis_vy_ - chassis_cmd_recv_.wz * kLfCenter;
    vt_rf_ = -chassis_vx_ + chassis_vy_ - chassis_cmd_recv_.wz * kRfCenter;
    vt_lb_ = chassis_vx_ - chassis_vy_ - chassis_cmd_recv_.wz * kLbCenter;
    vt_rb_ = chassis_vx_ + chassis_vy_ - chassis_cmd_recv_.wz * kRbCenter;
}

/**
 * @brief 应用功率/输出限幅并将四轮期望转速下发至功率控制电机
 */
void Chassis::limitChassisOutput() noexcept
{
    // 功率限制待添加
    // referee_data_->power_heat_data.chassis_power;
    // referee_data_->power_heat_data.buffer_energy;

    // 完成功率限制后进行电机参考输入设定
    motor_lf_.setRef(vt_lf_);
    motor_rf_.setRef(vt_rf_);
    motor_lb_.setRef(vt_lb_);
    motor_rb_.setRef(vt_rb_);
}

/**
 * @brief 根据四轮电机反馈速度与 IMU 数据估计底盘真实运动状态（预留扩展）
 */
void Chassis::estimateSpeed() noexcept
{
    // 根据电机速度和陀螺仪的角速度进行解算，还可以利用加速度计判断是否打滑（如果有）
    // chassis_feedback_data_.vx vy wz = ...
}

/**
 * @brief 底盘周期控制任务：接收指令、同步功率上限、执行模式状态机与运动学解算并发布反馈
 */
void Chassis::task()
{
    // 后续增加没收到消息的处理（双板的情况）
    // 获取新的控制信息
#ifdef ONE_BOARD
    if (chassis_sub_ != nullptr) {
        chassis_sub_->pop(chassis_cmd_recv_);
    }
#endif
#ifdef CHASSIS_BOARD
    if (const auto *cmd = chassis_can_comm_.getAs<ChassisCtrlCmd>(); cmd != nullptr) {
        chassis_cmd_recv_ = *cmd;
    }
#endif

    if (referee_data_ != nullptr) {
        mod::PowerMotor::setPowerLimit(
            static_cast<float>(referee_data_->game_robot_state.chassis_power_limit)); // 设置功率限制
    }

    if (chassis_cmd_recv_.chassis_mode == ChassisMode::ZeroForce) {
        // 如果出现重要模块离线或遥控器设置为急停，让电机停止
        motor_lf_.stop();
        motor_rf_.stop();
        motor_lb_.stop();
        motor_rb_.stop();
    } else {
        // 正常工作
        motor_lf_.enable();
        motor_rf_.enable();
        motor_lb_.enable();
        motor_rb_.enable();
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv_.chassis_mode) {
    case ChassisMode::NoFollow: // 底盘不旋转，但维持全向机动，一般用于调整云台姿态
        chassis_cmd_recv_.wz = 0.0f;
        break;
    case ChassisMode::FollowGimbalYaw: // 跟随云台，不单独设置 pid，以误差角度平方为速度输出
        chassis_cmd_recv_.wz =
            -1.5f * chassis_cmd_recv_.offset_angle * std::fabs(chassis_cmd_recv_.offset_angle);
        break;
    case ChassisMode::Rotate: // 自旋，同时保持全向机动；当前 wz 维持定值，后续增加不规则的变速策略
        chassis_cmd_recv_.wz = 4000.0f;
        break;
    default:
        break;
    }

    // 根据云台和底盘的角度 offset 将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向；云台命令的方向以云台指向的方向为 x，采用右手系（x 指向正北时 y 在正东）
    const float cos_theta = arm_cos_f32(chassis_cmd_recv_.offset_angle * mod::kDeg2Rad);
    const float sin_theta = arm_sin_f32(chassis_cmd_recv_.offset_angle * mod::kDeg2Rad);
    chassis_vx_ = chassis_cmd_recv_.vx * cos_theta - chassis_cmd_recv_.vy * sin_theta;
    chassis_vy_ = chassis_cmd_recv_.vx * sin_theta + chassis_cmd_recv_.vy * cos_theta;

    // 根据控制模式进行正运动学解算，计算底盘输出
    mecanumCalculate();

    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    limitChassisOutput();

    // 根据电机的反馈速度和 IMU（如果有）计算真实速度
    estimateSpeed();

    // 获取裁判系统数据：建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // 我方颜色 id 小于 7 是红色，大于 7 是蓝色，注意这里发送的是对方的颜色
    // chassis_feedback_data_.enemy_color = ...
    // chassis_feedback_data_.bullet_speed = ...
    // chassis_feedback_data_.rest_heat = ...

    // 推送反馈消息
#ifdef ONE_BOARD
    chassis_pub_.publish(chassis_feedback_data_);
#endif
#ifdef CHASSIS_BOARD
    chassis_can_comm_.send(reinterpret_cast<const uint8_t *>(&chassis_feedback_data_));
#endif
}

} // namespace app
