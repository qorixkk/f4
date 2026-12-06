/**
 * @file gimbal.cpp
 * @brief 云台应用实现（Yaw/Pitch 双轴 GM6020 串级姿态控制与 IMU 反馈闭环）
 *
 * 负责初始化板载 IMU 与 Yaw/Pitch 轴 GM6020 电机的位置-速度串级 PID，
 * 周期任务中响应零力/陀螺仪/自由模式切换，下发目标姿态角并回传 IMU 姿态与 Yaw 编码器单圈角。
 */

#include "gimbal.hpp"

#include "general_def.hpp"

namespace app {

/**
 * @brief 获取云台应用全局单例引用
 */
Gimbal &Gimbal::instance() noexcept
{
    static Gimbal inst;
    return inst;
}

/**
 * @brief 初始化云台 IMU、Yaw/Pitch 轴 GM6020 电机串级控制器及消息发布订阅句柄
 */
void Gimbal::init()
{
    gimbal_imu_data_ = &mod::Ins::instance().init(); // IMU 先初始化，获取姿态数据指针赋给 yaw/pitch 电机的其他数据来源

    // YAW
    mod::MotorInitConfig yaw_config{};
    yaw_config.can_init_config.can_handle = &hcan1;
    yaw_config.can_init_config.tx_id = 1;
    yaw_config.controller_param_init_config = {
        .other_angle_feedback_ptr = &gimbal_imu_data_->yaw_total_angle,
        // 还需要增加角速度额外反馈指针，注意方向，ins_task.md 中有 C 板的 bodyframe 坐标系说明
        .other_speed_feedback_ptr = &gimbal_imu_data_->gyro[2],
        .speed_pid = {
            .k_p = 50.0f,  // 50
            .k_i = 200.0f, // 200
            .k_d = 0.0f,
            .i_out_max = 3000.0f,
            .out_max = 20000.0f,
            .d_t = 0.001f,
            .d_first = alg::Pid::DFirst::Enable,
        },
        .angle_pid = {
            .k_p = 8.0f, // 8
            .k_i = 0.0f,
            .k_d = 0.0f,
            .i_out_max = 100.0f,
            .out_max = 500.0f,
            .d_t = 0.001f,
            .dead_zone = 0.1f,
            .d_first = alg::Pid::DFirst::Enable,
        },
    };
    yaw_config.controller_setting_init_config = {
        .outer_loop_type = mod::CloseLoopType::AngleLoop,
        .close_loop_type = mod::CloseLoopType::AngleLoop | mod::CloseLoopType::SpeedLoop,
        .motor_reverse_flag = mod::MotorDirection::Normal,
        .angle_feedback_source = mod::FeedbackSource::OtherFeed,
        .speed_feedback_source = mod::FeedbackSource::OtherFeed,
    };
    yaw_config.motor_type = mod::MotorType::GM6020;

    // PITCH
    mod::MotorInitConfig pitch_config{};
    pitch_config.can_init_config.can_handle = &hcan2;
    pitch_config.can_init_config.tx_id = 2;
    pitch_config.controller_param_init_config = {
        .other_angle_feedback_ptr = &gimbal_imu_data_->pitch,
        // 还需要增加角速度额外反馈指针，注意方向，ins_task.md 中有 C 板的 bodyframe 坐标系说明
        .other_speed_feedback_ptr = &gimbal_imu_data_->gyro[0],
        .speed_pid = {
            .k_p = 50.0f,  // 50
            .k_i = 350.0f, // 350
            .k_d = 0.0f,   // 0
            .i_out_max = 2500.0f,
            .out_max = 20000.0f,
            .d_t = 0.001f,
            .d_first = alg::Pid::DFirst::Enable,
        },
        .angle_pid = {
            .k_p = 10.0f, // 10
            .k_i = 0.0f,
            .k_d = 0.0f,
            .i_out_max = 100.0f,
            .out_max = 500.0f,
            .d_t = 0.001f,
            .d_first = alg::Pid::DFirst::Enable,
        },
    };
    pitch_config.controller_setting_init_config = {
        .outer_loop_type = mod::CloseLoopType::AngleLoop,
        .close_loop_type = mod::CloseLoopType::SpeedLoop | mod::CloseLoopType::AngleLoop,
        .motor_reverse_flag = mod::MotorDirection::Normal,
        .angle_feedback_source = mod::FeedbackSource::OtherFeed,
        .speed_feedback_source = mod::FeedbackSource::OtherFeed,
    };
    pitch_config.motor_type = mod::MotorType::GM6020;

    // 电机对 total_angle 闭环，上电时为零，会保持静止，收到遥控器数据再动
    yaw_motor_.init(yaw_config);
    pitch_motor_.init(pitch_config);

    gimbal_pub_ = mod::Topic<GimbalUploadData>::instance().createPublisher();
    gimbal_sub_ = mod::Topic<GimbalCtrlCmd>::instance().createSubscriber();
}

/**
 * @brief 云台周期控制任务：拉取控制指令、按工作模式切换电机使能/反馈源并发布姿态反馈
 */
void Gimbal::task()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    if (gimbal_sub_ != nullptr) {
        gimbal_sub_->pop(gimbal_cmd_recv_);
    }

    // @todo: 现在已不再需要电机反馈，实际上可以始终使用 IMU 的姿态数据来作为云台的反馈，yaw 电机的 offset 只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡，视觉模式在 robot_cmd 模块就已经设置好，gimbal 只看 yaw_ref 和 pitch_ref
    switch (gimbal_cmd_recv_.gimbal_mode) {
    // 停止
    case GimbalMode::ZeroForce:
        yaw_motor_.stop();
        pitch_motor_.stop();
        break;
    // 使用陀螺仪的反馈，底盘根据 yaw 电机的 offset 跟随云台或视觉模式采用
    case GimbalMode::GyroMode: // 后续只保留此模式
        yaw_motor_.enable();
        pitch_motor_.enable();
        yaw_motor_.changeFeed(mod::CloseLoopType::AngleLoop, mod::FeedbackSource::OtherFeed);
        yaw_motor_.changeFeed(mod::CloseLoopType::SpeedLoop, mod::FeedbackSource::OtherFeed);
        pitch_motor_.changeFeed(mod::CloseLoopType::AngleLoop, mod::FeedbackSource::OtherFeed);
        pitch_motor_.changeFeed(mod::CloseLoopType::SpeedLoop, mod::FeedbackSource::OtherFeed);
        yaw_motor_.setRef(gimbal_cmd_recv_.yaw); // yaw 和 pitch 会在 robot_cmd 中处理好多圈和单圈
        pitch_motor_.setRef(gimbal_cmd_recv_.pitch);
        break;
    // 云台自由模式，使用编码器反馈，底盘和云台分离，仅云台旋转，一般用于调整云台姿态（英雄吊射等）/ 能量机关
    case GimbalMode::FreeMode: // 后续删除，或加入云台追底盘的跟随模式（响应速度更快）
        yaw_motor_.enable();
        pitch_motor_.enable();
        yaw_motor_.changeFeed(mod::CloseLoopType::AngleLoop, mod::FeedbackSource::OtherFeed);
        yaw_motor_.changeFeed(mod::CloseLoopType::SpeedLoop, mod::FeedbackSource::OtherFeed);
        pitch_motor_.changeFeed(mod::CloseLoopType::AngleLoop, mod::FeedbackSource::OtherFeed);
        pitch_motor_.changeFeed(mod::CloseLoopType::SpeedLoop, mod::FeedbackSource::OtherFeed);
        yaw_motor_.setRef(gimbal_cmd_recv_.yaw); // yaw 和 pitch 会在 robot_cmd 中处理好多圈和单圈
        pitch_motor_.setRef(gimbal_cmd_recv_.pitch);
        break;
    default:
        break;
    }

    // 在合适的地方添加 pitch 重力补偿前馈力矩
    // 根据 IMU 姿态 / pitch 电机角度反馈计算出当前配重下的重力矩
    // ...

    // 设置反馈数据，主要是 imu 和 yaw 的 ecd
    if (gimbal_imu_data_ != nullptr) {
        gimbal_feedback_data_.gimbal_imu_data = *gimbal_imu_data_;
    }
    gimbal_feedback_data_.yaw_motor_single_round_angle =
        static_cast<uint16_t>(yaw_motor_.measure().angle_single_round);

    // 推送消息
    gimbal_pub_.publish(gimbal_feedback_data_);
}

} // namespace app
