/**
 * @file robot_cmd.cpp
 * @brief 机器人控制指令中心（RobotCmd）应用实现
 *
 * 汇聚遥控器（DT7/DR16）、键鼠与上位机视觉输入，计算云台相对底盘偏航角，
 * 运行急停/恢复安全状态机，并通过单板 Topic 或双板 CAN 通信向底盘、云台与发射机构分发控制指令。
 */

#include "robot_cmd.hpp"

// CubeMX HAL handles
#include "can.h"
#include "usart.h"

// module
#include "dji_motor.hpp"
#include "general_def.hpp"
#include "ins_task.hpp"

// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

#include <cstddef>

namespace app {

namespace {

inline constexpr float kYawAlignAngle =
    static_cast<float>(kYawChassisAlignEcd) * mod::DjiMotor::kEcdAngleCoef;
inline constexpr float kPitchHorizonAngle =
    static_cast<float>(kPitchHorizonEcd) * mod::DjiMotor::kEcdAngleCoef;

} // namespace

/**
 * @brief 获取 RobotCmd 全局单例引用
 */
RobotCmd &RobotCmd::instance() noexcept
{
    static RobotCmd s_instance;
    return s_instance;
}

/**
 * @brief 初始化遥控器、视觉通信、步进电机以及单板 Topic / 双板 CAN 通信通道
 */
void RobotCmd::init()
{
    mod::StepMotor::Config step_config1{};
    step_config1.can_init_config.can_handle = &hcan1;
    step_config1.can_init_config.tx_id      = 1; // 张大头 Emm_V5.0 默认地址 1
    step_config1.motor_reverse_flag         = mod::MotorDirection::Normal;
    step_motor1_.init(step_config1);

    // 修改为对应串口，注意如果是自研板 dbus 协议串口需选用添加了反相器的那个
    mod::RemoteControl::instance().init(&huart3);

    // 视觉通信初始化（根据 robot_def.hpp 中 VISION_USE_UART / VISION_USE_VCP 选择）
#ifdef VISION_USE_UART
    vision_recv_data_ = mod::MasterProcess::instance().visionInit(&huart1);
#else
    vision_recv_data_ = mod::MasterProcess::instance().visionInit(nullptr);
#endif

    gimbal_cmd_pub_  = mod::Topic<GimbalCtrlCmd>::instance().createPublisher();
    gimbal_feed_sub_ = mod::Topic<GimbalUploadData>::instance().createSubscriber();
    shoot_cmd_pub_   = mod::Topic<ShootCtrlCmd>::instance().createPublisher();
    shoot_feed_sub_  = mod::Topic<ShootUploadData>::instance().createSubscriber();

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub_  = mod::Topic<ChassisCtrlCmd>::instance().createPublisher();
    chassis_feed_sub_ = mod::Topic<ChassisUploadData>::instance().createSubscriber();
#endif // ONE_BOARD

#ifdef GIMBAL_BOARD
    mod::CanComm::Config comm_conf{};
    comm_conf.can_config.can_handle = &hcan1;
    comm_conf.can_config.tx_id      = 0x312;
    comm_conf.can_config.rx_id      = 0x311;
    comm_conf.recv_data_len         = sizeof(ChassisUploadData);
    comm_conf.send_data_len         = sizeof(ChassisCtrlCmd);
    cmd_can_comm_.init(comm_conf);
#endif // GIMBAL_BOARD

    gimbal_cmd_send_.pitch = 0.0f;

    robot_state_ = RobotStatus::Ready; // 启动时机器人进入工作模式，后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据 Yaw 电机单圈绝对角度与正方向零点，计算云台相对底盘的偏航夹角（归一化至 [-180°, 180°]）
 */
void RobotCmd::calcOffsetAngle()
{
    const float angle = static_cast<float>(gimbal_fetch_data_.yaw_motor_single_round_angle);
    // 按标定零点所在半圈分别做过零归一化，确保底盘跟随与坐标变换取最短旋转路径
    if constexpr (kYawEcdGreaterThan4096) {
        if (angle > kYawAlignAngle && angle <= 180.0f + kYawAlignAngle) {
            chassis_cmd_send_.offset_angle = angle - kYawAlignAngle;
        } else if (angle > 180.0f + kYawAlignAngle) {
            chassis_cmd_send_.offset_angle = angle - kYawAlignAngle - 360.0f;
        } else {
            chassis_cmd_send_.offset_angle = angle - kYawAlignAngle;
        }
    } else {
        if (angle > kYawAlignAngle) {
            chassis_cmd_send_.offset_angle = angle - kYawAlignAngle;
        } else if (angle <= kYawAlignAngle && angle >= kYawAlignAngle - 180.0f) {
            chassis_cmd_send_.offset_angle = angle - kYawAlignAngle;
        } else {
            chassis_cmd_send_.offset_angle = angle - kYawAlignAngle + 360.0f;
        }
    }
}

/**
 * @brief 遥控器调试模式：将左右拨杆、拨盘开关与滚轮映射为底盘、云台及发射控制指令
 */
void RobotCmd::remoteControlSet()
{
    const auto &rc = mod::RemoteControl::instance().data();

    // 控制底盘和云台运行模式
    if (mod::RemoteControl::isSwitchDown(rc.rc.switch_right)) {
        // 右侧开关状态[下]，底盘小陀螺/跟随云台
        chassis_cmd_send_.chassis_mode = ChassisMode::Rotate;
        gimbal_cmd_send_.gimbal_mode   = GimbalMode::GyroMode;
    } else if (mod::RemoteControl::isSwitchMid(rc.rc.switch_right)) {
        // 右侧开关状态[中]，底盘和云台分离，底盘保持不转动
        chassis_cmd_send_.chassis_mode = ChassisMode::NoFollow;
        gimbal_cmd_send_.gimbal_mode   = GimbalMode::FreeMode;
    }

    // 云台参数，确定云台控制数据
    if (mod::RemoteControl::isSwitchMid(rc.rc.switch_left)) {
        // 左侧开关状态为[中]，视觉模式
        // 待添加，视觉会发来和目标的误差，同样将其转化为 total angle 的增量进行控制
    }

    // 左侧开关状态为[下]，或视觉未识别到目标，纯遥控器拨杆控制
    if (mod::RemoteControl::isSwitchDown(rc.rc.switch_left) ||
        (vision_recv_data_ != nullptr && vision_recv_data_->target_state == mod::TargetState::NoTarget)) {
        // 按照摇杆的输出大小进行角度增量，增益系数需调整
        gimbal_cmd_send_.yaw   += 0.005f * static_cast<float>(rc.rc.rocker_l_);
        gimbal_cmd_send_.pitch += 0.001f * static_cast<float>(rc.rc.rocker_l1);
    }
    // 云台软件限位

    // 底盘参数，系数需要调整
    chassis_cmd_send_.vx = 10.0f * static_cast<float>(rc.rc.rocker_r_); // _ 水平方向
    chassis_cmd_send_.vy = 10.0f * static_cast<float>(rc.rc.rocker_r1); // 1 竖直方向

    // 发射参数
    if (mod::RemoteControl::isSwitchUp(rc.rc.switch_right)) {
        // 右侧开关状态[上]，弹舱打开（待添加 servo_motor 模块）
    } else {
        // 弹舱关闭（待添加 servo_motor 模块）
    }

    // 摩擦轮控制，拨轮向上打为负，向下为正
    if (rc.rc.dial < -100) {
        shoot_cmd_send_.friction_mode = FrictionMode::On;
    } else {
        shoot_cmd_send_.friction_mode = FrictionMode::Off;
    }

    // 拨弹控制，遥控器固定为一种拨弹模式，可自行选择
    if (rc.rc.dial < -500) {
        shoot_cmd_send_.load_mode = LoaderMode::BurstFire;
    } else {
        shoot_cmd_send_.load_mode = LoaderMode::Stop;
    }

    // 射频控制，后续可以根据左侧拨轮的值大小切换射频
    shoot_cmd_send_.shoot_rate = 8.0f;
}

/**
 * @brief 键鼠操作模式：将 WASD、鼠标位移与功能快捷键映射为底盘、云台及发射控制指令
 */
void RobotCmd::mouseKeySet()
{
    using KeyIdx             = mod::RemoteControl::KeyIndex;
    constexpr auto kKeyPress = mod::RemoteControl::kKeyPress;
    const auto &rc           = mod::RemoteControl::instance().data();

    chassis_cmd_send_.vx =
        static_cast<float>(rc.key[kKeyPress].w * 300 - rc.key[kKeyPress].s * 300); // 系数待测
    chassis_cmd_send_.vy =
        static_cast<float>(rc.key[kKeyPress].s * 300 - rc.key[kKeyPress].d * 300);

    gimbal_cmd_send_.yaw   += static_cast<float>(rc.mouse.x) / 660.0f * 10.0f; // 系数待测
    gimbal_cmd_send_.pitch += static_cast<float>(rc.mouse.y) / 660.0f * 10.0f;

    switch (rc.key_count[kKeyPress][static_cast<std::size_t>(KeyIdx::Z)] % 3) { // Z 键设置弹速
    case 0:
        shoot_cmd_send_.bullet_speed = mod::BulletSpeed::SmallAmu15;
        break;
    case 1:
        shoot_cmd_send_.bullet_speed = mod::BulletSpeed::SmallAmu18;
        break;
    default:
        shoot_cmd_send_.bullet_speed = mod::BulletSpeed::SmallAmu30;
        break;
    }

    switch (rc.key_count[kKeyPress][static_cast<std::size_t>(KeyIdx::E)] % 4) { // E 键设置发射模式
    case 0:
        shoot_cmd_send_.load_mode = LoaderMode::Stop;
        break;
    case 1:
        shoot_cmd_send_.load_mode = LoaderMode::SingleBullet;
        break;
    case 2:
        shoot_cmd_send_.load_mode = LoaderMode::TripleBullet;
        break;
    default:
        shoot_cmd_send_.load_mode = LoaderMode::BurstFire;
        break;
    }

    switch (rc.key_count[kKeyPress][static_cast<std::size_t>(KeyIdx::R)] % 2) { // R 键开关弹舱
    case 0:
        shoot_cmd_send_.lid_mode = LidMode::Open;
        break;
    default:
        shoot_cmd_send_.lid_mode = LidMode::Close;
        break;
    }

    switch (rc.key_count[kKeyPress][static_cast<std::size_t>(KeyIdx::F)] % 2) { // F 键开关摩擦轮
    case 0:
        shoot_cmd_send_.friction_mode = FrictionMode::Off;
        break;
    default:
        shoot_cmd_send_.friction_mode = FrictionMode::On;
        break;
    }

    switch (rc.key_count[kKeyPress][static_cast<std::size_t>(KeyIdx::C)] % 4) { // C 键设置底盘速度
    case 0:
        chassis_cmd_send_.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send_.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send_.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send_.chassis_speed_buff = 100;
        break;
    }

    switch (rc.key[kKeyPress].shift) { // 待添加：按 shift 允许超功率，消耗缓冲能量
    case 1:
        break;
    default:
        break;
    }
}

/**
 * @brief 紧急停机与恢复状态机：拨轮下拨超限触发全车零力锁存，右开关拨上解除急停恢复就绪
 */
void RobotCmd::emergencyHandler()
{
    const auto &rc = mod::RemoteControl::instance().data();

    // 拨轮向下拨超过一半进入急停模式，注意向下打时拨轮是正
    if (rc.rc.dial > 300 || robot_state_ == RobotStatus::Stop) {
        robot_state_                   = RobotStatus::Stop;
        gimbal_cmd_send_.gimbal_mode   = GimbalMode::ZeroForce;
        chassis_cmd_send_.chassis_mode = ChassisMode::ZeroForce;
        shoot_cmd_send_.shoot_mode     = ShootMode::Off;
        shoot_cmd_send_.friction_mode  = FrictionMode::Off;
        shoot_cmd_send_.load_mode      = LoaderMode::Stop;
        bsp::log::error("[CMD] emergency stop!");
    }

    // 遥控器右侧开关为[上]，恢复正常运行
    if (mod::RemoteControl::isSwitchUp(rc.rc.switch_right)) {
        robot_state_               = RobotStatus::Ready;
        shoot_cmd_send_.shoot_mode = ShootMode::On;
        bsp::log::info("[CMD] reinstate, robot ready");
    }
}

/**
 * @brief 控制中心周期任务：拉取各子系统反馈、计算偏航角、执行模式决策与急停检查并下发指令
 */
void RobotCmd::task()
{
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    if (chassis_feed_sub_ != nullptr) {
        chassis_feed_sub_->pop(chassis_fetch_data_);
    }
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    if (const auto *data = cmd_can_comm_.getAs<ChassisUploadData>(); data != nullptr) {
        chassis_fetch_data_ = *data;
    }
#endif // GIMBAL_BOARD

    if (shoot_feed_sub_ != nullptr) {
        shoot_feed_sub_->pop(shoot_fetch_data_);
    }
    if (gimbal_feed_sub_ != nullptr) {
        gimbal_feed_sub_->pop(gimbal_fetch_data_);
    }

    // 根据 gimbal 的反馈值计算云台和底盘正方向的夹角
    calcOffsetAngle();

    // 根据遥控器左侧开关，确定当前使用的控制模式为遥控器调试还是键鼠
    const auto &rc = mod::RemoteControl::instance().data();
    if (mod::RemoteControl::isSwitchDown(rc.rc.switch_left)) {
        // 遥控器左侧开关状态为[下]，遥控器控制
        remoteControlSet();
    } else if (mod::RemoteControl::isSwitchUp(rc.rc.switch_left)) {
        // 遥控器左侧开关状态为[上]，键盘控制
        mouseKeySet();
    }

    emergencyHandler(); // 处理模块离线和遥控器急停等紧急情况
    step_motor1_.applySpeedCmd(zdt_step_cmd_);

    // 设置视觉发送数据，还需增加加速度和角速度数据
    // mod::MasterProcess::instance().setFlag(chassis_fetch_data_.enemy_color, ..., chassis_fetch_data_.bullet_speed);

    // 推送消息、双板通信等
#ifdef ONE_BOARD
    chassis_cmd_pub_.publish(chassis_cmd_send_);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    cmd_can_comm_.send(reinterpret_cast<const uint8_t *>(&chassis_cmd_send_));
#endif // GIMBAL_BOARD
    shoot_cmd_pub_.publish(shoot_cmd_send_);
    gimbal_cmd_pub_.publish(gimbal_cmd_send_);
}

} // namespace app
