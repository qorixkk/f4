/**
 * @file dmmotor.cpp
 * @brief 达妙（DM）无刷关节电机驱动实现
 *
 * 支持 MIT 阻抗控制模式与普通串级 PID 力矩控制模式，包含 MIT 协议定点量化/反量化、
 * 8 字节 CAN 位打包与解包、多圈位置展开以及通信断链自动恢复机制。
 */

#include "dmmotor.hpp"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "general_def.hpp"
#include "user_lib.hpp"

#include <cstring>

namespace mod {

std::array<DmMotor *, DmMotor::kMaxCount> DmMotor::s_instances_{};
std::size_t DmMotor::s_count_ = 0;
std::array<DmMotor, DmMotor::kMaxCount> DmMotor::s_pool_{};
std::size_t DmMotor::s_pool_used_ = 0;
uint8_t DmMotor::s_cycle_cnt_ = 0;

/**
 * @brief 将浮点物理量线性量化为指定位宽的无符号整数（MIT 协议编码用）
 */
uint16_t DmMotor::floatToUint(float x, float x_min, float x_max, uint8_t bits) noexcept
{
    const float span = x_max - x_min;
    const float offset = x_min;
    return static_cast<uint16_t>((x - offset) * static_cast<float>((1U << bits) - 1U) / span);
}

/**
 * @brief 将指定位宽的无符号整数线性反量化为浮点物理量（MIT 协议解码用）
 */
float DmMotor::uintToFloat(int x_int, float x_min, float x_max, int bits) noexcept
{
    const float span = x_max - x_min;
    const float offset = x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + offset;
}

/**
 * @brief 发送达妙电机模式/功能控制帧（前 7 字节固定 0xFF，末字节为命令码）
 */
void DmMotor::setMode(Mode cmd)
{
    uint8_t *tx_buff = can_device_.txBuff();
    std::memset(tx_buff, 0xFF, 7);
    tx_buff[7] = static_cast<uint8_t>(cmd);
    can_device_.transmit(8);
}

/**
 * @brief 将 MIT 协议 5 个定点控制量按位打包为 8 字节 CAN 帧并发送
 *
 * 位布局（64 bit）：
 * - position_des : 16 bit -> buff[0][7:0], buff[1][7:0]
 * - velocity_des : 12 bit -> buff[2][7:0], buff[3][7:4]
 * - kp           : 12 bit -> buff[3][3:0], buff[4][7:0]
 * - kd           : 12 bit -> buff[5][7:0], buff[6][7:4]
 * - torque_des   : 12 bit -> buff[6][3:0], buff[7][7:0]
 */
void DmMotor::packAndTransmit(const SendMailbox &mailbox)
{
    uint8_t *tx_buff = can_device_.txBuff();
    tx_buff[0] = static_cast<uint8_t>(mailbox.position_des >> 8);
    tx_buff[1] = static_cast<uint8_t>(mailbox.position_des);
    tx_buff[2] = static_cast<uint8_t>(mailbox.velocity_des >> 4);
    tx_buff[3] = static_cast<uint8_t>(((mailbox.velocity_des & 0x0FU) << 4) | (mailbox.kp >> 8));
    tx_buff[4] = static_cast<uint8_t>(mailbox.kp);
    tx_buff[5] = static_cast<uint8_t>(mailbox.kd >> 4);
    tx_buff[6] = static_cast<uint8_t>(((mailbox.kd & 0x0FU) << 4) | (mailbox.torque_des >> 8));
    tx_buff[7] = static_cast<uint8_t>(mailbox.torque_des);
    can_device_.transmit(8);
}

/**
 * @brief CAN 接收中断回调，将反馈帧分发至对应达妙电机实例
 */
void DmMotor::decodeCallback(bsp::CanDevice *motor_can)
{
    if (motor_can == nullptr || motor_can->owner() == nullptr)
    {
        return;
    }
    auto *motor = static_cast<DmMotor *>(motor_can->owner());
    motor->decode(motor_can->rxBuff());
}

/**
 * @brief 解码达妙电机 8 字节 CAN 反馈帧并更新多圈累计位置
 *
 * 反馈帧格式：
 * - buff[0][7:4] : 错误/状态码
 * - buff[1..2]   : 16 位位置
 * - buff[3], buff[4][7:4] : 12 位速度
 * - buff[4][3:0], buff[5] : 12 位力矩
 * - buff[6], buff[7]      : MOS 温度与转子线圈温度
 */
void DmMotor::decode(const uint8_t *rx_buff)
{
    rx_refresh_dt_ = 0;

    const uint8_t err = static_cast<uint8_t>((rx_buff[0] >> 4) & 0x0FU);
    measure_.state = static_cast<ErrState>(err);

    measure_.last_position = measure_.position;

    uint16_t tmp = static_cast<uint16_t>((static_cast<uint16_t>(rx_buff[1]) << 8) | rx_buff[2]);
    measure_.position = uintToFloat(tmp, kPosMin, kPosMax, 16);

    if (!rx_init_flag_)
    {
        measure_.last_position = measure_.position;
        rx_init_flag_ = true;
    }

    tmp = static_cast<uint16_t>((static_cast<uint16_t>(rx_buff[3]) << 4) | (rx_buff[4] >> 4));
    measure_.velocity = uintToFloat(tmp, kVelMin, kVelMax, 12);

    tmp = static_cast<uint16_t>((static_cast<uint16_t>(rx_buff[4] & 0x0FU) << 8) | rx_buff[5]);
    measure_.torque = uintToFloat(tmp, kTorqueMin, kTorqueMax, 12);

    measure_.t_mos = static_cast<float>(rx_buff[6]);
    measure_.t_rotor = static_cast<float>(rx_buff[7]);

    /* 多圈角度计数：前提是相邻两次采样间隔内转角不超过 kPosMax */
    const float delta = measure_.position - measure_.last_position;
    if (delta > kPosMax)
    {
        measure_.total_round -= 1;
    }
    else if (delta < -kPosMax)
    {
        measure_.total_round += 1;
    }
    measure_.total_position = measure_.position + static_cast<float>(measure_.total_round) * 2.0f * kPosMax;
}

/**
 * @brief 通信状态自动恢复：电机失能时重新使能，通信丢失错误时发送清除错误帧
 */
void DmMotor::autoRecoverComm()
{
    if (measure_.state == ErrState::Disable)
    {
        setMode(Mode::Enable);
    }
    if (measure_.state == ErrState::CommLost)
    {
        setMode(Mode::ClearErr);
    }
}

/**
 * @brief 将当前实例登记到静态管理数组，供周期任务遍历调度
 */
bool DmMotor::registerSelf()
{
    if (!registered_)
    {
        if (s_count_ >= kMaxCount)
        {
            bsp::log::error("[dmmotor] Too many motors!");
            return false;
        }
        s_instances_[s_count_++] = this;
        registered_ = true;
    }
    return true;
}

/**
 * @brief 以普通串级 PID（力矩输出）模式初始化达妙电机
 */
bool DmMotor::init(const DmMotorInitConfig &config)
{
    if (!registered_ && s_count_ >= kMaxCount)
    {
        bsp::log::error("[dmmotor] Too many motors!");
        return false;
    }

    if (config.can_init_config.tx_id > 0x0FU)
    {
        bsp::log::error("[dmmotor] txID is greater than 0x0F.");
        return false;
    }

    motor_settings_ = config.controller_setting_init_config;
    speed_pid_.init(config.controller_param_init_config.speed_pid);
    angle_pid_.init(config.controller_param_init_config.angle_pid);
    other_angle_feedback_ptr_ = config.controller_param_init_config.other_angle_feedback_ptr;
    other_speed_feedback_ptr_ = config.controller_param_init_config.other_speed_feedback_ptr;
    speed_feedforward_ptr_ = config.controller_param_init_config.speed_feedforward_ptr;
    force_feedforward_ptr_ = config.controller_param_init_config.force_feedforward_ptr;
    pid_ref_ = 0.0f;

    bsp::CanDevice::Config can_cfg = config.can_init_config;
    can_cfg.callback = &DmMotor::decodeCallback;
    can_cfg.owner = this;
    if (!can_device_.init(can_cfg))
    {
        return false;
    }

    working_type_ = ControlMode::Normal;
    rx_refresh_dt_ = 0;
    rx_init_flag_ = false;
    measure_ = Measure{};

    if (!registerSelf())
    {
        return false;
    }

    enable();
    setMode(Mode::Enable);
    return true;
}

/**
 * @brief 以 MIT 阻抗控制模式初始化达妙电机
 */
bool DmMotor::init(const MitInitConfig &config)
{
    if (!registered_ && s_count_ >= kMaxCount)
    {
        bsp::log::error("[dmmotor] Too many motors!");
        return false;
    }

    if (config.can_init_config.tx_id > 0x0FU)
    {
        bsp::log::error("[dmmotor] txID is greater than 0x0F.");
        return false;
    }

    motor_settings_ = DmMotorControlSetting{};
    motor_settings_.motor_reverse_flag = config.motor_reverse_flag;

    mit_kp_ = config.controller_param_init_config.kp;
    mit_kd_ = config.controller_param_init_config.kd;
    mit_ref_angle_ = 0.0f;
    mit_ref_speed_ = 0.0f;
    mit_ref_torque_ = 0.0f;

    bsp::CanDevice::Config can_cfg = config.can_init_config;
    can_cfg.callback = &DmMotor::decodeCallback;
    can_cfg.owner = this;
    if (!can_device_.init(can_cfg))
    {
        return false;
    }

    working_type_ = ControlMode::Mit;
    rx_refresh_dt_ = 0;
    rx_init_flag_ = false;
    measure_ = Measure{};

    if (!registerSelf())
    {
        return false;
    }

    enable();
    setMode(Mode::Enable);
    return true;
}

/**
 * @brief 从静态对象池分配并注册普通闭环模式的达妙电机实例
 */
DmMotor *DmMotor::registerInstance(const DmMotorInitConfig &config)
{
    if (s_pool_used_ >= kMaxCount)
    {
        bsp::log::error("[dmmotor] Too many motors!");
        return nullptr;
    }
    DmMotor *motor = &s_pool_[s_pool_used_];
    if (!motor->init(config))
    {
        return nullptr;
    }
    ++s_pool_used_;
    return motor;
}

/**
 * @brief 从静态对象池分配并注册 MIT 模式的达妙电机实例
 */
DmMotor *DmMotor::registerInstance(const MitInitConfig &config)
{
    if (s_pool_used_ >= kMaxCount)
    {
        bsp::log::error("[dmmotor] Too many motors!");
        return nullptr;
    }
    DmMotor *motor = &s_pool_[s_pool_used_];
    if (!motor->init(config))
    {
        return nullptr;
    }
    ++s_pool_used_;
    return motor;
}

/**
 * @brief 使能电机控制输出
 */
void DmMotor::enable() noexcept
{
    stop_flag_ = MotorWorkingState::Enabled;
}

/**
 * @brief 停止电机控制输出（发送零力矩/零刚度指令）
 */
void DmMotor::stop() noexcept
{
    stop_flag_ = MotorWorkingState::Stop;
}

/**
 * @brief 设置普通闭环模式下的目标参考值
 */
void DmMotor::setRef(float ref) noexcept
{
    pid_ref_ = ref;
}

/**
 * @brief 判断电机是否在线（已收到首帧、无通信丢失标志且刷新计数未超时）
 */
bool DmMotor::isOnline() const noexcept
{
    return rx_init_flag_ &&
           measure_.state != ErrState::CommLost &&
           rx_refresh_dt_ < kOfflineRefreshThreshold;
}

/**
 * @brief 将当前机械位置标定为电机编码器零点
 */
void DmMotor::caliEncoder()
{
    setMode(Mode::SetZero);
    bsp::Dwt::delay(0.01f);
}

/**
 * @brief 动态切换外环闭环类型（位置环 / 速度环）
 */
void DmMotor::setOuterLoop(CloseLoopType type) noexcept
{
    motor_settings_.outer_loop_type = type;
}

/**
 * @brief 动态切换位置环或速度环的反馈源（编码器 / 外部传感器）
 */
void DmMotor::changeFeed(CloseLoopType loop, FeedbackSource type) noexcept
{
    if (loop == CloseLoopType::AngleLoop)
    {
        motor_settings_.angle_feedback_source = type;
    }
    else if (loop == CloseLoopType::SpeedLoop)
    {
        motor_settings_.speed_feedback_source = type;
    }
}

/**
 * @brief 达妙电机分频周期控制任务，按模式执行 MIT 打包或串级 PID 力矩解算并发送
 */
void DmMotor::task()
{
    if (s_count_ == 0)
    {
        return;
    }

    // 按 kTaskCycle 分频执行，避免 CAN 总线发送过密
    ++s_cycle_cnt_;
    if (s_cycle_cnt_ != kTaskCycle)
    {
        return;
    }
    s_cycle_cnt_ = 0;

    for (std::size_t i = 0; i < s_count_; ++i)
    {
        DmMotor *motor = s_instances_[i];
        if (motor == nullptr)
        {
            continue;
        }

        const DmMotorControlSetting &setting = motor->motor_settings_;
        const Measure &measure = motor->measure_;
        SendMailbox mailbox{};

        ++motor->rx_refresh_dt_;
        motor->autoRecoverComm();

        if (motor->working_type_ == ControlMode::Mit)
        {
            // MIT 模式：直接量化目标位置、速度、前馈力矩与刚度/阻尼系数
            const float sign = (setting.motor_reverse_flag == MotorDirection::Reverse) ? -1.0f : 1.0f;

            mailbox.position_des = floatToUint(sign * motor->mit_ref_angle_, kPosMin, kPosMax, 16);
            mailbox.velocity_des = floatToUint(sign * motor->mit_ref_speed_, kVelMin, kVelMax, 12);
            mailbox.torque_des = floatToUint(sign * motor->mit_ref_torque_, kTorqueMin, kTorqueMax, 12);
            mailbox.kp = floatToUint(motor->mit_kp_, kKpMin, kKpMax, 12);
            mailbox.kd = floatToUint(motor->mit_kd_, kKdMin, kKdMax, 12);

            // 急停时将刚度、阻尼与力矩全置零，使电机进入自由卸载状态
            if (motor->stop_flag_ == MotorWorkingState::Stop)
            {
                mailbox.torque_des = floatToUint(0.0f, kTorqueMin, kTorqueMax, 12);
                mailbox.kp = floatToUint(0.0f, kKpMin, kKpMax, 12);
                mailbox.kd = floatToUint(0.0f, kKdMin, kKdMax, 12);
            }

            motor->packAndTransmit(mailbox);
        }
        else if (motor->working_type_ == ControlMode::Normal)
        {
            // 普通模式：上位机完成位置->速度串级 PID 及前馈计算，仅下发纯力矩指令（kp=kd=0）
            float pid_ref = motor->pid_ref_;
            float pid_measure = 0.0f;

            if (setting.motor_reverse_flag == MotorDirection::Reverse)
            {
                pid_ref *= -1.0f;
            }

            if (hasLoop(setting.close_loop_type, CloseLoopType::AngleLoop) &&
                setting.outer_loop_type == CloseLoopType::AngleLoop)
            {
                if (setting.angle_feedback_source == FeedbackSource::OtherFeed &&
                    motor->other_angle_feedback_ptr_ != nullptr)
                {
                    pid_measure = *motor->other_angle_feedback_ptr_;
                }
                else
                {
                    pid_measure = measure.total_position;
                }
                pid_ref = motor->angle_pid_.calculate(pid_ref, pid_measure);
            }

            if (hasLoop(setting.close_loop_type, CloseLoopType::SpeedLoop) &&
                hasLoop(setting.outer_loop_type, CloseLoopType::AngleAndSpeedLoop))
            {
                if (hasFeedforward(setting.feedforward_flag, FeedforwardType::Speed) &&
                    motor->speed_feedforward_ptr_ != nullptr)
                {
                    pid_ref += *motor->speed_feedforward_ptr_;
                }

                if (setting.speed_feedback_source == FeedbackSource::OtherFeed &&
                    motor->other_speed_feedback_ptr_ != nullptr)
                {
                    pid_measure = *motor->other_speed_feedback_ptr_;
                }
                else
                {
                    pid_measure = measure.velocity;
                }
                pid_ref = motor->speed_pid_.calculate(pid_ref, pid_measure);
            }

            if (hasFeedforward(setting.feedforward_flag, FeedforwardType::Force) &&
                motor->force_feedforward_ptr_ != nullptr)
            {
                pid_ref += *motor->force_feedforward_ptr_;
            }

            float set = pid_ref;
            alg::limit(set, kTorqueMin, kTorqueMax);

            mailbox.position_des = floatToUint(0.0f, kPosMin, kPosMax, 16);
            mailbox.velocity_des = floatToUint(0.0f, kVelMin, kVelMax, 12);
            mailbox.torque_des = floatToUint(set, kTorqueMin, kTorqueMax, 12);
            mailbox.kp = floatToUint(0.0f, kKpMin, kKpMax, 12);
            mailbox.kd = floatToUint(0.0f, kKdMin, kKdMax, 12);

            if (motor->stop_flag_ == MotorWorkingState::Stop)
            {
                mailbox.torque_des = floatToUint(0.0f, kTorqueMin, kTorqueMax, 12);
                motor->angle_pid_.reset();
                motor->speed_pid_.reset();
            }

            motor->packAndTransmit(mailbox);
        }
    }
}

} // namespace mod
