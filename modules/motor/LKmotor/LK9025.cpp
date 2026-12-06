/**
 * @file LK9025.cpp
 * @brief 瓴控（LK9025）无刷电机驱动与串级 PID 控制实现
 *
 * 负责瓴控电机多电机共享帧（0x280）发送、小端序反馈帧解码、16 位编码器多圈展开、
 * 掉线守护以及位置-速度-电流三环串级 PID 控制。
 */

#include "LK9025.hpp"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "general_def.hpp"
#include "user_lib.hpp"

#include <cstring>

namespace mod {

std::array<LkMotor *, LkMotor::kMaxCount> LkMotor::s_instances_{};
std::size_t LkMotor::s_count_ = 0;
std::array<LkMotor, LkMotor::kMaxCount> LkMotor::s_pool_{};
std::size_t LkMotor::s_pool_used_ = 0;
bsp::CanDevice *LkMotor::s_sender_device_ = nullptr;

/**
 * @brief CAN 接收中断回调，将反馈数据分发给对应瓴控电机实例
 */
void LkMotor::decodeCallback(bsp::CanDevice *motor_can)
{
    if (motor_can == nullptr || motor_can->owner() == nullptr)
    {
        return;
    }
    auto *motor = static_cast<LkMotor *>(motor_can->owner());
    motor->decode(motor_can->rxBuff());
}

/**
 * @brief 解码瓴控电机 8 字节小端序 CAN 反馈帧并完成多圈角度展开
 *
 * 反馈帧格式：
 * - buff[1]    : 电机温度（℃）
 * - buff[2..3] : 小端有符号 16 位转矩电流
 * - buff[4..5] : 小端有符号 16 位转速（deg/s）
 * - buff[6..7] : 小端无符号 16 位编码器值（0~65535）
 */
void LkMotor::decode(const uint8_t *rx_buff)
{
    daemon_.reload();
    measure_.feed_dt = bsp::Dwt::getDeltaT(&measure_.feed_dwt_cnt);

    // 字节 [6..7]：小端 16 位编码器值映射为单圈角度（0~360°）
    measure_.last_ecd = measure_.ecd;
    measure_.ecd = static_cast<uint16_t>((static_cast<uint16_t>(rx_buff[7]) << 8) | rx_buff[6]);

    measure_.angle_single_round = kEcdAngleCoef * static_cast<float>(measure_.ecd);

    // 字节 [4..5]：小端 16 位转速（deg/s -> rad/s），经一阶指数滤波平滑
    const auto raw_speed = static_cast<int16_t>((static_cast<uint16_t>(rx_buff[5]) << 8) | rx_buff[4]);
    measure_.speed_rads = (1.0f - kSpeedSmoothCoef) * measure_.speed_rads +
                          kDeg2Rad * kSpeedSmoothCoef * static_cast<float>(raw_speed);

    // 字节 [2..3]：小端 16 位转矩电流，经一阶指数滤波平滑
    const auto raw_current = static_cast<int16_t>((static_cast<uint16_t>(rx_buff[3]) << 8) | rx_buff[2]);
    measure_.real_current = static_cast<int16_t>(
        (1.0f - kCurrentSmoothCoef) * static_cast<float>(measure_.real_current) +
        kCurrentSmoothCoef * static_cast<float>(raw_current));

    // 字节 [1]：电机温度（℃）
    measure_.temperature = rx_buff[1];

    // 16 位编码器多圈展开（半圈阈值为 32768）
    const int32_t ecd_diff = static_cast<int32_t>(measure_.ecd) - static_cast<int32_t>(measure_.last_ecd);
    if (ecd_diff > 32768)
    {
        measure_.total_round--;
    }
    else if (ecd_diff < -32768)
    {
        measure_.total_round++;
    }
    measure_.total_angle = static_cast<float>(measure_.total_round) * 360.0f + measure_.angle_single_round;
}

/**
 * @brief 守护线程超时回调，转发至实例掉线处理
 */
void LkMotor::lostCallback(void *motor_ptr)
{
    if (motor_ptr == nullptr)
    {
        return;
    }
    static_cast<LkMotor *>(motor_ptr)->onLost();
}

/**
 * @brief 输出电机掉线告警日志
 */
void LkMotor::onLost()
{
    bsp::log::warning("[LKMotor] motor lost, id: %u", static_cast<unsigned>(motor_id_));
}

/**
 * @brief 初始化瓴控电机实例（绑定 CAN 收发 ID、共享发送设备、PID 与掉线守护）
 */
bool LkMotor::init(const MotorInitConfig &config)
{
    if (!registered_ && s_count_ >= kMaxCount)
    {
        bsp::log::error("[LKMotor] Too many motors!");
        return false;
    }

    if (config.can_init_config.tx_id < 1U || config.can_init_config.tx_id > kMaxCount)
    {
        bsp::log::error("[LKMotor] Invalid motor tx_id: %lu (expected 1..4)",
                        static_cast<unsigned long>(config.can_init_config.tx_id));
        return false;
    }

    measure_ = Measure{};
    motor_settings_ = config.controller_setting_init_config;
    controller_.init(config.controller_param_init_config);

    motor_id_ = static_cast<uint8_t>(config.can_init_config.tx_id);

    bsp::CanDevice::Config can_cfg = config.can_init_config;
    can_cfg.owner = this;
    can_cfg.callback = &LkMotor::decodeCallback;
    can_cfg.rx_id = kRxBaseId + motor_id_;
    can_cfg.tx_id = kMultiMotorTxId + motor_id_ - 1U;
    if (!can_device_.init(can_cfg))
    {
        return false;
    }

    if (s_count_ == 0)
    {
        s_sender_device_ = &can_device_;
        s_sender_device_->setTxId(kMultiMotorTxId);
        std::memset(s_sender_device_->txBuff(), 0, bsp::CanDevice::kMaxDataLen);
    }

    enable();
    bsp::Dwt::getDeltaT(&measure_.feed_dwt_cnt);

    Daemon::Config daemon_cfg{};
    daemon_cfg.callback = &LkMotor::lostCallback;
    daemon_cfg.owner = this;
    daemon_cfg.reload_count = 5; // 50ms
    if (!daemon_.init(daemon_cfg))
    {
        return false;
    }

    if (!registered_)
    {
        s_instances_[s_count_++] = this;
        registered_ = true;
    }
    return true;
}

/**
 * @brief 从静态对象池分配并注册一个瓴控电机实例
 */
LkMotor *LkMotor::registerInstance(const MotorInitConfig &config)
{
    if (s_pool_used_ >= kMaxCount)
    {
        bsp::log::error("[LKMotor] Too many motors!");
        return nullptr;
    }
    LkMotor *motor = &s_pool_[s_pool_used_];
    if (!motor->init(config))
    {
        return nullptr;
    }
    ++s_pool_used_;
    return motor;
}

/**
 * @brief 使能电机输出
 */
void LkMotor::enable() noexcept
{
    stop_flag_ = MotorWorkingState::Enabled;
}

/**
 * @brief 停止电机输出（对应发送槽位置零）
 */
void LkMotor::stop() noexcept
{
    stop_flag_ = MotorWorkingState::Stop;
}

/**
 * @brief 设置目标控制参考值
 */
void LkMotor::setRef(float ref) noexcept
{
    controller_.pid_ref = ref;
}

/**
 * @brief 查询电机 CAN 反馈是否在线
 */
bool LkMotor::isOnline() const noexcept
{
    return daemon_.isOnline();
}

/**
 * @brief 动态切换外环闭环类型
 */
void LkMotor::setOuterLoop(CloseLoopType type) noexcept
{
    motor_settings_.outer_loop_type = type;
}

/**
 * @brief 遍历所有已注册瓴控电机执行串级 PID 解算，并按小端序打包到共享 0x280 帧发送
 */
void LkMotor::control()
{
    if (s_count_ == 0 || s_sender_device_ == nullptr)
    {
        return;
    }

    uint8_t *tx_buff = s_sender_device_->txBuff();

    for (std::size_t i = 0; i < s_count_; ++i)
    {
        LkMotor *motor = s_instances_[i];
        if (motor == nullptr)
        {
            continue;
        }

        const Measure &measure = motor->measure_;
        const MotorControlSetting &setting = motor->motor_settings_;
        float pid_ref = motor->controller_.pid_ref;
        float pid_measure = 0.0f;

        if (setting.motor_reverse_flag == MotorDirection::Reverse)
        {
            pid_ref *= -1.0f;
        }

        if (hasLoop(setting.close_loop_type, CloseLoopType::AngleLoop) &&
            setting.outer_loop_type == CloseLoopType::AngleLoop)
        {
            if (setting.angle_feedback_source == FeedbackSource::OtherFeed &&
                motor->controller_.other_angle_feedback_ptr != nullptr)
            {
                pid_measure = *motor->controller_.other_angle_feedback_ptr;
            }
            else
            {
                pid_measure = measure.total_angle;
            }
            pid_ref = motor->controller_.angle_pid.calculate(pid_ref, pid_measure);
            if (hasFeedforward(setting.feedforward_flag, FeedforwardType::Speed) &&
                motor->controller_.speed_feedforward_ptr != nullptr)
            {
                pid_ref += *motor->controller_.speed_feedforward_ptr;
            }
        }

        if (hasLoop(setting.close_loop_type, CloseLoopType::SpeedLoop) &&
            hasLoop(setting.outer_loop_type, CloseLoopType::AngleAndSpeedLoop))
        {
            if (setting.speed_feedback_source == FeedbackSource::OtherFeed &&
                motor->controller_.other_speed_feedback_ptr != nullptr)
            {
                pid_measure = *motor->controller_.other_speed_feedback_ptr;
            }
            else
            {
                pid_measure = measure.speed_rads;
            }
            pid_ref = motor->controller_.speed_pid.calculate(pid_ref, pid_measure);
            if (hasFeedforward(setting.feedforward_flag, FeedforwardType::Current) &&
                motor->controller_.current_feedforward_ptr != nullptr)
            {
                pid_ref += *motor->controller_.current_feedforward_ptr;
            }
        }

        if (hasLoop(setting.close_loop_type, CloseLoopType::CurrentLoop))
        {
            pid_ref = motor->controller_.current_pid.calculate(pid_ref, static_cast<float>(measure.real_current));
        }

        const float clamped = alg::floatConstrain(pid_ref, static_cast<float>(kCurrentMin), static_cast<float>(kCurrentMax));
        const auto set = static_cast<int16_t>(clamped);

        // 按 motor_id (1~4) 映射到 0x280 共享帧的 2 字节小端槽位；急停时置零
        const std::size_t slot_offset = static_cast<std::size_t>(motor->motor_id_ - 1U) * 2U;
        if (slot_offset + sizeof(int16_t) <= bsp::CanDevice::kMaxDataLen)
        {
            if (motor->stop_flag_ == MotorWorkingState::Stop)
            {
                std::memset(tx_buff + slot_offset, 0, sizeof(int16_t));
            }
            else
            {
                std::memcpy(tx_buff + slot_offset, &set, sizeof(int16_t));
            }
        }
    }

    s_sender_device_->transmit(8);
}

} // namespace mod
