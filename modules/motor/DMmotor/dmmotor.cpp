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

uint16_t DmMotor::floatToUint(float x, float x_min, float x_max, uint8_t bits) noexcept
{
    const float span = x_max - x_min;
    const float offset = x_min;
    return static_cast<uint16_t>((x - offset) * static_cast<float>((1U << bits) - 1U) / span);
}

float DmMotor::uintToFloat(int x_int, float x_min, float x_max, int bits) noexcept
{
    const float span = x_max - x_min;
    const float offset = x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + offset;
}

void DmMotor::setMode(Mode cmd)
{
    uint8_t *tx_buff = can_device_.txBuff();
    std::memset(tx_buff, 0xFF, 7);
    tx_buff[7] = static_cast<uint8_t>(cmd);
    can_device_.transmit(8);
}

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

void DmMotor::decodeCallback(bsp::CanDevice *motor_can)
{
    if (motor_can == nullptr || motor_can->owner() == nullptr)
    {
        return;
    }
    auto *motor = static_cast<DmMotor *>(motor_can->owner());
    motor->decode(motor_can->rxBuff());
}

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

void DmMotor::enable() noexcept
{
    stop_flag_ = MotorWorkingState::Enabled;
}

void DmMotor::stop() noexcept
{
    stop_flag_ = MotorWorkingState::Stop;
}

void DmMotor::setRef(float ref) noexcept
{
    pid_ref_ = ref;
}

bool DmMotor::isOnline() const noexcept
{
    return rx_init_flag_ &&
           measure_.state != ErrState::CommLost &&
           rx_refresh_dt_ < kOfflineRefreshThreshold;
}

void DmMotor::caliEncoder()
{
    setMode(Mode::SetZero);
    bsp::Dwt::delay(0.01f);
}

void DmMotor::setOuterLoop(CloseLoopType type) noexcept
{
    motor_settings_.outer_loop_type = type;
}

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

void DmMotor::task()
{
    if (s_count_ == 0)
    {
        return;
    }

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
            const float sign = (setting.motor_reverse_flag == MotorDirection::Reverse) ? -1.0f : 1.0f;

            mailbox.position_des = floatToUint(sign * motor->mit_ref_angle_, kPosMin, kPosMax, 16);
            mailbox.velocity_des = floatToUint(sign * motor->mit_ref_speed_, kVelMin, kVelMax, 12);
            mailbox.torque_des = floatToUint(sign * motor->mit_ref_torque_, kTorqueMin, kTorqueMax, 12);
            mailbox.kp = floatToUint(motor->mit_kp_, kKpMin, kKpMax, 12);
            mailbox.kd = floatToUint(motor->mit_kd_, kKdMin, kKdMax, 12);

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
