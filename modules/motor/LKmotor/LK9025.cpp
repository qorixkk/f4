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

void LkMotor::decodeCallback(bsp::CanDevice *motor_can)
{
    if (motor_can == nullptr || motor_can->owner() == nullptr)
    {
        return;
    }
    auto *motor = static_cast<LkMotor *>(motor_can->owner());
    motor->decode(motor_can->rxBuff());
}

void LkMotor::decode(const uint8_t *rx_buff)
{
    daemon_.reload();
    measure_.feed_dt = bsp::Dwt::getDeltaT(&measure_.feed_dwt_cnt);

    measure_.last_ecd = measure_.ecd;
    measure_.ecd = static_cast<uint16_t>((static_cast<uint16_t>(rx_buff[7]) << 8) | rx_buff[6]);

    measure_.angle_single_round = kEcdAngleCoef * static_cast<float>(measure_.ecd);

    const auto raw_speed = static_cast<int16_t>((static_cast<uint16_t>(rx_buff[5]) << 8) | rx_buff[4]);
    measure_.speed_rads = (1.0f - kSpeedSmoothCoef) * measure_.speed_rads +
                          kDeg2Rad * kSpeedSmoothCoef * static_cast<float>(raw_speed);

    const auto raw_current = static_cast<int16_t>((static_cast<uint16_t>(rx_buff[3]) << 8) | rx_buff[2]);
    measure_.real_current = static_cast<int16_t>(
        (1.0f - kCurrentSmoothCoef) * static_cast<float>(measure_.real_current) +
        kCurrentSmoothCoef * static_cast<float>(raw_current));

    measure_.temperature = rx_buff[1];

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

void LkMotor::lostCallback(void *motor_ptr)
{
    if (motor_ptr == nullptr)
    {
        return;
    }
    static_cast<LkMotor *>(motor_ptr)->onLost();
}

void LkMotor::onLost()
{
    bsp::log::warning("[LKMotor] motor lost, id: %u", static_cast<unsigned>(motor_id_));
}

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

void LkMotor::enable() noexcept
{
    stop_flag_ = MotorWorkingState::Enabled;
}

void LkMotor::stop() noexcept
{
    stop_flag_ = MotorWorkingState::Stop;
}

void LkMotor::setRef(float ref) noexcept
{
    controller_.pid_ref = ref;
}

bool LkMotor::isOnline() const noexcept
{
    return daemon_.isOnline();
}

void LkMotor::setOuterLoop(CloseLoopType type) noexcept
{
    motor_settings_.outer_loop_type = type;
}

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
