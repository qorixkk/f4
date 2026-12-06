#include "power_control.hpp"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "general_def.hpp"

#include <cmath>
#include <cstring>

namespace mod {

std::array<PowerMotor *, PowerMotor::kMaxCount> PowerMotor::s_instances_{};
std::size_t PowerMotor::s_count_ = 0;
std::array<PowerMotor, PowerMotor::kMaxCount> PowerMotor::s_pool_{};
std::size_t PowerMotor::s_pool_used_ = 0;

std::array<bsp::CanDevice *, PowerMotor::kSenderGroupCount> PowerMotor::s_sender_devs_{};
std::array<std::array<uint8_t, bsp::CanDevice::kMaxDataLen>, PowerMotor::kSenderGroupCount> PowerMotor::s_sender_tx_buff_{};
std::array<bool, PowerMotor::kSenderGroupCount> PowerMotor::s_sender_enable_flag_{};

std::array<float, PowerMotor::kMaxCount> PowerMotor::s_k1_{1.23e-07f, 1.23e-07f, 1.23e-07f, 1.23e-07f};
std::array<float, PowerMotor::kMaxCount> PowerMotor::s_k2_{1.453e-07f, 1.453e-07f, 1.453e-07f, 1.453e-07f};
std::array<float, PowerMotor::kMaxCount> PowerMotor::s_constant_{4.081f, 4.081f, 4.081f, 4.081f};
std::array<float, PowerMotor::kMaxCount> PowerMotor::s_initial_torque_{};
std::array<float, PowerMotor::kMaxCount> PowerMotor::s_power_control_out_{};
std::array<float, PowerMotor::kMaxCount> PowerMotor::s_initial_give_power_{};
float PowerMotor::s_chassis_max_power_ = 0.0f;
float PowerMotor::s_initial_total_power_ = 0.0f;

void PowerMotor::setModelParams(std::size_t index, float k1, float k2, float constant) noexcept
{
    if (index >= kMaxCount) {
        return;
    }
    s_k1_[index] = k1;
    s_k2_[index] = k2;
    s_constant_[index] = constant;
}

bool PowerMotor::assignSenderGroup(bsp::CanDevice::Config &can_cfg)
{
    if (can_cfg.can_handle == nullptr || can_cfg.tx_id == 0U || can_cfg.tx_id > 8U) {
        LOGERROR("[power_motor] Invalid CAN handle or motor tx_id [%lu].",
                 static_cast<unsigned long>(can_cfg.tx_id));
        return false;
    }

    const uint8_t motor_id = static_cast<uint8_t>(can_cfg.tx_id - 1U);
    uint8_t motor_send_num = 0;
    uint8_t motor_grouping = 0;

    switch (motor_type_) {
    case MotorType::M2006:
    case MotorType::M3508:
        if (motor_id < 4U) {
            motor_send_num = motor_id;
            motor_grouping = (can_cfg.can_handle == &hcan1) ? 1U : 4U;
        } else {
            motor_send_num = static_cast<uint8_t>(motor_id - 4U);
            motor_grouping = (can_cfg.can_handle == &hcan1) ? 0U : 3U;
        }
        can_cfg.rx_id = 0x200U + motor_id + 1U;
        break;

    case MotorType::GM6020:
        if (motor_id < 4U) {
            motor_send_num = motor_id;
            motor_grouping = (can_cfg.can_handle == &hcan1) ? 0U : 3U;
        } else {
            motor_send_num = static_cast<uint8_t>(motor_id - 4U);
            motor_grouping = (can_cfg.can_handle == &hcan1) ? 2U : 5U;
        }
        can_cfg.rx_id = 0x204U + motor_id + 1U;
        break;

    default:
        while (true) {
            LOGERROR("[power_motor] You must not register other motors using the API of DJI power motor.");
        }
    }

    for (std::size_t i = 0; i < s_count_; ++i) {
        if (s_instances_[i]->can_dev_.canHandle() == can_cfg.can_handle &&
            s_instances_[i]->can_dev_.rxId() == can_cfg.rx_id) {
            LOGERROR("[power_motor] ID crash. Check in debug mode for duplicate rx_id.");
            const uint16_t can_bus = (can_cfg.can_handle == &hcan1) ? 1U : 2U;
            while (true) {
                LOGERROR("[power_motor] id [%lu], can_bus [%u]",
                         static_cast<unsigned long>(can_cfg.rx_id), can_bus);
            }
        }
    }

    sender_group_ = motor_grouping;
    message_num_ = motor_send_num;
    can_cfg.tx_id = kSenderTxIds[motor_grouping];
    return true;
}

void PowerMotor::decodeFeedback(const uint8_t *rxbuff)
{
    daemon_.reload();
    dt_ = bsp::Dwt::getDeltaT(&feed_cnt_);

    measure_.last_ecd = measure_.ecd;
    measure_.ecd = static_cast<uint16_t>((static_cast<uint16_t>(rxbuff[0]) << 8) | rxbuff[1]);
    measure_.angle_single_round = kEcdAngleCoef * static_cast<float>(measure_.ecd);

    const auto raw_speed = static_cast<int16_t>((static_cast<uint16_t>(rxbuff[2]) << 8) | rxbuff[3]);
    measure_.speed_aps = (1.0f - kSpeedSmoothCoef) * measure_.speed_aps +
                         kRpm2DegPerSec * kSpeedSmoothCoef * static_cast<float>(raw_speed);

    const auto raw_current = static_cast<int16_t>((static_cast<uint16_t>(rxbuff[4]) << 8) | rxbuff[5]);
    measure_.real_current = static_cast<int16_t>(
        (1.0f - kCurrentSmoothCoef) * static_cast<float>(measure_.real_current) +
        kCurrentSmoothCoef * static_cast<float>(raw_current));

    measure_.temperature = rxbuff[6];

    const int32_t delta_ecd = static_cast<int32_t>(measure_.ecd) - static_cast<int32_t>(measure_.last_ecd);
    if (delta_ecd > 4096) {
        measure_.total_round--;
    } else if (delta_ecd < -4096) {
        measure_.total_round++;
    }
    measure_.total_angle = static_cast<float>(measure_.total_round) * 360.0f + measure_.angle_single_round;
}

void PowerMotor::canRxCallback(bsp::CanDevice *dev)
{
    if (dev == nullptr || dev->owner() == nullptr) {
        return;
    }
    auto *motor = static_cast<PowerMotor *>(dev->owner());
    motor->decodeFeedback(dev->rxBuff());
}

void PowerMotor::lostCallback(void *owner)
{
    if (owner == nullptr) {
        return;
    }
    const auto *motor = static_cast<const PowerMotor *>(owner);
    const uint16_t can_bus = (motor->can_dev_.canHandle() == &hcan1) ? 1U : 2U;
    LOGWARNING("[power_motor] Motor lost, can bus [%u], id [%lu]",
               can_bus, static_cast<unsigned long>(motor->motor_id_));
}

bool PowerMotor::init(const MotorInitConfig &config)
{
    if (initialized_ || s_count_ >= kMaxCount) {
        return false;
    }

    measure_ = Measure{};
    motor_type_ = config.motor_type;
    settings_ = config.controller_setting_init_config;
    controller_.init(config.controller_param_init_config);
    motor_id_ = config.can_init_config.tx_id;
    feed_cnt_ = 0;
    dt_ = 0.0f;

    bsp::CanDevice::Config can_cfg = config.can_init_config;
    if (!assignSenderGroup(can_cfg)) {
        return false;
    }

    can_cfg.callback = &PowerMotor::canRxCallback;
    can_cfg.owner = this;
    if (!can_dev_.init(can_cfg)) {
        return false;
    }

    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = 2; // 20ms 未收到数据则判定掉线
    daemon_cfg.init_count = 0;
    daemon_cfg.callback = &PowerMotor::lostCallback;
    daemon_cfg.owner = this;
    if (!daemon_.init(daemon_cfg)) {
        return false;
    }

    s_sender_enable_flag_[sender_group_] = true;
    if (s_sender_devs_[sender_group_] == nullptr) {
        s_sender_devs_[sender_group_] = &can_dev_;
    }

    enable();
    s_instances_[s_count_++] = this;
    initialized_ = true;
    return true;
}

PowerMotor *PowerMotor::registerInstance(const MotorInitConfig &config)
{
    if (s_pool_used_ >= kMaxCount) {
        LOGERROR("[power_motor] Static pool exhausted (max %u).", static_cast<unsigned>(kMaxCount));
        return nullptr;
    }

    PowerMotor *instance = &s_pool_[s_pool_used_++];
    if (!instance->init(config)) {
        return nullptr;
    }
    return instance;
}

void PowerMotor::changeFeed(CloseLoopType loop, FeedbackSource source) noexcept
{
    if (loop == CloseLoopType::AngleLoop) {
        settings_.angle_feedback_source = source;
    } else if (loop == CloseLoopType::SpeedLoop) {
        settings_.speed_feedback_source = source;
    } else {
        LOGERROR("[power_motor] loop type error, check memory access and func param");
    }
}

void PowerMotor::control()
{
    s_initial_total_power_ = 0.0f;

    // 1. 计算各电机速度环输出及二次功率模型预测功率
    for (std::size_t i = 0; i < s_count_; ++i) {
        PowerMotor *motor = s_instances_[i];
        const MotorControlSetting &setting = motor->settings_;
        MotorController &ctrl = motor->controller_;
        const Measure &measure = motor->measure_;

        float pid_ref = ctrl.pid_ref;
        if (setting.motor_reverse_flag == MotorDirection::Reverse) {
            pid_ref = -pid_ref;
        }

        s_initial_give_power_[i] = 0.0f;

        if (hasLoop(setting.close_loop_type, CloseLoopType::SpeedLoop) &&
            hasLoop(setting.outer_loop_type, CloseLoopType::AngleAndSpeedLoop)) {
            if (hasFeedforward(setting.feedforward_flag, FeedforwardType::Speed) &&
                ctrl.speed_feedforward_ptr != nullptr) {
                pid_ref += *ctrl.speed_feedforward_ptr;
            }

            const float pid_measure =
                (setting.speed_feedback_source == FeedbackSource::OtherFeed &&
                 ctrl.other_speed_feedback_ptr != nullptr)
                    ? *ctrl.other_speed_feedback_ptr
                    : (measure.speed_aps / kRpm2DegPerSec); // deg/s -> rpm

            pid_ref = ctrl.speed_pid.calculate(pid_ref, pid_measure);
            s_initial_torque_[i] = pid_ref;
            s_power_control_out_[i] = pid_ref;

            const float term_a = s_k1_[i] * s_initial_torque_[i] * s_initial_torque_[i];
            const float term_b = s_k2_[i] * pid_measure * pid_measure;
            const float term_c = kPowerCoef * pid_measure * s_initial_torque_[i] * kTorqueCoef;
            s_initial_give_power_[i] = term_a + term_b + term_c + s_constant_[i];
        }

        if (setting.feedback_reverse_flag == FeedbackDirection::Reverse) {
            pid_ref = -pid_ref;
        }

        s_power_control_out_[i] = pid_ref;
    }

    // 2. 累加正功率（忽略发电减速产生的负功率）
    for (std::size_t i = 0; i < s_count_; ++i) {
        if (s_initial_give_power_[i] < 0.0f) {
            continue;
        }
        s_initial_total_power_ += s_initial_give_power_[i];
    }

    // 3. 若预测总功率超出上限，按比例缩减并反解一元二次方程得到限幅后的电流输出
    if (s_initial_total_power_ > s_chassis_max_power_ && s_initial_total_power_ > 0.0f) {
        const float ratio = s_chassis_max_power_ / s_initial_total_power_;
        for (std::size_t i = 0; i < s_count_; ++i) {
            const Measure &measure = s_instances_[i]->measure_;
            const float pid_measure = measure.speed_aps / kRpm2DegPerSec; // deg/s -> rpm
            s_initial_give_power_[i] *= ratio;
            if (s_initial_give_power_[i] < 0.0f) {
                continue;
            }

            const float a = s_k1_[i];
            const float b = kTorqueCoef * kPowerCoef * pid_measure;
            const float c = s_k2_[i] * pid_measure * pid_measure - s_initial_give_power_[i] + s_constant_[i];
            const float disc = b * b - 4.0f * a * c;
            const float sqrt_disc = (disc > 0.0f) ? std::sqrt(disc) : 0.0f;

            if (s_power_control_out_[i] > 0.0f) {
                s_power_control_out_[i] = (-b + sqrt_disc) / (2.0f * a);
                if (s_power_control_out_[i] > kMaxCurrentOutput) {
                    s_power_control_out_[i] = kMaxCurrentOutput;
                }
            } else {
                s_power_control_out_[i] = (-b - sqrt_disc) / (2.0f * a);
                if (s_power_control_out_[i] < -kMaxCurrentOutput) {
                    s_power_control_out_[i] = -kMaxCurrentOutput;
                }
            }
        }
    }

    // 4. 分组打包并发送 CAN 报文
    for (std::size_t i = 0; i < s_count_; ++i) {
        PowerMotor *motor = s_instances_[i];
        const auto set = static_cast<int16_t>(s_power_control_out_[i]);
        const uint8_t group = motor->sender_group_;
        const uint8_t num = motor->message_num_;
        auto &tx_buff = s_sender_tx_buff_[group];

        if (motor->stop_flag_ == MotorWorkingState::Stop) {
            tx_buff[2U * num] = 0U;
            tx_buff[2U * num + 1U] = 0U;
        } else {
            tx_buff[2U * num] = static_cast<uint8_t>(static_cast<uint16_t>(set) >> 8);
            tx_buff[2U * num + 1U] = static_cast<uint8_t>(static_cast<uint16_t>(set) & 0x00FFU);
        }
    }

    for (std::size_t g = 0; g < kSenderGroupCount; ++g) {
        if (s_sender_enable_flag_[g] && s_sender_devs_[g] != nullptr) {
            s_sender_devs_[g]->transmit(s_sender_tx_buff_[g].data(), bsp::CanDevice::kMaxDataLen);
        }
    }
}

} // namespace mod
