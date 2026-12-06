/**
 * @file dji_motor.cpp
 * @brief DJI 无刷电机（M3508 / M2006 / GM6020）驱动与串级 PID 控制实现
 *
 * 负责管理 DJI 电调的 CAN 分组打包发送（0x1FF / 0x200 / 0x2FF）、反馈帧解码、
 * 编码器多圈展开、掉线守护以及位置-速度-电流三环串级 PID 控制。
 */

#include "dji_motor.hpp"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "general_def.hpp"

#include <cstring>

namespace mod {

std::array<DjiMotor *, DjiMotor::kMaxCount> DjiMotor::s_instances_{};
std::size_t DjiMotor::s_count_ = 0;
std::array<DjiMotor, DjiMotor::kMaxCount> DjiMotor::s_pool_{};
std::size_t DjiMotor::s_pool_used_ = 0;

std::array<bsp::CanDevice *, DjiMotor::kSenderGroupCount> DjiMotor::s_sender_devs_{};
std::array<std::array<uint8_t, bsp::CanDevice::kMaxDataLen>, DjiMotor::kSenderGroupCount> DjiMotor::s_sender_tx_buff_{};
std::array<bool, DjiMotor::kSenderGroupCount> DjiMotor::s_sender_enable_flag_{};

/**
 * @brief 根据电机类型、CAN 总线与电调 ID 分配共享发送分组、报文槽位与反馈接收 ID
 * @param can_cfg CAN 设备配置（入参 tx_id 为 1~8 电机编号，出参更新为分组发送 ID 与反馈 rx_id）
 * @return true 分配成功；false 句柄或 ID 越界
 */
bool DjiMotor::assignSenderGroup(bsp::CanDevice::Config &can_cfg)
{
    if (can_cfg.can_handle == nullptr || can_cfg.tx_id == 0U || can_cfg.tx_id > 8U) {
        LOGERROR("[dji_motor] Invalid CAN handle or motor tx_id [%lu].",
                 static_cast<unsigned long>(can_cfg.tx_id));
        return false;
    }

    const uint8_t motor_id = static_cast<uint8_t>(can_cfg.tx_id - 1U); // 下标从 0 开始
    uint8_t motor_send_num = 0;                                        // 8 字节报文内的 2 字节槽位号（0~3）
    uint8_t motor_grouping = 0;                                        // 共享发送分组号（CAN1: 0~2, CAN2: 3~5）

    // 按 DJI 电调协议映射分组：
    // M2006/M3508: ID 1~4 -> 0x200(组1/4), ID 5~8 -> 0x1FF(组0/3), 反馈 ID = 0x201~0x208
    // GM6020:      ID 1~4 -> 0x1FF(组0/3), ID 5~8 -> 0x2FF(组2/5), 反馈 ID = 0x205~0x20B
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
            LOGERROR("[dji_motor] You must not register other motors using the API of DJI motor.");
        }
    }

    // 检查同总线接收 ID 冲突（如 GM6020 ID 1-4 与 M2006/M3508 ID 5-8）
    for (std::size_t i = 0; i < s_count_; ++i) {
        if (s_instances_[i]->can_dev_.canHandle() == can_cfg.can_handle &&
            s_instances_[i]->can_dev_.rxId() == can_cfg.rx_id) {
            LOGERROR("[dji_motor] ID crash. Check in debug mode for duplicate rx_id.");
            const uint16_t can_bus = (can_cfg.can_handle == &hcan1) ? 1U : 2U;
            while (true) {
                LOGERROR("[dji_motor] id [%lu], can_bus [%u]",
                         static_cast<unsigned long>(can_cfg.rx_id), can_bus);
            }
        }
    }

    sender_group_ = motor_grouping;
    message_num_ = motor_send_num;
    can_cfg.tx_id = kSenderTxIds[motor_grouping];
    return true;
}

/**
 * @brief 解码 DJI 电调 8 字节 CAN 反馈帧，更新编码器、转速、电流、温度及多圈角度
 * @param rxbuff 指向 8 字节 CAN 接收数据的指针
 */
void DjiMotor::decodeFeedback(const uint8_t *rxbuff)
{
    daemon_.reload();
    dt_ = bsp::Dwt::getDeltaT(&feed_cnt_);

    // 字节 [0..1]：大端无符号 16 位机械编码器值（0~8191），换算为单圈角度（0~360°）
    measure_.last_ecd = measure_.ecd;
    measure_.ecd = static_cast<uint16_t>((static_cast<uint16_t>(rxbuff[0]) << 8) | rxbuff[1]);
    measure_.angle_single_round = kEcdAngleCoef * static_cast<float>(measure_.ecd);

    // 字节 [2..3]：大端有符号 16 位转速（rpm -> deg/s），经一阶指数滤波抑制量化噪声
    const auto raw_speed = static_cast<int16_t>((static_cast<uint16_t>(rxbuff[2]) << 8) | rxbuff[3]);
    measure_.speed_aps = (1.0f - kSpeedSmoothCoef) * measure_.speed_aps +
                         kRpm2DegPerSec * kSpeedSmoothCoef * static_cast<float>(raw_speed);

    // 字节 [4..5]：大端有符号 16 位实际转矩电流，经一阶指数滤波平滑
    const auto raw_current = static_cast<int16_t>((static_cast<uint16_t>(rxbuff[4]) << 8) | rxbuff[5]);
    measure_.real_current = static_cast<int16_t>(
        (1.0f - kCurrentSmoothCoef) * static_cast<float>(measure_.real_current) +
        kCurrentSmoothCoef * static_cast<float>(raw_current));

    // 字节 [6]：电机绕组/电调反馈温度（℃）
    measure_.temperature = rxbuff[6];

    // 多圈角度展开（unwrap）：假设相邻两次采样间转过的机械角度小于 180°（4096 刻度）
    const int32_t delta_ecd = static_cast<int32_t>(measure_.ecd) - static_cast<int32_t>(measure_.last_ecd);
    if (delta_ecd > 4096) {
        measure_.total_round--;
    } else if (delta_ecd < -4096) {
        measure_.total_round++;
    }
    measure_.total_angle = static_cast<float>(measure_.total_round) * 360.0f + measure_.angle_single_round;
}

/**
 * @brief CAN 接收中断回调，将原始帧转交至所属电机实例解码
 */
void DjiMotor::canRxCallback(bsp::CanDevice *dev)
{
    if (dev == nullptr || dev->owner() == nullptr) {
        return;
    }
    auto *motor = static_cast<DjiMotor *>(dev->owner());
    motor->decodeFeedback(dev->rxBuff());
}

/**
 * @brief 守护线程超时回调，在电机反馈掉线时记录告警信息
 */
void DjiMotor::lostCallback(void *owner)
{
    if (owner == nullptr) {
        return;
    }
    const auto *motor = static_cast<const DjiMotor *>(owner);
    const uint16_t can_bus = (motor->can_dev_.canHandle() == &hcan1) ? 1U : 2U;
    LOGWARNING("[dji_motor] Motor lost, can bus [%u], id [%lu]",
               can_bus, static_cast<unsigned long>(motor->motor_id_));
}

/**
 * @brief 初始化 DJI 电机实例（绑定控制器参数、CAN 收发分组与掉线守护）
 * @param config 电机初始化配置
 * @return true 初始化成功；false 已初始化、实例超限或外设注册失败
 */
bool DjiMotor::init(const MotorInitConfig &config)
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

    can_cfg.callback = &DjiMotor::canRxCallback;
    can_cfg.owner = this;
    if (!can_dev_.init(can_cfg)) {
        return false;
    }

    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = 2; // 20ms 未收到数据则判定掉线
    daemon_cfg.init_count = 0;
    daemon_cfg.callback = &DjiMotor::lostCallback;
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

/**
 * @brief 从静态对象池分配并注册一个 DJI 电机实例
 * @param config 电机初始化配置
 * @return 成功返回实例指针，对象池满或初始化失败返回 nullptr
 */
DjiMotor *DjiMotor::registerInstance(const MotorInitConfig &config)
{
    if (s_pool_used_ >= kMaxCount) {
        LOGERROR("[dji_motor] Static pool exhausted (max %u).", static_cast<unsigned>(kMaxCount));
        return nullptr;
    }

    DjiMotor *instance = &s_pool_[s_pool_used_++];
    if (!instance->init(config)) {
        return nullptr;
    }
    return instance;
}

/**
 * @brief 运行期动态切换位置环或速度环的反馈来源（电机编码器 / 外部传感器）
 */
void DjiMotor::changeFeed(CloseLoopType loop, FeedbackSource source) noexcept
{
    if (loop == CloseLoopType::AngleLoop) {
        settings_.angle_feedback_source = source;
    } else if (loop == CloseLoopType::SpeedLoop) {
        settings_.speed_feedback_source = source;
    } else {
        LOGERROR("[dji_motor] loop type error, check memory access and func param");
    }
}

/**
 * @brief 遍历所有已注册 DJI 电机执行串级 PID 解算，并将控制量分组打包发送至 CAN 总线
 */
void DjiMotor::control()
{
    for (std::size_t i = 0; i < s_count_; ++i) {
        DjiMotor *motor = s_instances_[i];
        const MotorControlSetting &setting = motor->settings_;
        MotorController &ctrl = motor->controller_;
        const Measure &measure = motor->measure_;

        float pid_ref = ctrl.pid_ref;
        if (setting.motor_reverse_flag == MotorDirection::Reverse) {
            pid_ref = -pid_ref;
        }

        // 位置环：仅当启用位置环且外层闭环为位置环时计算
        if (hasLoop(setting.close_loop_type, CloseLoopType::AngleLoop) &&
            setting.outer_loop_type == CloseLoopType::AngleLoop) {
            const float pid_measure =
                (setting.angle_feedback_source == FeedbackSource::OtherFeed &&
                 ctrl.other_angle_feedback_ptr != nullptr)
                    ? *ctrl.other_angle_feedback_ptr
                    : measure.total_angle;
            pid_ref = ctrl.angle_pid.calculate(pid_ref, pid_measure);
        }

        // 速度环：外层闭环为位置或速度且启用速度环时计算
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
                    : measure.speed_aps;
            pid_ref = ctrl.speed_pid.calculate(pid_ref, pid_measure);
        }

        // 电流环：只要启用电流环就计算（仅支持电机自身电流反馈）
        if (hasFeedforward(setting.feedforward_flag, FeedforwardType::Current) &&
            ctrl.current_feedforward_ptr != nullptr) {
            pid_ref += *ctrl.current_feedforward_ptr;
        }
        if (hasLoop(setting.close_loop_type, CloseLoopType::CurrentLoop)) {
            pid_ref = ctrl.current_pid.calculate(pid_ref, static_cast<float>(measure.real_current));
        }

        if (setting.feedback_reverse_flag == FeedbackDirection::Reverse) {
            pid_ref = -pid_ref;
        }

        // 将 16 位有符号控制量按大端序填入所属发送组对应槽位；急停时输出置零
        const auto set = static_cast<int16_t>(pid_ref);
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

    // 逐组发送已启用的共享 CAN 控制帧
    for (std::size_t g = 0; g < kSenderGroupCount; ++g) {
        if (s_sender_enable_flag_[g] && s_sender_devs_[g] != nullptr) {
            s_sender_devs_[g]->transmit(s_sender_tx_buff_[g].data(), bsp::CanDevice::kMaxDataLen);
        }
    }
}

} // namespace mod
