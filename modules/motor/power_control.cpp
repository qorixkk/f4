/**
 * @file power_control.cpp
 * @brief 带二次功率预测与限幅模型的 DJI 底盘电机驱动实现
 *
 * 在标准 DJI 电机 CAN 分组收发、编码器多圈展开与速度闭环的基础上，引入
 * 二次功率估计模型 $P = k_1 \tau^2 + k_2 \omega^2 + K_p K_\tau \omega \tau + C$，
 * 当预测总功率超出裁判系统功率上限时按比例缩减各轮分配功率，并通过求根公式
 * 反解一元二次方程得到限幅后的电机电流指令。
 */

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

/**
 * @brief 设置指定索引电机的二次功率模型拟合参数
 * @param index    电机实例索引（0 ~ kMaxCount-1）
 * @param k1       力矩（电流指令）二次项损耗系数
 * @param k2       转速二次项机械/铁损系数
 * @param constant 静态基础功耗常数项（W）
 */
void PowerMotor::setModelParams(std::size_t index, float k1, float k2, float constant) noexcept
{
    if (index >= kMaxCount) {
        return;
    }
    s_k1_[index] = k1;
    s_k2_[index] = k2;
    s_constant_[index] = constant;
}

/**
 * @brief 根据电机型号、CAN 总线与电调 ID 分配发送分组、槽位及反馈接收 ID
 * @param can_cfg 待填充/校验的 CAN 设备配置（输入 tx_id 为 1~8 电机编号，输出为分组发送 ID）
 * @return true 分配成功；false 句柄或 ID 非法
 */
bool PowerMotor::assignSenderGroup(bsp::CanDevice::Config &can_cfg)
{
    if (can_cfg.can_handle == nullptr || can_cfg.tx_id == 0U || can_cfg.tx_id > 8U) {
        LOGERROR("[power_motor] Invalid CAN handle or motor tx_id [%lu].",
                 static_cast<unsigned long>(can_cfg.tx_id));
        return false;
    }

    const uint8_t motor_id = static_cast<uint8_t>(can_cfg.tx_id - 1U); // 转换为 0-based 电机编号
    uint8_t motor_send_num = 0;                                        // 报文内 4 个槽位中的索引（0~3）
    uint8_t motor_grouping = 0;                                        // 6 个共享发送组中的组号（0~5）

    // DJI 电调协议分组规则：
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
            LOGERROR("[power_motor] You must not register other motors using the API of DJI power motor.");
        }
    }

    // 校验同一 CAN 总线上是否存在重复的反馈 rx_id，防止电调地址冲突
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

/**
 * @brief 解析 DJI 电调 8 字节 CAN 反馈帧并完成速度/电流一阶低通滤波与多圈角度展开
 * @param rxbuff 指向 8 字节 CAN 接收缓冲区的指针
 */
void PowerMotor::decodeFeedback(const uint8_t *rxbuff)
{
    daemon_.reload();
    dt_ = bsp::Dwt::getDeltaT(&feed_cnt_);

    // 字节 [0..1]：大端无符号 16 位机械编码器值（0~8191），映射为单圈角度（0~360°）
    measure_.last_ecd = measure_.ecd;
    measure_.ecd = static_cast<uint16_t>((static_cast<uint16_t>(rxbuff[0]) << 8) | rxbuff[1]);
    measure_.angle_single_round = kEcdAngleCoef * static_cast<float>(measure_.ecd);

    // 字节 [2..3]：大端有符号 16 位转速（rpm），转换为 deg/s 后做一阶指数低通滤波
    const auto raw_speed = static_cast<int16_t>((static_cast<uint16_t>(rxbuff[2]) << 8) | rxbuff[3]);
    measure_.speed_aps = (1.0f - kSpeedSmoothCoef) * measure_.speed_aps +
                         kRpm2DegPerSec * kSpeedSmoothCoef * static_cast<float>(raw_speed);

    // 字节 [4..5]：大端有符号 16 位实际转矩电流，同样做一阶指数低通滤波
    const auto raw_current = static_cast<int16_t>((static_cast<uint16_t>(rxbuff[4]) << 8) | rxbuff[5]);
    measure_.real_current = static_cast<int16_t>(
        (1.0f - kCurrentSmoothCoef) * static_cast<float>(measure_.real_current) +
        kCurrentSmoothCoef * static_cast<float>(raw_current));

    // 字节 [6]：电机温度（℃）
    measure_.temperature = rxbuff[6];

    // 编码器多圈展开（unwrap）：相邻两帧跳变超过半圈（4096）说明发生过零翻转
    const int32_t delta_ecd = static_cast<int32_t>(measure_.ecd) - static_cast<int32_t>(measure_.last_ecd);
    if (delta_ecd > 4096) {
        measure_.total_round--;
    } else if (delta_ecd < -4096) {
        measure_.total_round++;
    }
    measure_.total_angle = static_cast<float>(measure_.total_round) * 360.0f + measure_.angle_single_round;
}

/**
 * @brief CAN 接收中断回调，路由至对应电机实例进行帧解码
 */
void PowerMotor::canRxCallback(bsp::CanDevice *dev)
{
    if (dev == nullptr || dev->owner() == nullptr) {
        return;
    }
    auto *motor = static_cast<PowerMotor *>(dev->owner());
    motor->decodeFeedback(dev->rxBuff());
}

/**
 * @brief 守护线程超时回调，在电机 CAN 反馈掉线时输出告警日志
 */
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

/**
 * @brief 初始化功率控制电机实例（配置 PID、CAN 分组与掉线守护）
 * @param config 电机初始化配置结构体
 * @return true 初始化成功；false 已初始化、达到上限或外设初始化失败
 */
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

/**
 * @brief 从静态对象池分配并初始化一个功率控制电机实例
 * @param config 电机初始化配置
 * @return 成功返回实例指针，对象池耗尽或初始化失败返回 nullptr
 */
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

/**
 * @brief 运行期动态切换位置环或速度环的反馈数据源
 */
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

/**
 * @brief 执行所有功率控制电机的速度闭环计算、总功率二次模型限幅与 CAN 分组发送
 */
void PowerMotor::control()
{
    s_initial_total_power_ = 0.0f;

    // 1. 计算各电机速度环输出及二次功率模型预测功率
    // 校验同一 CAN 总线上是否存在重复的反馈 rx_id，防止电调地址冲突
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

            // 二次功率估计模型：P_i = k1 * I^2 + k2 * w^2 + K_p * K_t * w * I + C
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
    // 校验同一 CAN 总线上是否存在重复的反馈 rx_id，防止电调地址冲突
    for (std::size_t i = 0; i < s_count_; ++i) {
        if (s_initial_give_power_[i] < 0.0f) {
            continue;
        }
        s_initial_total_power_ += s_initial_give_power_[i];
    }

    // 3. 若预测总功率超出上限，按比例缩减并反解一元二次方程得到限幅后的电流输出
    if (s_initial_total_power_ > s_chassis_max_power_ && s_initial_total_power_ > 0.0f) {
        const float ratio = s_chassis_max_power_ / s_initial_total_power_;
        // 校验同一 CAN 总线上是否存在重复的反馈 rx_id，防止电调地址冲突
    for (std::size_t i = 0; i < s_count_; ++i) {
            const Measure &measure = s_instances_[i]->measure_;
            const float pid_measure = measure.speed_aps / kRpm2DegPerSec; // deg/s -> rpm
            s_initial_give_power_[i] *= ratio;
            if (s_initial_give_power_[i] < 0.0f) {
                continue;
            }

            // 求解一元二次方程 a*I^2 + b*I + c = 0，保持原电流输出方向选取对应实根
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
    // 校验同一 CAN 总线上是否存在重复的反馈 rx_id，防止电调地址冲突
    for (std::size_t i = 0; i < s_count_; ++i) {
        PowerMotor *motor = s_instances_[i];
        const auto set = static_cast<int16_t>(s_power_control_out_[i]);
        const uint8_t group = motor->sender_group_;
        const uint8_t num = motor->message_num_;
        auto &tx_buff = s_sender_tx_buff_[group];

        // 急停状态清零对应槽位，否则按大端序写入有符号 16 位电流指令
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
