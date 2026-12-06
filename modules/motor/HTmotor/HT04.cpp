/**
 * @file HT04.cpp
 * @brief 海泰（HT04）关节电机驱动与串级 PID 控制实现
 *
 * 负责海泰电机 MIT 协议模式的 CAN 帧定点量化与解码、上电编码器零点标定、
 * 掉线守护与自动重使能、位置-速度-电流三环串级控制以及独立 RTOS 控制任务创建。
 */

#include "HT04.hpp"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "general_def.hpp"
#include "user_lib.hpp"

#include <cstring>

namespace mod {

std::array<HtMotor *, HtMotor::kMaxCount> HtMotor::s_instances_{};
std::size_t HtMotor::s_count_ = 0;
std::array<HtMotor, HtMotor::kMaxCount> HtMotor::s_pool_{};
std::size_t HtMotor::s_pool_used_ = 0;
std::array<osThreadId, HtMotor::kMaxCount> HtMotor::s_task_handles_{};
std::array<uint8_t, 6> HtMotor::s_zero_buff_{};

/**
 * @brief 将浮点物理量线性量化为指定位宽的无符号整数（MIT 协议编码用）
 */
uint16_t HtMotor::floatToUint(float x, float x_min, float x_max, uint8_t bits) noexcept
{
    const float span = x_max - x_min;
    const float offset = x_min;
    return static_cast<uint16_t>((x - offset) * static_cast<float>((1U << bits) - 1U) / span);
}

/**
 * @brief 将指定位宽的无符号整数线性反量化为浮点物理量（MIT 协议解码用）
 */
float HtMotor::uintToFloat(int x_int, float x_min, float x_max, int bits) noexcept
{
    const float span = x_max - x_min;
    const float offset = x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + offset;
}

/**
 * @brief 发送海泰电机模式切换命令帧（前 7 字节 0xFF + 末字节模式码），随后恢复发送缓冲前 6 字节为零点帧模板
 */
void HtMotor::setMode(Mode cmd)
{
    uint8_t *tx_buff = can_device_.txBuff();
    std::memset(tx_buff, 0xFF, 7);
    tx_buff[7] = static_cast<uint8_t>(cmd);
    can_device_.transmit(8);
    // 恢复前 6 字节为位置/速度/kp/kd 全零的 MIT 模板，后续控制仅需覆写字节 [6..7] 的力矩域
    std::memcpy(tx_buff, s_zero_buff_.data(), s_zero_buff_.size());
}

/**
 * @brief CAN 接收中断回调，将反馈数据路由至对应海泰电机实例
 */
void HtMotor::decodeCallback(bsp::CanDevice *motor_can)
{
    if (motor_can == nullptr || motor_can->owner() == nullptr)
    {
        return;
    }
    auto *motor = static_cast<HtMotor *>(motor_can->owner());
    motor->decode(motor_can->rxBuff());
}

/**
 * @brief 解码海泰电机 CAN 反馈帧（16 位位置、12 位速度经均值滤波、12 位力矩经低通滤波）
 */
void HtMotor::decode(const uint8_t *rx_buff)
{
    daemon_.reload();
    measure_.feed_dt = bsp::Dwt::getDeltaT(&measure_.feed_cnt);

    // 字节 [1..2]：16 位位置反馈（rad）
    measure_.last_angle = measure_.total_angle;
    uint16_t tmp = static_cast<uint16_t>((static_cast<uint16_t>(rx_buff[1]) << 8) | rx_buff[2]);
    measure_.total_angle = uintToFloat(tmp, kPosMin, kPosMax, 16);

    // 字节 [3], [4][7:4]：12 位速度反馈（rad/s），扣除静态偏置后进行滑动均值滤波
    tmp = static_cast<uint16_t>((static_cast<uint16_t>(rx_buff[3]) << 4) | (rx_buff[4] >> 4));
    const float raw_speed = uintToFloat(tmp, kVelMin, kVelMax, 12) - kSpeedBias;
    measure_.speed_rads = alg::averageFilter(raw_speed, measure_.speed_buff, static_cast<uint8_t>(kSpeedBufferSize));

    // 字节 [4][3:0], [5]：12 位转矩/电流反馈，经一阶低通滤波平滑
    tmp = static_cast<uint16_t>((static_cast<uint16_t>(rx_buff[4] & 0x0FU) << 8) | rx_buff[5]);
    measure_.real_current = kCurrentSmoothCoef * uintToFloat(tmp, kTorqueMin, kTorqueMax, 12) +
                            (1.0f - kCurrentSmoothCoef) * measure_.real_current;
}

/**
 * @brief 守护线程超时回调，转发至实例掉线处理逻辑
 */
void HtMotor::lostCallback(void *motor_ptr)
{
    if (motor_ptr == nullptr)
    {
        return;
    }
    static_cast<HtMotor *>(motor_ptr)->onLost();
}

/**
 * @brief 处理电机掉线事件：打印告警并周期性重发进入电机模式指令尝试恢复通信
 */
void HtMotor::onLost()
{
    bsp::log::warning("[ht_motor] motor %lu lost", static_cast<unsigned long>(can_device_.txId()));
    if (++lost_cnt_ % 10 != 0)
    {
        setMode(Mode::MotorMode);
    }
}

/**
 * @brief 构造全零 MIT 控制帧模板并标定当前机械位置为编码器零点
 */
void HtMotor::calibEncoder()
{
    const uint16_t p = floatToUint(0.0f, kPosMin, kPosMax, 16);
    const uint16_t v = floatToUint(0.0f, kVelMin, kVelMax, 12);
    const uint16_t kp = floatToUint(0.0f, kKpMin, kKpMax, 12);
    const uint16_t kd = floatToUint(0.0f, kKdMin, kKdMax, 12);
    const uint16_t t = floatToUint(0.0f, kTorqueMin, kTorqueMax, 12);

    // MIT 协议 8 字节位打包：pos(16) + vel(12) + kp(12) + kd(12) + torque(12)
    uint8_t *buf = can_device_.txBuff();
    buf[0] = static_cast<uint8_t>(p >> 8);
    buf[1] = static_cast<uint8_t>(p & 0xFFU);
    buf[2] = static_cast<uint8_t>(v >> 4);
    buf[3] = static_cast<uint8_t>(((v & 0x0FU) << 4) | (kp >> 8));
    buf[4] = static_cast<uint8_t>(kp & 0xFFU);
    buf[5] = static_cast<uint8_t>(kd >> 4);
    buf[6] = static_cast<uint8_t>(((kd & 0x0FU) << 4) | (t >> 8));
    buf[7] = static_cast<uint8_t>(t & 0xFFU);

    // 缓存前 6 字节全零模板供纯力矩控制复用
    std::memcpy(s_zero_buff_.data(), buf, s_zero_buff_.size());
    can_device_.transmit(8);
    bsp::Dwt::delay(0.005f);
    setMode(Mode::ZeroPosition);
    bsp::Dwt::delay(0.005f);
}

/**
 * @brief 初始化海泰电机实例（配置 PID、CAN、掉线守护并执行上电进入模式与零点标定）
 */
bool HtMotor::init(const MotorInitConfig &config)
{
    if (!registered_ && s_count_ >= kMaxCount)
    {
        bsp::log::error("[ht_motor] Too many motors!");
        return false;
    }

    measure_ = Measure{};
    lost_cnt_ = 0;
    motor_settings_ = config.controller_setting_init_config;
    controller_.init(config.controller_param_init_config);

    bsp::CanDevice::Config can_cfg = config.can_init_config;
    can_cfg.callback = &HtMotor::decodeCallback;
    can_cfg.owner = this;
    if (!can_device_.init(can_cfg))
    {
        return false;
    }

    Daemon::Config daemon_cfg{};
    daemon_cfg.callback = &HtMotor::lostCallback;
    daemon_cfg.owner = this;
    daemon_cfg.reload_count = 5; // 50ms
    if (!daemon_.init(daemon_cfg))
    {
        return false;
    }

    enable();
    setMode(Mode::MotorMode);
    bsp::Dwt::delay(0.05f);
    calibEncoder();
    bsp::Dwt::delay(0.05f);

    if (!registered_)
    {
        s_instances_[s_count_++] = this;
        registered_ = true;
    }
    return true;
}

/**
 * @brief 从静态对象池分配并注册一个海泰电机实例
 */
HtMotor *HtMotor::registerInstance(const MotorInitConfig &config)
{
    if (s_pool_used_ >= kMaxCount)
    {
        bsp::log::error("[ht_motor] Too many motors!");
        return nullptr;
    }
    HtMotor *motor = &s_pool_[s_pool_used_];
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
void HtMotor::enable() noexcept
{
    stop_flag_ = MotorWorkingState::Enabled;
}

/**
 * @brief 停止电机控制输出（发送零力矩）
 */
void HtMotor::stop() noexcept
{
    stop_flag_ = MotorWorkingState::Stop;
}

/**
 * @brief 设置目标控制参考值（角度 deg / 角速度 deg/s / 力矩）
 */
void HtMotor::setRef(float ref) noexcept
{
    controller_.pid_ref = ref;
}

/**
 * @brief 查询电机 CAN 反馈是否在线
 */
bool HtMotor::isOnline() const noexcept
{
    return daemon_.isOnline();
}

/**
 * @brief 动态切换外环闭环类型
 */
void HtMotor::setOuterLoop(CloseLoopType type) noexcept
{
    motor_settings_.outer_loop_type = type;
}

/**
 * @brief 执行单个海泰电机的串级 PID（位置->速度->电流）解算并下发纯力矩 MIT 帧
 */
void HtMotor::controlStep()
{
    float pid_ref = controller_.pid_ref;
    float pid_measure = 0.0f;

    if (motor_settings_.motor_reverse_flag == MotorDirection::Reverse)
    {
        pid_ref *= -1.0f;
    }

    if (hasLoop(motor_settings_.close_loop_type, CloseLoopType::AngleLoop) &&
        motor_settings_.outer_loop_type == CloseLoopType::AngleLoop)
    {
        if (motor_settings_.angle_feedback_source == FeedbackSource::OtherFeed &&
            controller_.other_angle_feedback_ptr != nullptr)
        {
            pid_measure = *controller_.other_angle_feedback_ptr;
        }
        else
        {
            pid_measure = measure_.total_angle;
        }
        /* measure 单位为 rad，ref 为角度，统一到 degree 下计算 */
        pid_ref = controller_.angle_pid.calculate(pid_ref, pid_measure * kRad2Deg);
    }

    if (hasLoop(motor_settings_.close_loop_type, CloseLoopType::SpeedLoop) &&
        hasLoop(motor_settings_.outer_loop_type, CloseLoopType::AngleAndSpeedLoop))
    {
        if (hasFeedforward(motor_settings_.feedforward_flag, FeedforwardType::Speed) &&
            controller_.speed_feedforward_ptr != nullptr)
        {
            pid_ref += *controller_.speed_feedforward_ptr;
        }

        if (motor_settings_.speed_feedback_source == FeedbackSource::OtherFeed &&
            controller_.other_speed_feedback_ptr != nullptr)
        {
            pid_measure = *controller_.other_speed_feedback_ptr;
        }
        else
        {
            pid_measure = measure_.speed_rads;
        }
        /* measure 单位为 rad/s，ref 为 deg/s，统一到 deg/s 下计算 */
        pid_ref = controller_.speed_pid.calculate(pid_ref, pid_measure * kRad2Deg);
    }

    if (hasFeedforward(motor_settings_.feedforward_flag, FeedforwardType::Current) &&
        controller_.current_feedforward_ptr != nullptr)
    {
        pid_ref += *controller_.current_feedforward_ptr;
    }

    if (hasLoop(motor_settings_.close_loop_type, CloseLoopType::CurrentLoop))
    {
        pid_ref = controller_.current_pid.calculate(pid_ref, measure_.real_current);
    }

    float set = pid_ref;
    alg::limit(set, kTorqueMin, kTorqueMax);

    uint16_t tmp = floatToUint(set, kTorqueMin, kTorqueMax, 12);
    if (stop_flag_ == MotorWorkingState::Stop)
    {
        tmp = floatToUint(0.0f, kTorqueMin, kTorqueMax, 12);
    }

    // 仅覆写字节 [6..7] 的 12 位力矩指令（前 6 字节保持全零模板）
    uint8_t *tx_buff = can_device_.txBuff();
    tx_buff[6] = static_cast<uint8_t>(tmp >> 8);
    tx_buff[7] = static_cast<uint8_t>(tmp & 0xFFU);

    can_device_.transmit(8);
}

/**
 * @brief 单个海泰电机的独立 FreeRTOS 1kHz 控制线程入口
 */
[[noreturn]] void HtMotor::taskEntry(void const *argument)
{
    auto *motor = static_cast<HtMotor *>(const_cast<void *>(argument));
    while (true)
    {
        if (motor != nullptr)
        {
            motor->controlStep();
        }
        osDelay(1);
    }
}

/**
 * @brief 为所有已注册的海泰电机分别创建独立控制线程
 */
void HtMotor::controlInit()
{
    static char task_names[kMaxCount][4] = {"ht0", "ht1", "ht2", "ht3"};

    if (s_count_ == 0)
    {
        return;
    }

    for (std::size_t i = 0; i < s_count_; ++i)
    {
        osThreadDef_t thread_def{};
        thread_def.name = task_names[i];
        thread_def.pthread = &HtMotor::taskEntry;
        thread_def.tpriority = osPriorityNormal;
        thread_def.instances = 0;
        thread_def.stacksize = 128;
        s_task_handles_[i] = osThreadCreate(&thread_def, s_instances_[i]);
    }
}

/**
 * @brief 同步轮询模式控制入口：依次执行所有已注册海泰电机的单步控制
 */
void HtMotor::control()
{
    for (std::size_t i = 0; i < s_count_; ++i)
    {
        if (s_instances_[i] != nullptr)
        {
            s_instances_[i]->controlStep();
        }
    }
}

} // namespace mod
