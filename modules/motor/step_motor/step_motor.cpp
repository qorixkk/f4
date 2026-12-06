#include "step_motor.hpp"

#include <cstring>

namespace mod {

namespace {

std::array<StepMotor, StepMotor::kMaxCount> s_step_pool{};
std::size_t s_step_pool_used = 0;

} // namespace

std::array<StepMotor *, StepMotor::kMaxCount> StepMotor::s_instances_{};
std::size_t StepMotor::s_count_ = 0;

bool StepMotor::init(const Config &config)
{
    if (initialized_ || config.can_init_config.can_handle == nullptr || s_count_ >= kMaxCount)
    {
        return false;
    }

    can_handle_         = config.can_init_config.can_handle;
    address_            = static_cast<uint8_t>(config.can_init_config.tx_id);
    motor_reverse_flag_ = config.motor_reverse_flag;
    stop_flag_          = MotorWorkingState::Stop;

    enable_pending_ = false;
    stop_pending_   = false;
    motion_pending_ = false;

    target_cmd_.fill(0U);
    target_len_ = 0U;

    send_cmd_.fill(0U);
    send_len_     = 0U;
    send_offset_  = 0U;
    packet_index_ = 0U;

    last_tx_ms_ = HAL_GetTick() - kCmdIntervalMs;

    /* 若对应 CAN 外设尚未启动（例如未注册其他 CAN 模块），主动启动 CAN */
    if (HAL_CAN_GetState(can_handle_) == HAL_CAN_STATE_READY)
    {
        HAL_CAN_Start(can_handle_);
    }

    s_instances_[s_count_++] = this;
    initialized_             = true;
    return true;
}

StepMotor *StepMotor::registerInstance(const Config &config)
{
    if (s_step_pool_used >= kMaxCount)
    {
        return nullptr;
    }

    StepMotor *instance = &s_step_pool[s_step_pool_used];
    if (!instance->init(config))
    {
        return nullptr;
    }

    ++s_step_pool_used;
    return instance;
}

void StepMotor::setTarget(const uint8_t *command, uint8_t length, bool repeat)
{
    if (!repeat && target_len_ == length &&
        std::memcmp(target_cmd_.data(), command, length) == 0)
    {
        return;
    }

    std::memcpy(target_cmd_.data(), command, length);
    target_len_     = length;
    motion_pending_ = true;
}

void StepMotor::enable()
{
    stop_flag_      = MotorWorkingState::Enabled;
    enable_pending_ = true;
}

void StepMotor::stop()
{
    if (stop_flag_ != MotorWorkingState::Stop)
    {
        stop_pending_ = true;
    }

    stop_flag_      = MotorWorkingState::Stop;
    enable_pending_ = false;
    motion_pending_ = false;
    target_len_     = 0U;
}

void StepMotor::setSpeed(uint8_t direction, uint16_t speed, uint8_t acceleration)
{
    if (speed > kMaxSpeedRpm)
    {
        speed = kMaxSpeedRpm;
    }

    const uint8_t dir = static_cast<uint8_t>(
        (direction != 0U) ^ (motor_reverse_flag_ == MotorDirection::Reverse));

    /*
     * 厂商命令：
     * 地址 F6 方向 速度高 速度低 加速度 同步 6B
     * CAN 发送时，地址放入扩展帧 ID。
     */
    const std::array<uint8_t, 7> command{
        0xF6U,
        dir,
        static_cast<uint8_t>(speed >> 8),
        static_cast<uint8_t>(speed & 0xFFU),
        acceleration,
        0x00U,
        0x6BU,
    };

    setTarget(command.data(), static_cast<uint8_t>(command.size()), false);
}

void StepMotor::setPosition(uint8_t direction,
                            uint16_t speed,
                            uint8_t acceleration,
                            uint32_t pulses,
                            uint8_t absolute)
{
    if (speed > kMaxSpeedRpm)
    {
        speed = kMaxSpeedRpm;
    }

    const uint8_t dir = static_cast<uint8_t>(
        (direction != 0U) ^ (motor_reverse_flag_ == MotorDirection::Reverse));

    const std::array<uint8_t, 12> command{
        0xFDU,
        dir,
        static_cast<uint8_t>(speed >> 8),
        static_cast<uint8_t>(speed & 0xFFU),
        acceleration,
        static_cast<uint8_t>(pulses >> 24),
        static_cast<uint8_t>(pulses >> 16),
        static_cast<uint8_t>(pulses >> 8),
        static_cast<uint8_t>(pulses & 0xFFU),
        static_cast<uint8_t>(absolute != 0U ? 1U : 0U),
        0x00U,
        0x6BU,
    };

    setTarget(command.data(), static_cast<uint8_t>(command.size()), absolute == 0U);
}

void StepMotor::loadCommand(uint32_t now)
{
    if (send_len_ != 0U)
    {
        return;
    }

    if (!stop_pending_ && (now - last_tx_ms_) < kCmdIntervalMs)
    {
        return;
    }

    /* 优先级：停止 > 使能 > 运动 */
    if (stop_pending_)
    {
        static constexpr std::array<uint8_t, 4> kStopCmd{0xFEU, 0x98U, 0x00U, 0x6BU};
        std::memcpy(send_cmd_.data(), kStopCmd.data(), kStopCmd.size());
        send_len_     = static_cast<uint8_t>(kStopCmd.size());
        stop_pending_ = false;
    }
    else if (enable_pending_)
    {
        static constexpr std::array<uint8_t, 5> kEnableCmd{0xF3U, 0xABU, 0x01U, 0x00U, 0x6BU};
        std::memcpy(send_cmd_.data(), kEnableCmd.data(), kEnableCmd.size());
        send_len_       = static_cast<uint8_t>(kEnableCmd.size());
        enable_pending_ = false;
    }
    else if (stop_flag_ == MotorWorkingState::Enabled && motion_pending_)
    {
        std::memcpy(send_cmd_.data(), target_cmd_.data(), target_len_);
        send_len_       = target_len_;
        motion_pending_ = false;
    }

    if (send_len_ != 0U)
    {
        /* 第 0 字节为功能码，参数从第 1 字节开始 */
        send_offset_  = 1U;
        packet_index_ = 0U;
    }
}

void StepMotor::sendPacket()
{
    if (can_handle_ == nullptr || HAL_CAN_GetState(can_handle_) != HAL_CAN_STATE_LISTENING)
    {
        return;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(can_handle_) == 0U)
    {
        return;
    }

    CAN_TxHeaderTypeDef header{};
    std::array<uint8_t, 8> data{};
    uint32_t mailbox = 0;

    uint8_t size = static_cast<uint8_t>(send_len_ - send_offset_);
    if (size > 7U)
    {
        size = 7U;
    }

    header.IDE                = CAN_ID_EXT;
    header.RTR                = CAN_RTR_DATA;
    header.ExtId              = (static_cast<uint32_t>(address_) << 8) | packet_index_;
    header.DLC                = static_cast<uint32_t>(size) + 1U;
    header.TransmitGlobalTime = DISABLE;

    data[0] = send_cmd_[0];
    std::memcpy(data.data() + 1, send_cmd_.data() + send_offset_, size);

    if (HAL_CAN_AddTxMessage(can_handle_, &header, data.data(), &mailbox) != HAL_OK)
    {
        return;
    }

    send_offset_ = static_cast<uint8_t>(send_offset_ + size);
    ++packet_index_;

    if (send_offset_ >= send_len_)
    {
        send_len_   = 0U;
        last_tx_ms_ = HAL_GetTick();
    }
}

void StepMotor::applySpeedCmd(const volatile SpeedCmd &cmd)
{
    if (cmd.enable != 0U)
    {
        if (stop_flag_ != MotorWorkingState::Enabled)
        {
            enable();
        }
        setSpeed(cmd.direction != 0U ? 1U : 0U, cmd.speed_rpm, cmd.acceleration);
    }
    else
    {
        if (stop_flag_ != MotorWorkingState::Stop)
        {
            stop();
        }
    }
}

void StepMotor::applySpeedCmd(const volatile SpeedCmd *cmd)
{
    if (cmd != nullptr)
    {
        applySpeedCmd(*cmd);
    }
}

void StepMotor::control()
{
    const uint32_t now = HAL_GetTick();

    /* 上电等待步进电机驱动板完成自检后再下发 CAN 命令 */
    if (now < kBootDelayMs)
    {
        return;
    }

    for (std::size_t i = 0; i < s_count_; ++i)
    {
        StepMotor *motor = s_instances_[i];
        if (motor == nullptr)
        {
            continue;
        }

        motor->loadCommand(now);
        if (motor->send_len_ != 0U)
        {
            motor->sendPacket();
        }
    }
}

} // namespace mod
