/**
 * @file step_motor.cpp
 * @brief 张大头 Emm_V5 闭环步进电机 CAN 扩展帧驱动与非阻塞分包调度实现
 *
 * 负责步进电机的使能、急停、速度模式（0xF6）与位置模式（0xFD）指令组帧，
 * 并通过优先级队列（停止 > 使能 > 运动）、指令间隔限流与 CAN 扩展帧多包拆分
 * （ExtId = (address << 8) | packet_index）实现无阻塞总线调度。
 */

#include "step_motor.hpp"

#include <cstring>

namespace mod {

namespace {

std::array<StepMotor, StepMotor::kMaxCount> s_step_pool{};
std::size_t s_step_pool_used = 0;

} // namespace

std::array<StepMotor *, StepMotor::kMaxCount> StepMotor::s_instances_{};
std::size_t StepMotor::s_count_ = 0;

/**
 * @brief 初始化步进电机实例并确保对应 CAN 外设已启动
 */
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

/**
 * @brief 从静态对象池分配并注册一个步进电机实例
 */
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

/**
 * @brief 缓存待发送的运动指令；若 repeat 为 false 且与上次指令完全一致则去重忽略
 */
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

/**
 * @brief 标记使能电机，待调度器下发 Emm_V5 使能命令（0xF3）
 */
void StepMotor::enable()
{
    stop_flag_      = MotorWorkingState::Enabled;
    enable_pending_ = true;
}

/**
 * @brief 立即停止电机：置位最高优先级的急停标志（0xFE）并清除待发运动指令
 */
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

/**
 * @brief 构造 Emm_V5 速度模式命令（0xF6）并提交至待发缓冲
 * @param direction    运动方向（0/1，将与 motor_reverse_flag_ 异或处理）
 * @param speed        目标转速（RPM，上限限幅至 kMaxSpeedRpm）
 * @param acceleration 加速度档位
 */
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

/**
 * @brief 构造 Emm_V5 位置模式命令（0xFD）并提交至待发缓冲
 * @param direction    运动方向（0/1）
 * @param speed        最高转速（RPM）
 * @param acceleration 加速度档位
 * @param pulses       目标脉冲数（大端 32 位）
 * @param absolute     0 表示相对位置（允许重复触发），非 0 表示绝对位置
 */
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

/**
 * @brief 按优先级与发送节拍从挂起标志中装载下一条待发送的完整 Emm_V5 命令
 * @param now 当前 HAL 毫秒时间戳
 */
void StepMotor::loadCommand(uint32_t now)
{
    // 若上一条多包指令尚未发完，则继续发送剩余分包
    if (send_len_ != 0U)
    {
        return;
    }

    // 非急停指令受最小发送间隔 kCmdIntervalMs 节流保护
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

/**
 * @brief 发送当前命令的一个 CAN 扩展帧分包（首字节恒为功能码，后跟最多 7 字节参数）
 */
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

    // 每帧首字节携带功能码 send_cmd_[0]，剩余最多 7 字节承载参数切片
    uint8_t size = static_cast<uint8_t>(send_len_ - send_offset_);
    if (size > 7U)
    {
        size = 7U;
    }

    // Emm_V5 CAN 扩展帧格式：ExtId 高位为驱动板地址，低 8 位为分包序号（0, 1, ...）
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

    // 全部分包入队完毕，复位发送状态并记录时间戳
    if (send_offset_ >= send_len_)
    {
        send_len_   = 0U;
        last_tx_ms_ = HAL_GetTick();
    }
}

/**
 * @brief 应用外部调试/任务传入的速度控制结构体，自动处理使能与停机状态切换
 */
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

/**
 * @brief 指针重载版本：非空时应用速度控制结构体
 */
void StepMotor::applySpeedCmd(const volatile SpeedCmd *cmd)
{
    if (cmd != nullptr)
    {
        applySpeedCmd(*cmd);
    }
}

/**
 * @brief 步进电机周期调度入口：等待驱动板上电自检完成后，逐个装载并发送 CAN 分包
 */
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
