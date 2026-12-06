/**
 * @file servo_motor.cpp
 * @brief 舵机驱动实现（支持串口总线舵机与 PWM 舵机两种接口）
 *
 * 封装静态对象池注册、角度下发（总线协议 DMA 发送 / PWM 占空比设置）、
 * 总线舵机角度回读请求、卸载指令以及串口反馈帧解码回调。
 */

#include "servo_motor.hpp"
#include "bsp_log.h"

namespace mod {

namespace {

std::array<ServoMotor, ServoMotor::kMaxCount> s_servo_pool{};
std::size_t s_servo_pool_used = 0;

} // namespace

std::array<ServoMotor *, ServoMotor::kMaxCount> ServoMotor::s_instances_{};
std::size_t ServoMotor::s_count_ = 0;

/**
 * @brief 初始化舵机实例，根据舵机类型配置 USART 总线或定时器 PWM 外设
 */
bool ServoMotor::init(const Config &config)
{
    if (initialized_ || s_count_ >= kMaxCount)
    {
        return false;
    }

    servo_type_ = config.servo_type;
    servo_id_   = config.servo_id;
    angle_      = 0.0f;
    recv_angle_ = 0U;

    switch (servo_type_)
    {
    case ServoType::Bus:
    {
        bsp::UsartDevice::Config usart_cfg{};
        usart_cfg.recv_buff_size  = kMaxBuff;
        usart_cfg.usart_handle    = config.usart_handle;
        usart_cfg.device_callback = &ServoMotor::decodeCallback;
        usart_cfg.owner           = this;
        if (!usart_.init(usart_cfg))
        {
            return false;
        }
        break;
    }
    case ServoType::Pwm:
        if (config.pwm_init_config.htim == nullptr)
        {
            return false;
        }
        pwm_.init(config.pwm_init_config);
        break;
    default:
        bsp::log::error("Servo type error");
        return false;
    }

    s_instances_[s_count_++] = this;
    initialized_             = true;
    return true;
}

/**
 * @brief 从静态对象池分配并注册一个舵机实例
 */
ServoMotor *ServoMotor::registerInstance(const Config &config)
{
    if (s_servo_pool_used >= kMaxCount)
    {
        return nullptr;
    }

    ServoMotor *instance = &s_servo_pool[s_servo_pool_used];
    if (!instance->init(config))
    {
        return nullptr;
    }

    ++s_servo_pool_used;
    return instance;
}

/**
 * @brief 设置舵机目标角度（总线舵机填充小端 16 位角度并通过 DMA 发送；PWM 舵机更新占空比）
 */
void ServoMotor::setAngle(float angle)
{
    if (!initialized_)
    {
        return;
    }

    switch (servo_type_)
    {
    case ServoType::Bus:
    {
        angle_ = angle;
        const auto raw        = static_cast<uint16_t>(angle);
        // 写入角度指令帧字节 [8..9]（小端序）
        angle_write_frame_[8] = static_cast<uint8_t>(raw & 0xFFU);
        angle_write_frame_[9] = static_cast<uint8_t>((raw >> 8) & 0xFFU);
        usart_.send(angle_write_frame_.data(),
                    static_cast<uint16_t>(angle_write_frame_.size()),
                    bsp::UsartDevice::TransferMode::Dma);
        break;
    }
    case ServoType::Pwm:
        angle_ = angle;
        pwm_.setDutyRatio(angle);
        break;
    default:
        break;
    }
}

/**
 * @brief 向串口总线舵机发送当前位置读取请求帧
 */
void ServoMotor::requestAngleRead()
{
    if (!initialized_ || servo_type_ != ServoType::Bus)
    {
        return;
    }
    usart_.send(kAngleReadFrame.data(),
                static_cast<uint16_t>(kAngleReadFrame.size()),
                bsp::UsartDevice::TransferMode::Dma);
}

/**
 * @brief 向串口总线舵机发送卸载（失能）指令帧
 */
void ServoMotor::unload()
{
    if (!initialized_ || servo_type_ != ServoType::Bus)
    {
        return;
    }
    usart_.send(kUnloadFrame.data(),
                static_cast<uint16_t>(kUnloadFrame.size()),
                bsp::UsartDevice::TransferMode::Dma);
}

/**
 * @brief USART 接收回调：校验帧头与位置回读命令字后解析小端 16 位当前角度
 */
void ServoMotor::decodeCallback(bsp::UsartDevice *device)
{
    if (device == nullptr)
    {
        return;
    }

    auto *self = static_cast<ServoMotor *>(device->owner());
    if (self == nullptr || self->servo_type_ != ServoType::Bus)
    {
        return;
    }

    const uint8_t *buf = device->rxBuff();
    if (buf == nullptr)
    {
        return;
    }

    if (buf[0] == kFrameFirst && buf[1] == kFrameSecond && buf[3] == kPosReadCmd)
    {
        self->recv_angle_ = static_cast<uint16_t>(
            (static_cast<uint16_t>(buf[7]) << 8) | static_cast<uint16_t>(buf[6]));
    }
}

} // namespace mod
