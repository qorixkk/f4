#include "servo_motor.hpp"
#include "bsp_log.h"

namespace mod {

namespace {

std::array<ServoMotor, ServoMotor::kMaxCount> s_servo_pool{};
std::size_t s_servo_pool_used = 0;

} // namespace

std::array<ServoMotor *, ServoMotor::kMaxCount> ServoMotor::s_instances_{};
std::size_t ServoMotor::s_count_ = 0;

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
