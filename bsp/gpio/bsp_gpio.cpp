#include "bsp_gpio.hpp"

namespace bsp
{

std::array<GpioPin *, GpioPin::kMaxDevices> GpioPin::instances_{};
std::size_t GpioPin::count_ = 0;

void GpioPin::init(const Config &config)
{
    port_ = config.port;
    pin_ = config.pin;
    pin_state_ = config.pin_state;
    exti_mode_ = config.exti_mode;
    callback_ = config.callback;
    owner_ = config.owner;

    for (std::size_t i = 0; i < count_; ++i)
    {
        if (instances_[i] == this)
        {
            return;
        }
    }

    if (count_ >= kMaxDevices)
    {
        while (true)
        {
        }
    }
    instances_[count_++] = this;
}

void GpioPin::set() const
{
    HAL_GPIO_WritePin(port_, pin_, GPIO_PIN_SET);
}

void GpioPin::reset() const
{
    HAL_GPIO_WritePin(port_, pin_, GPIO_PIN_RESET);
}

void GpioPin::toggle() const
{
    HAL_GPIO_TogglePin(port_, pin_);
}

GPIO_PinState GpioPin::read() const
{
    return HAL_GPIO_ReadPin(port_, pin_);
}

void GpioPin::handleExtiCallback(uint16_t gpio_pin)
{
    for (std::size_t i = 0; i < count_; ++i)
    {
        GpioPin *gpio = instances_[i];
        if (gpio != nullptr && gpio->pin_ == gpio_pin && gpio->callback_ != nullptr)
        {
            gpio->callback_(gpio);
            return;
        }
    }
}

} // namespace bsp

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::GpioPin::handleExtiCallback(GPIO_Pin);
}
