#pragma once

#include "gpio.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace bsp
{

class GpioPin
{
public:
    static constexpr std::size_t kMaxDevices = 10;

    enum class ExtiMode : uint8_t
    {
        Rising = 0,
        Falling,
        RisingFalling,
        None,
    };

    using Callback = void (*)(GpioPin *);

    struct Config
    {
        GPIO_TypeDef *port = nullptr;
        uint16_t pin = 0;
        GPIO_PinState pin_state = GPIO_PIN_RESET;
        ExtiMode exti_mode = ExtiMode::None;
        Callback callback = nullptr;
        void *owner = nullptr;
    };

    GpioPin() = default;
    ~GpioPin() = default;

    GpioPin(const GpioPin &) = delete;
    GpioPin &operator=(const GpioPin &) = delete;
    GpioPin(GpioPin &&) = delete;
    GpioPin &operator=(GpioPin &&) = delete;

    void init(const Config &config);

    void set() const;
    void reset() const;
    void toggle() const;
    GPIO_PinState read() const;

    void *owner() const { return owner_; }
    GPIO_TypeDef *port() const { return port_; }
    uint16_t pin() const { return pin_; }
    ExtiMode extiMode() const { return exti_mode_; }
    GPIO_PinState pinState() const { return pin_state_; }

    static void handleExtiCallback(uint16_t gpio_pin);

private:
    GPIO_TypeDef *port_ = nullptr;
    GPIO_PinState pin_state_ = GPIO_PIN_RESET;
    ExtiMode exti_mode_ = ExtiMode::None;
    uint16_t pin_ = 0;
    Callback callback_ = nullptr;
    void *owner_ = nullptr;

    static std::array<GpioPin *, kMaxDevices> instances_;
    static std::size_t count_;
};

} // namespace bsp
