/**
 * @file bsp_gpio.cpp
 * @brief BSP 层 GPIO 驱动实现，提供引脚电平读写、翻转以及外部中断（EXTI）回调分发。
 */

#include "bsp_gpio.hpp"

namespace bsp
{

/// 已注册的 GPIO 实例指针表（用于 EXTI 中断按引脚号匹配回调）
std::array<GpioPin *, GpioPin::kMaxDevices> GpioPin::instances_{};
/// 当前已注册的 GPIO 实例数量
std::size_t GpioPin::count_ = 0;

/**
 * @brief 初始化 GPIO 引脚实例并将其注册到全局中断分发表。
 * @param config GPIO 配置参数（端口、引脚号、初始电平、EXTI 模式与回调等）。
 */
void GpioPin::init(const Config &config)
{
    port_ = config.port;
    pin_ = config.pin;
    pin_state_ = config.pin_state;
    exti_mode_ = config.exti_mode;
    callback_ = config.callback;
    owner_ = config.owner;

    // 避免同一实例重复注册占用槽位
    for (std::size_t i = 0; i < count_; ++i)
    {
        if (instances_[i] == this)
        {
            return;
        }
    }

    // 超出最大支持设备数时停机，便于调试阶段暴露配置问题
    if (count_ >= kMaxDevices)
    {
        while (true)
        {
        }
    }
    instances_[count_++] = this;
}

/**
 * @brief 将引脚输出置为高电平（GPIO_PIN_SET）。
 */
void GpioPin::set() const
{
    HAL_GPIO_WritePin(port_, pin_, GPIO_PIN_SET);
}

/**
 * @brief 将引脚输出拉低为低电平（GPIO_PIN_RESET）。
 */
void GpioPin::reset() const
{
    HAL_GPIO_WritePin(port_, pin_, GPIO_PIN_RESET);
}

/**
 * @brief 翻转引脚当前输出电平。
 */
void GpioPin::toggle() const
{
    HAL_GPIO_TogglePin(port_, pin_);
}

/**
 * @brief 读取引脚当前输入电平状态。
 * @return GPIO_PIN_SET 或 GPIO_PIN_RESET。
 */
GPIO_PinState GpioPin::read() const
{
    return HAL_GPIO_ReadPin(port_, pin_);
}

/**
 * @brief 根据触发中断的引脚掩码查找并调用对应实例的 EXTI 回调函数。
 * @param gpio_pin 触发外部中断的 GPIO 引脚掩码（GPIO_PIN_x）。
 */
void GpioPin::handleExtiCallback(uint16_t gpio_pin)
{
    // STM32 EXTI 线按引脚编号 0~15 复用，此处通过引脚号匹配已注册实例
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

/**
 * @brief HAL 库 GPIO 外部中断（EXTI）回调函数。
 * @param GPIO_Pin 触发外部中断的引脚掩码。
 */
extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::GpioPin::handleExtiCallback(GPIO_Pin);
}
