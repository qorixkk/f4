#pragma once

#include <cstdint>

extern "C" {
#include "adc.h"
#include "main.h"
}

namespace bsp {

/**
 * @brief Lightweight STM32 HAL ADC wrapper.
 */
class Adc {
public:
    static constexpr uint32_t kDefaultTimeoutMs = 10u;
    static constexpr uint32_t kMaxRaw12Bit = 4095u;

    explicit Adc(ADC_HandleTypeDef *hadc) noexcept : hadc_(hadc) {}

    HAL_StatusTypeDef start() noexcept;
    HAL_StatusTypeDef stop() noexcept;
    HAL_StatusTypeDef pollForConversion(uint32_t timeout_ms = kDefaultTimeoutMs) noexcept;
    uint32_t getRawValue() const noexcept;
    uint32_t readRaw(uint32_t timeout_ms = kDefaultTimeoutMs) noexcept;
    float readVoltage(float vref = 3.3f, uint32_t timeout_ms = kDefaultTimeoutMs) noexcept;

    ADC_HandleTypeDef *handle() const noexcept { return hadc_; }

private:
    ADC_HandleTypeDef *hadc_ = nullptr;
};

} // namespace bsp
