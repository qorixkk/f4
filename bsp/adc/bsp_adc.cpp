#include "bsp_adc.hpp"

namespace bsp {

HAL_StatusTypeDef Adc::start() noexcept {
    if (hadc_ == nullptr) {
        return HAL_ERROR;
    }
    return HAL_ADC_Start(hadc_);
}

HAL_StatusTypeDef Adc::stop() noexcept {
    if (hadc_ == nullptr) {
        return HAL_ERROR;
    }
    return HAL_ADC_Stop(hadc_);
}

HAL_StatusTypeDef Adc::pollForConversion(uint32_t timeout_ms) noexcept {
    if (hadc_ == nullptr) {
        return HAL_ERROR;
    }
    return HAL_ADC_PollForConversion(hadc_, timeout_ms);
}

uint32_t Adc::getRawValue() const noexcept {
    if (hadc_ == nullptr) {
        return 0u;
    }
    return HAL_ADC_GetValue(hadc_);
}

uint32_t Adc::readRaw(uint32_t timeout_ms) noexcept {
    if (start() != HAL_OK) {
        return 0u;
    }
    uint32_t value = 0u;
    if (pollForConversion(timeout_ms) == HAL_OK) {
        value = getRawValue();
    }
    stop();
    return value;
}

float Adc::readVoltage(float vref, uint32_t timeout_ms) noexcept {
    const uint32_t raw = readRaw(timeout_ms);
    return static_cast<float>(raw) * vref / static_cast<float>(kMaxRaw12Bit);
}

} // namespace bsp
