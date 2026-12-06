/**
 * @file bsp_adc.cpp
 * @brief BSP 层 ADC 驱动封装实现，提供轮询式原始采样与电压换算接口。
 */

#include "bsp_adc.hpp"

namespace bsp {

/**
 * @brief 启动 ADC 转换。
 * @return HAL 状态码；句柄为空时返回 HAL_ERROR。
 */
HAL_StatusTypeDef Adc::start() noexcept {
    if (hadc_ == nullptr) {
        return HAL_ERROR;
    }
    return HAL_ADC_Start(hadc_);
}

/**
 * @brief 停止 ADC 转换。
 * @return HAL 状态码；句柄为空时返回 HAL_ERROR。
 */
HAL_StatusTypeDef Adc::stop() noexcept {
    if (hadc_ == nullptr) {
        return HAL_ERROR;
    }
    return HAL_ADC_Stop(hadc_);
}

/**
 * @brief 阻塞轮询等待当前 ADC 转换完成。
 * @param timeout_ms 超时时间（毫秒）。
 * @return HAL 状态码；句柄为空时返回 HAL_ERROR。
 */
HAL_StatusTypeDef Adc::pollForConversion(uint32_t timeout_ms) noexcept {
    if (hadc_ == nullptr) {
        return HAL_ERROR;
    }
    return HAL_ADC_PollForConversion(hadc_, timeout_ms);
}

/**
 * @brief 读取最近一次转换结果的原始 ADC 码值。
 * @return 原始 ADC 转换值；句柄为空时返回 0。
 */
uint32_t Adc::getRawValue() const noexcept {
    if (hadc_ == nullptr) {
        return 0u;
    }
    return HAL_ADC_GetValue(hadc_);
}

/**
 * @brief 执行一次完整的单次轮询采样（启动 -> 等待转换 -> 读取 -> 停止）。
 * @param timeout_ms 转换等待超时时间（毫秒）。
 * @return 采样得到的原始码值；启动或转换失败时返回 0。
 */
uint32_t Adc::readRaw(uint32_t timeout_ms) noexcept {
    if (start() != HAL_OK) {
        return 0u;
    }
    uint32_t value = 0u;
    if (pollForConversion(timeout_ms) == HAL_OK) {
        value = getRawValue();
    }
    // 无论转换是否超时，均关闭 ADC 以保持外设状态一致
    stop();
    return value;
}

/**
 * @brief 执行一次采样并将 12 位原始码值换算为模拟电压。
 * @param vref ADC 参考电压（单位：V）。
 * @param timeout_ms 转换等待超时时间（毫秒）。
 * @return 换算后的电压值（单位：V）。
 */
float Adc::readVoltage(float vref, uint32_t timeout_ms) noexcept {
    const uint32_t raw = readRaw(timeout_ms);
    // 按 12 位满量程 (kMaxRaw12Bit = 4095) 线性换算为实际电压
    return static_cast<float>(raw) * vref / static_cast<float>(kMaxRaw12Bit);
}

} // namespace bsp
