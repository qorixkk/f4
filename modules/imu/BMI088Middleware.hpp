#pragma once

#include "main.h"

#include <cstdint>

namespace mod {

/**
 * @brief Low-level SPI bus transport for BMI088 accelerometer and gyroscope.
 */
class Bmi088Bus {
public:
    struct Config {
        SPI_HandleTypeDef *spi_handle = nullptr;
        GPIO_TypeDef *accel_cs_port = CS1_ACCEL_GPIO_Port;
        uint16_t accel_cs_pin = CS1_ACCEL_Pin;
        GPIO_TypeDef *gyro_cs_port = CS1_GYRO_GPIO_Port;
        uint16_t gyro_cs_pin = CS1_GYRO_Pin;
    };

    Bmi088Bus() = default;

    void init(const Config &config) noexcept;
    void init(SPI_HandleTypeDef *spi_handle) noexcept;

    void accelCsLow() const noexcept;
    void accelCsHigh() const noexcept;
    void gyroCsLow() const noexcept;
    void gyroCsHigh() const noexcept;

    uint8_t readWriteByte(uint8_t tx_data) const noexcept;

    void accelWriteReg(uint8_t reg, uint8_t data) const noexcept;
    uint8_t accelReadReg(uint8_t reg) const noexcept;
    void accelReadMultiReg(uint8_t reg, uint8_t *buf, uint8_t len) const noexcept;

    void gyroWriteReg(uint8_t reg, uint8_t data) const noexcept;
    uint8_t gyroReadReg(uint8_t reg) const noexcept;
    void gyroReadMultiReg(uint8_t reg, uint8_t *buf, uint8_t len) const noexcept;

    SPI_HandleTypeDef *spiHandle() const noexcept { return spi_handle_; }

private:
    void writeSingleReg(uint8_t reg, uint8_t data) const noexcept;
    uint8_t readSingleReg(uint8_t reg) const noexcept;
    void readMultiReg(uint8_t reg, uint8_t *buf, uint8_t len) const noexcept;

    SPI_HandleTypeDef *spi_handle_ = nullptr;
    GPIO_TypeDef *accel_cs_port_ = CS1_ACCEL_GPIO_Port;
    uint16_t accel_cs_pin_ = CS1_ACCEL_Pin;
    GPIO_TypeDef *gyro_cs_port_ = CS1_GYRO_GPIO_Port;
    uint16_t gyro_cs_pin_ = CS1_GYRO_Pin;
};

} // namespace mod
