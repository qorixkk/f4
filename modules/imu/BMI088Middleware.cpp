#include "BMI088Middleware.hpp"

namespace mod {

namespace {

constexpr uint8_t kSpiReadMask = 0x80U;
constexpr uint8_t kSpiDummyByte = 0x55U;
constexpr uint32_t kSpiTimeoutMs = 1000U;

} // namespace

void Bmi088Bus::init(const Config &config) noexcept
{
    spi_handle_ = config.spi_handle;
    accel_cs_port_ = config.accel_cs_port;
    accel_cs_pin_ = config.accel_cs_pin;
    gyro_cs_port_ = config.gyro_cs_port;
    gyro_cs_pin_ = config.gyro_cs_pin;
}

void Bmi088Bus::init(SPI_HandleTypeDef *spi_handle) noexcept
{
    Config cfg{};
    cfg.spi_handle = spi_handle;
    init(cfg);
}

void Bmi088Bus::accelCsLow() const noexcept
{
    HAL_GPIO_WritePin(accel_cs_port_, accel_cs_pin_, GPIO_PIN_RESET);
}

void Bmi088Bus::accelCsHigh() const noexcept
{
    HAL_GPIO_WritePin(accel_cs_port_, accel_cs_pin_, GPIO_PIN_SET);
}

void Bmi088Bus::gyroCsLow() const noexcept
{
    HAL_GPIO_WritePin(gyro_cs_port_, gyro_cs_pin_, GPIO_PIN_RESET);
}

void Bmi088Bus::gyroCsHigh() const noexcept
{
    HAL_GPIO_WritePin(gyro_cs_port_, gyro_cs_pin_, GPIO_PIN_SET);
}

uint8_t Bmi088Bus::readWriteByte(uint8_t tx_data) const noexcept
{
    uint8_t rx_data = 0;
    HAL_SPI_TransmitReceive(spi_handle_, &tx_data, &rx_data, 1, kSpiTimeoutMs);
    return rx_data;
}

void Bmi088Bus::writeSingleReg(uint8_t reg, uint8_t data) const noexcept
{
    readWriteByte(reg);
    readWriteByte(data);
}

uint8_t Bmi088Bus::readSingleReg(uint8_t reg) const noexcept
{
    readWriteByte(static_cast<uint8_t>(reg | kSpiReadMask));
    return readWriteByte(kSpiDummyByte);
}

void Bmi088Bus::readMultiReg(uint8_t reg, uint8_t *buf, uint8_t len) const noexcept
{
    readWriteByte(static_cast<uint8_t>(reg | kSpiReadMask));
    while (len != 0U)
    {
        *buf = readWriteByte(kSpiDummyByte);
        ++buf;
        --len;
    }
}

void Bmi088Bus::accelWriteReg(uint8_t reg, uint8_t data) const noexcept
{
    accelCsLow();
    writeSingleReg(reg, data);
    accelCsHigh();
}

uint8_t Bmi088Bus::accelReadReg(uint8_t reg) const noexcept
{
    // BMI088 accelerometer SPI reads require a dummy byte after the register address.
    accelCsLow();
    readWriteByte(static_cast<uint8_t>(reg | kSpiReadMask));
    readWriteByte(kSpiDummyByte);
    const uint8_t data = readWriteByte(kSpiDummyByte);
    accelCsHigh();
    return data;
}

void Bmi088Bus::accelReadMultiReg(uint8_t reg, uint8_t *buf, uint8_t len) const noexcept
{
    // Extra byte before readMultiReg serves as the mandatory accelerometer SPI dummy byte.
    accelCsLow();
    readWriteByte(static_cast<uint8_t>(reg | kSpiReadMask));
    readMultiReg(reg, buf, len);
    accelCsHigh();
}

void Bmi088Bus::gyroWriteReg(uint8_t reg, uint8_t data) const noexcept
{
    gyroCsLow();
    writeSingleReg(reg, data);
    gyroCsHigh();
}

uint8_t Bmi088Bus::gyroReadReg(uint8_t reg) const noexcept
{
    gyroCsLow();
    const uint8_t data = readSingleReg(reg);
    gyroCsHigh();
    return data;
}

void Bmi088Bus::gyroReadMultiReg(uint8_t reg, uint8_t *buf, uint8_t len) const noexcept
{
    gyroCsLow();
    readMultiReg(reg, buf, len);
    gyroCsHigh();
}

} // namespace mod
