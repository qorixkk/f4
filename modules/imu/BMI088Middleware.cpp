/**
 * @file BMI088Middleware.cpp
 * @brief BMI088 IMU 底层 SPI 总线与片选（CS）中间件实现
 */
#include "BMI088Middleware.hpp"

namespace mod {

namespace {

constexpr uint8_t kSpiReadMask = 0x80U;   ///< SPI 读操作地址最高位置 1 掩码
constexpr uint8_t kSpiDummyByte = 0x55U;  ///< SPI 读时序占位哑字节
constexpr uint32_t kSpiTimeoutMs = 1000U; ///< HAL SPI 单字节传输超时（ms）

} // namespace

/**
 * @brief 使用完整总线配置初始化 SPI 句柄及加速度计/陀螺仪片选引脚
 */
void Bmi088Bus::init(const Config &config) noexcept
{
    spi_handle_ = config.spi_handle;
    accel_cs_port_ = config.accel_cs_port;
    accel_cs_pin_ = config.accel_cs_pin;
    gyro_cs_port_ = config.gyro_cs_port;
    gyro_cs_pin_ = config.gyro_cs_pin;
}

/**
 * @brief 使用默认片选引脚配置仅通过 SPI 句柄初始化总线
 */
void Bmi088Bus::init(SPI_HandleTypeDef *spi_handle) noexcept
{
    Config cfg{};
    cfg.spi_handle = spi_handle;
    init(cfg);
}

/**
 * @brief 拉低加速度计片选（选中芯片）
 */
void Bmi088Bus::accelCsLow() const noexcept
{
    HAL_GPIO_WritePin(accel_cs_port_, accel_cs_pin_, GPIO_PIN_RESET);
}

/**
 * @brief 拉高加速度计片选（释放总线）
 */
void Bmi088Bus::accelCsHigh() const noexcept
{
    HAL_GPIO_WritePin(accel_cs_port_, accel_cs_pin_, GPIO_PIN_SET);
}

/**
 * @brief 拉低陀螺仪片选（选中芯片）
 */
void Bmi088Bus::gyroCsLow() const noexcept
{
    HAL_GPIO_WritePin(gyro_cs_port_, gyro_cs_pin_, GPIO_PIN_RESET);
}

/**
 * @brief 拉高陀螺仪片选（释放总线）
 */
void Bmi088Bus::gyroCsHigh() const noexcept
{
    HAL_GPIO_WritePin(gyro_cs_port_, gyro_cs_pin_, GPIO_PIN_SET);
}

/**
 * @brief 通过 SPI 全双工收发单个字节
 */
uint8_t Bmi088Bus::readWriteByte(uint8_t tx_data) const noexcept
{
    uint8_t rx_data = 0;
    HAL_SPI_TransmitReceive(spi_handle_, &tx_data, &rx_data, 1, kSpiTimeoutMs);
    return rx_data;
}

/**
 * @brief 向当前选中的子芯片写入单个寄存器（不含片选控制）
 */
void Bmi088Bus::writeSingleReg(uint8_t reg, uint8_t data) const noexcept
{
    readWriteByte(reg);
    readWriteByte(data);
}

/**
 * @brief 从当前选中的子芯片读取单个寄存器（适用于无额外哑字节的陀螺仪）
 */
uint8_t Bmi088Bus::readSingleReg(uint8_t reg) const noexcept
{
    readWriteByte(static_cast<uint8_t>(reg | kSpiReadMask));
    return readWriteByte(kSpiDummyByte);
}

/**
 * @brief 从当前选中的子芯片连续读取多个寄存器
 */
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

/**
 * @brief 写加速度计单个寄存器
 */
void Bmi088Bus::accelWriteReg(uint8_t reg, uint8_t data) const noexcept
{
    accelCsLow();
    writeSingleReg(reg, data);
    accelCsHigh();
}

/**
 * @brief 读加速度计单个寄存器（遵循 BMI088 协议丢弃首字节 dummy）
 */
uint8_t Bmi088Bus::accelReadReg(uint8_t reg) const noexcept
{
    // BMI088 加速度计在 SPI 读地址之后强制返回 1 字节无效哑数据，随后才是真实寄存器值
    accelCsLow();
    readWriteByte(static_cast<uint8_t>(reg | kSpiReadMask));
    readWriteByte(kSpiDummyByte);
    const uint8_t data = readWriteByte(kSpiDummyByte);
    accelCsHigh();
    return data;
}

/**
 * @brief 连续读取加速度计多个寄存器（包含强制哑字节时序）
 */
void Bmi088Bus::accelReadMultiReg(uint8_t reg, uint8_t *buf, uint8_t len) const noexcept
{
    // 在调用 readMultiReg 前多发一次读地址字节，使 readMultiReg 的首次传输充当必需的哑字节周期
    accelCsLow();
    readWriteByte(static_cast<uint8_t>(reg | kSpiReadMask));
    readMultiReg(reg, buf, len);
    accelCsHigh();
}

/**
 * @brief 写陀螺仪单个寄存器
 */
void Bmi088Bus::gyroWriteReg(uint8_t reg, uint8_t data) const noexcept
{
    gyroCsLow();
    writeSingleReg(reg, data);
    gyroCsHigh();
}

/**
 * @brief 读陀螺仪单个寄存器
 */
uint8_t Bmi088Bus::gyroReadReg(uint8_t reg) const noexcept
{
    gyroCsLow();
    const uint8_t data = readSingleReg(reg);
    gyroCsHigh();
    return data;
}

/**
 * @brief 连续读取陀螺仪多个寄存器
 */
void Bmi088Bus::gyroReadMultiReg(uint8_t reg, uint8_t *buf, uint8_t len) const noexcept
{
    gyroCsLow();
    readMultiReg(reg, buf, len);
    gyroCsHigh();
}

} // namespace mod
