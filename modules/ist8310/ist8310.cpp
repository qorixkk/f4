/**
 * @file ist8310.cpp
 * @brief IST8310 三轴磁力计驱动实现，支持硬件复位、I2C 寄存器配置与 EXTI 触发读取
 */
#include "ist8310.hpp"

#include "bsp_dwt.h"
#include "bsp_log.h"

#include <cstring>

namespace mod {

namespace {

/// 磁力计寄存器初始化表项
struct RegInitEntry {
    uint8_t reg;
    uint8_t value;
    Ist8310::Error error;
};

/// IST8310 寄存器初始化序列（使能低有效 DRDY 中断、2 次采样平均、200Hz 连续输出）
constexpr std::array<RegInitEntry, Ist8310::kWriteRegNum> kInitTable = {{
    {0x0B, 0x08, Ist8310::Error::RegCtrl2Error},  // 使能中断输出，低电平有效
    {0x41, 0x09, Ist8310::Error::RegAvgcnError},  // X/Y/Z 轴均采用 2 次采样平均
    {0x42, 0xC0, Ist8310::Error::RegPdcntlError}, // 脉冲持续时间控制，数据手册要求固定写 0xC0
    {0x0A, 0x0B, Ist8310::Error::RegCtrl1Error},  // 200 Hz 连续测量输出速率
}};

} // namespace

/**
 * @brief I2C 异步接收完成静态回调跳板，转发给实例解码磁场数据
 */
void Ist8310::onI2cRxCplt(bsp::I2cDevice *dev)
{
    if (dev == nullptr || dev->owner() == nullptr)
    {
        return;
    }
    static_cast<Ist8310 *>(dev->owner())->decode();
}

/**
 * @brief DRDY 外部中断静态回调跳板，触发磁力计 I2C 数据读取
 */
void Ist8310::onExtiTriggered(bsp::GpioPin *pin)
{
    if (pin == nullptr || pin->owner() == nullptr)
    {
        return;
    }
    static_cast<Ist8310 *>(pin->owner())->startTransfer();
}

/**
 * @brief 将 6 字节小端原始数据解码为三轴磁场强度（单位：uT）
 */
void Ist8310::decode()
{
    int16_t raw[3] = {0, 0, 0};
    std::memcpy(raw, i2c_buffer_.data(), 6);
    for (std::size_t i = 0; i < 3; ++i)
    {
        mag_[i] = static_cast<float>(raw[i]) * kMagSen;
    }
}

/**
 * @brief 从数据起始寄存器连续读取 6 字节三轴磁场原始值并立即解码
 */
void Ist8310::startTransfer()
{
    i2c_.accessMem(kDataReg, i2c_buffer_.data(), 6, bsp::I2cDevice::MemMode::Read, true);
    decode();
}

/**
 * @brief 初始化 IST8310：配置 I2C/GPIO、执行硬件复位、校验 WHO_AM_I 并写入配置寄存器
 */
Ist8310::Error Ist8310::init(const Config &config)
{
    initialized_ = false;
    i2c_buffer_.fill(0);
    mag_.fill(0.0f);

    bsp::I2cDevice::Config i2c_cfg = config.i2c_config;
    if (i2c_cfg.dev_address == 0)
    {
        i2c_cfg.dev_address = kI2cAddress;
    }
    i2c_cfg.owner = this;
    i2c_cfg.callback = &Ist8310::onI2cRxCplt;

    bsp::GpioPin::Config rst_cfg = config.gpio_rst_config;
    rst_cfg.owner = this;

    bsp::GpioPin::Config exti_cfg = config.gpio_exti_config;
    exti_cfg.owner = this;
    exti_cfg.callback = &Ist8310::onExtiTriggered;

    i2c_.init(i2c_cfg);
    gpio_rst_.init(rst_cfg);
    gpio_exti_.init(exti_cfg);

    // 硬件复位时序：拉低 RSTN 50 ms 后拉高并等待 50 ms 芯片稳定
    gpio_rst_.reset();
    bsp::Dwt::delay(kResetDelaySec);
    gpio_rst_.set();
    bsp::Dwt::delay(kResetDelaySec);

    // 读取并校验 WHO_AM_I 芯片识别寄存器
    uint8_t who_am_i = 0;
    i2c_.accessMem(kWhoAmIReg, &who_am_i, 1, bsp::I2cDevice::MemMode::Read, true);
    if (who_am_i != kWhoAmIValue)
    {
        bsp::log::error("[ist8310] WHO_AM_I mismatch: 0x%02X", who_am_i);
        return Error::NoSensor;
    }

    // 逐项写入配置寄存器并回读校验
    for (const auto &entry : kInitTable)
    {
        uint8_t tx_val = entry.value;
        uint8_t rx_val = 0;
        i2c_.accessMem(entry.reg, &tx_val, 1, bsp::I2cDevice::MemMode::Write, true);
        i2c_.accessMem(entry.reg, &rx_val, 1, bsp::I2cDevice::MemMode::Read, true);
        if (rx_val != entry.value)
        {
            bsp::log::error("[ist8310] init error, code %u", static_cast<unsigned>(entry.error));
            return entry.error;
        }
    }

    initialized_ = true;
    return Error::NoError;
}

} // namespace mod
