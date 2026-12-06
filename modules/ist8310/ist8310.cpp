#include "ist8310.hpp"

#include "bsp_dwt.h"
#include "bsp_log.h"

#include <cstring>

namespace mod {

namespace {

struct RegInitEntry {
    uint8_t reg;
    uint8_t value;
    Ist8310::Error error;
};

constexpr std::array<RegInitEntry, Ist8310::kWriteRegNum> kInitTable = {{
    {0x0B, 0x08, Ist8310::Error::RegCtrl2Error},  // Enable interrupt, active-low polarity
    {0x41, 0x09, Ist8310::Error::RegAvgcnError},  // Average 2 samples
    {0x42, 0xC0, Ist8310::Error::RegPdcntlError}, // Must be 0xC0
    {0x0A, 0x0B, Ist8310::Error::RegCtrl1Error},  // 200 Hz output data rate
}};

} // namespace

void Ist8310::onI2cRxCplt(bsp::I2cDevice *dev)
{
    if (dev == nullptr || dev->owner() == nullptr)
    {
        return;
    }
    static_cast<Ist8310 *>(dev->owner())->decode();
}

void Ist8310::onExtiTriggered(bsp::GpioPin *pin)
{
    if (pin == nullptr || pin->owner() == nullptr)
    {
        return;
    }
    static_cast<Ist8310 *>(pin->owner())->startTransfer();
}

void Ist8310::decode()
{
    int16_t raw[3] = {0, 0, 0};
    std::memcpy(raw, i2c_buffer_.data(), 6);
    for (std::size_t i = 0; i < 3; ++i)
    {
        mag_[i] = static_cast<float>(raw[i]) * kMagSen;
    }
}

void Ist8310::startTransfer()
{
    i2c_.accessMem(kDataReg, i2c_buffer_.data(), 6, bsp::I2cDevice::MemMode::Read, true);
    decode();
}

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

    // Hardware reset sequence (50 ms low, 50 ms high)
    gpio_rst_.reset();
    bsp::Dwt::delay(kResetDelaySec);
    gpio_rst_.set();
    bsp::Dwt::delay(kResetDelaySec);

    // Verify WHO_AM_I
    uint8_t who_am_i = 0;
    i2c_.accessMem(kWhoAmIReg, &who_am_i, 1, bsp::I2cDevice::MemMode::Read, true);
    if (who_am_i != kWhoAmIValue)
    {
        bsp::log::error("[ist8310] WHO_AM_I mismatch: 0x%02X", who_am_i);
        return Error::NoSensor;
    }

    // Write configuration registers and verify readback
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
