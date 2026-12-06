#include "tfminiplus.hpp"

#include "bsp_dwt.h"

namespace mod {

bool TfMiniPlus::init(const Config &config)
{
    if (config.hi2c == nullptr)
    {
        return false;
    }

    bsp::I2cDevice::Config i2c_cfg{};
    i2c_cfg.handle = config.hi2c;
    i2c_cfg.dev_address = config.dev_address;
    i2c_cfg.work_mode = bsp::I2cDevice::WorkMode::Block;
    i2c_cfg.owner = this;
    i2c_.init(i2c_cfg);

    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = config.daemon_reload_count;
    daemon_cfg.init_count = config.daemon_reload_count;
    daemon_cfg.callback = config.offline_callback;
    daemon_cfg.owner = this;
    daemon_.init(daemon_cfg);

    bsp::Dwt::delay(kInitDelaySec);
    initialized_ = true;
    return true;
}

bool TfMiniPlus::init(I2C_HandleTypeDef *hi2c)
{
    Config cfg{};
    cfg.hi2c = hi2c;
    return init(cfg);
}

float TfMiniPlus::getDistance()
{
    if (!initialized_)
    {
        return 0.0f;
    }

    uint8_t cmd_buf[kCmdLen] = {0x5A, 0x05, 0x00, 0x06, 0x65};
    i2c_.transmit(cmd_buf, kCmdLen, bsp::I2cDevice::SeqMode::Release);
    i2c_.receive(buf_.data(), static_cast<uint16_t>(buf_.size()), bsp::I2cDevice::SeqMode::Release);

    mode_ = buf_[6];
    dist_ = static_cast<uint16_t>(buf_[2]) |
            static_cast<uint16_t>(static_cast<uint16_t>(buf_[3]) << 8U);
    strength_ = static_cast<uint32_t>(buf_[4]) |
                (static_cast<uint32_t>(buf_[5]) << 8U);

    daemon_.reload();
    return static_cast<float>(dist_);
}

} // namespace mod
