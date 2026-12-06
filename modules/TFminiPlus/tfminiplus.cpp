/**
 * @file tfminiplus.cpp
 * @brief 北醒 TFmini-Plus I2C 单点激光雷达驱动实现，支持阻塞测距与离线守护
 */
#include "tfminiplus.hpp"

#include "bsp_dwt.h"

namespace mod {

/**
 * @brief 按完整配置初始化 TFmini-Plus 的 I2C 总线设备与离线守护实例
 */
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

    // 上电后等待激光雷达内部初始化稳定
    bsp::Dwt::delay(kInitDelaySec);
    initialized_ = true;
    return true;
}

/**
 * @brief 使用默认 I2C 地址与守护配置通过 I2C 句柄初始化 TFmini-Plus
 */
bool TfMiniPlus::init(I2C_HandleTypeDef *hi2c)
{
    Config cfg{};
    cfg.hi2c = hi2c;
    return init(cfg);
}

/**
 * @brief 发送 I2C 测距请求帧并读取回包，解包距离、信号强度与工作模式后喂狗
 */
float TfMiniPlus::getDistance()
{
    if (!initialized_)
    {
        return 0.0f;
    }

    // 下发标准毫米级测距指令 [0x5A, 0x05, 0x00, 0x06, 0x65] 并回读 9 字节应答帧
    uint8_t cmd_buf[kCmdLen] = {0x5A, 0x05, 0x00, 0x06, 0x65};
    i2c_.transmit(cmd_buf, kCmdLen, bsp::I2cDevice::SeqMode::Release);
    i2c_.receive(buf_.data(), static_cast<uint16_t>(buf_.size()), bsp::I2cDevice::SeqMode::Release);

    // 应答帧载荷：[2..3]=距离(小端), [4..5]=信号强度(小端), [6]=测距模式
    mode_ = buf_[6];
    dist_ = static_cast<uint16_t>(buf_[2]) |
            static_cast<uint16_t>(static_cast<uint16_t>(buf_[3]) << 8U);
    strength_ = static_cast<uint32_t>(buf_[4]) |
                (static_cast<uint32_t>(buf_[5]) << 8U);

    daemon_.reload();
    return static_cast<float>(dist_);
}

} // namespace mod
