/**
 * @file super_cap.cpp
 * @brief 超级电容控制器 CAN 通信模块实现，负责电压/功率反馈解包、指令下发与离线守护
 */
#include "super_cap.hpp"

#include "bsp_log.h"

namespace mod {

std::array<SuperCap, SuperCap::kMaxCount> SuperCap::s_pool_{};
std::size_t SuperCap::s_pool_used_ = 0;

/**
 * @brief CAN 接收静态回调跳板，按大端序解包电容电压、输入功率及底盘功率并喂狗
 */
void SuperCap::rxCallback(bsp::CanDevice* device) {
    if (device == nullptr || device->owner() == nullptr) {
        return;
    }
    if (device->rxLen() < 6) {
        return;
    }

    auto* self        = static_cast<SuperCap*>(device->owner());
    const uint8_t* rx = device->rxBuff();

    // 协议格式：3 组 16 位无符号大端整数，缩放系数均为 1/1000（V / W / W）
    const uint16_t raw_vol       = static_cast<uint16_t>((static_cast<uint16_t>(rx[0]) << 8) | rx[1]);
    const uint16_t raw_power_in  = static_cast<uint16_t>((static_cast<uint16_t>(rx[2]) << 8) | rx[3]);
    const uint16_t raw_power_chs = static_cast<uint16_t>((static_cast<uint16_t>(rx[4]) << 8) | rx[5]);

    self->msg_.cap_vol       = static_cast<float>(raw_vol) / 1000.0f;
    self->msg_.power_in      = static_cast<float>(raw_power_in) / 1000.0f;
    self->msg_.power_chassis = static_cast<float>(raw_power_chs) / 1000.0f;

    self->daemon_.reload();
}

/**
 * @brief 离线守护静态回调跳板，超级电容超时未反馈时输出警告日志
 */
void SuperCap::lostCallback(void* owner) {
    if (owner == nullptr) {
        return;
    }
    auto* self = static_cast<SuperCap*>(owner);
    bsp::log::warning("[super_cap] super cap rx[0x%lx] offline.",
                      static_cast<unsigned long>(self->can_dev_.rxId()));
}

/**
 * @brief 初始化超级电容 CAN 通信设备与离线守护实例
 */
bool SuperCap::init(const Config& config) {
    if (initialized_ || config.can_config.can_handle == nullptr) {
        return false;
    }

    msg_ = Msg{};

    bsp::CanDevice::Config can_cfg = config.can_config;
    can_cfg.owner                  = this;
    can_cfg.callback               = &SuperCap::rxCallback;
    if (!can_dev_.init(can_cfg)) {
        return false;
    }

    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = config.daemon_count;
    daemon_cfg.init_count   = 0;
    daemon_cfg.callback     = &SuperCap::lostCallback;
    daemon_cfg.owner        = this;
    if (!daemon_.init(daemon_cfg)) {
        return false;
    }

    initialized_ = true;
    return true;
}

/**
 * @brief 从静态对象池分配并初始化一个 SuperCap 实例
 */
SuperCap* SuperCap::registerInstance(const Config& config) {
    if (s_pool_used_ >= kMaxCount) {
        return nullptr;
    }
    SuperCap& instance = s_pool_[s_pool_used_];
    if (!instance.init(config)) {
        return nullptr;
    }
    ++s_pool_used_;
    return &instance;
}

/**
 * @brief 向超级电容发送标准 8 字节 CAN 控制帧
 */
void SuperCap::send(const uint8_t* data) {
    send(data, bsp::CanDevice::kMaxDataLen);
}

/**
 * @brief 向超级电容发送指定长度的 CAN 控制帧
 */
void SuperCap::send(const uint8_t* data, uint8_t length) {
    if (!initialized_ || data == nullptr) {
        return;
    }
    can_dev_.transmit(data, length);
}

} // namespace mod
