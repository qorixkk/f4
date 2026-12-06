/**
 * @file remote_control.cpp
 * @brief 遥控器接收与解包模块实现，支持 DJI DBUS（DT7/DR16）与富斯 SBUS 协议及离线守护
 */
#include "remote_control.hpp"
#include "bsp_log.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>

namespace mod {

namespace {

/**
 * @brief 异常通道值归零保护：绝对值超出合法量程上限时判定为错帧并置 0
 */
inline void rectifyAxis(int16_t &val, int16_t limit) noexcept {
    if (std::abs(val) > limit) {
        val = 0;
    }
}

/**
 * @brief 通道值对称限幅至 [-limit, +limit]
 */
inline void clampAxis(int16_t &val, int16_t limit) noexcept {
    val = std::clamp<int16_t>(val, static_cast<int16_t>(-limit), limit);
}

} // namespace

/**
 * @brief 获取全局唯一 RemoteControl 单例引用
 */
RemoteControl &RemoteControl::instance() noexcept {
    static RemoteControl s_instance;
    return s_instance;
}

/**
 * @brief 对 DBUS 摇杆与拨轮五通道执行超限异常值归零校验
 */
void RemoteControl::rectifyJoystick() noexcept {
    auto &rc = rc_ctrl_[kTemp].rc;
    rectifyAxis(rc.rocker_l_, kChannelDeadLimit);
    rectifyAxis(rc.rocker_l1, kChannelDeadLimit);
    rectifyAxis(rc.rocker_r_, kChannelDeadLimit);
    rectifyAxis(rc.rocker_r1, kChannelDeadLimit);
    rectifyAxis(rc.dial, kChannelDeadLimit);
}

/**
 * @brief 按 DJI DBUS 18 字节协议位域解包摇杆、拨杆、鼠标与组合按键计数
 */
void RemoteControl::decodeDbus(const uint8_t *sbus_buf) noexcept {
    if (sbus_buf == nullptr) {
        return;
    }

    auto &cur  = rc_ctrl_[kTemp];
    auto &last = rc_ctrl_[kLast];

    // 摇杆与拨轮均为 11 位无符号紧缩位域（0x07FF），解算后减去中值偏置 1024 映射至 [-660, +660]
    cur.rc.rocker_r_ = static_cast<int16_t>(
        ((static_cast<uint16_t>(sbus_buf[0]) | (static_cast<uint16_t>(sbus_buf[1]) << 8)) & 0x07FFu) -
        kChannelOffset);
    cur.rc.rocker_r1 = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[1]) >> 3) | (static_cast<uint16_t>(sbus_buf[2]) << 5)) & 0x07FFu) -
        kChannelOffset);
    cur.rc.rocker_l_ = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[2]) >> 6) | (static_cast<uint16_t>(sbus_buf[3]) << 2) |
          (static_cast<uint16_t>(sbus_buf[4]) << 10)) &
         0x07FFu) -
        kChannelOffset);
    cur.rc.rocker_l1 = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[4]) >> 1) | (static_cast<uint16_t>(sbus_buf[5]) << 7)) & 0x07FFu) -
        kChannelOffset);
    cur.rc.dial = static_cast<int16_t>(
        ((static_cast<uint16_t>(sbus_buf[16]) | (static_cast<uint16_t>(sbus_buf[17]) << 8)) & 0x07FFu) -
        kChannelOffset);

    rectifyJoystick();

    // 字节 5 高 4 位存放左右两位三档拨杆（bit[5:4]=右拨杆, bit[7:6]=左拨杆）
    cur.rc.switch_right = static_cast<uint8_t>((sbus_buf[5] >> 4) & 0x03u);
    cur.rc.switch_left  = static_cast<uint8_t>(((sbus_buf[5] >> 4) & 0x0Cu) >> 2);

    // 鼠标 X/Y 轴速度（小端 int16）及左右键状态
    cur.mouse.x       = static_cast<int16_t>(static_cast<uint16_t>(sbus_buf[6]) | (static_cast<uint16_t>(sbus_buf[7]) << 8));
    cur.mouse.y       = static_cast<int16_t>(static_cast<uint16_t>(sbus_buf[8]) | (static_cast<uint16_t>(sbus_buf[9]) << 8));
    cur.mouse.press_l = sbus_buf[12];
    cur.mouse.press_r = sbus_buf[13];

    // 键盘 16 位位图（小端低字节在前），并分别派生 Ctrl/Shift 组合键快照
    cur.key[kKeyPress].keys = static_cast<uint16_t>(
        static_cast<uint16_t>(sbus_buf[14]) | (static_cast<uint16_t>(sbus_buf[15]) << 8));

    if (cur.key[kKeyPress].ctrl) {
        cur.key[kKeyPressWithCtrl] = cur.key[kKeyPress];
    } else {
        cur.key[kKeyPressWithCtrl].keys = 0;
    }

    if (cur.key[kKeyPress].shift) {
        cur.key[kKeyPressWithShift] = cur.key[kKeyPress];
    } else {
        cur.key[kKeyPressWithShift].keys = 0;
    }

    // 逐位检测上升沿触发，分别累计单键、Ctrl+键、Shift+键按下次数（跳过修饰键本身）
    const uint16_t key_now             = cur.key[kKeyPress].keys;
    const uint16_t key_last            = last.key[kKeyPress].keys;
    const uint16_t key_with_ctrl       = cur.key[kKeyPressWithCtrl].keys;
    const uint16_t key_with_shift      = cur.key[kKeyPressWithShift].keys;
    const uint16_t key_last_with_ctrl  = last.key[kKeyPressWithCtrl].keys;
    const uint16_t key_last_with_shift = last.key[kKeyPressWithShift].keys;

    for (uint16_t i = 0, mask = 0x0001u; i < 16; mask <<= 1, ++i) {
        if (i == static_cast<uint16_t>(KeyIndex::Shift) || i == static_cast<uint16_t>(KeyIndex::Ctrl)) {
            continue;
        }
        if ((key_now & mask) && !(key_last & mask) && !(key_with_ctrl & mask) && !(key_with_shift & mask)) {
            cur.key_count[kKeyPress][i]++;
        }
        if ((key_with_ctrl & mask) && !(key_last_with_ctrl & mask)) {
            cur.key_count[kKeyPressWithCtrl][i]++;
        }
        if ((key_with_shift & mask) && !(key_last_with_shift & mask)) {
            cur.key_count[kKeyPressWithShift][i]++;
        }
    }

    last = cur;
}

/**
 * @brief 按富斯（FlySky）SBUS 25 字节协议位域解包 4 轴摇杆、双旋钮与 4 个三档拨杆
 */
void RemoteControl::decodeFsSbus(const uint8_t *sbus_buf) noexcept {
    if (sbus_buf == nullptr) {
        return;
    }

    auto &cur = fs_rc_ctrl_[kTemp];

    // SBUS 第 0 字节为帧头 0x0F，第 1~22 字节为 16 个 11 位紧缩通道（小端位序）
    cur.rc.rocker_r_ = static_cast<int16_t>(
        ((static_cast<uint16_t>(sbus_buf[1]) | (static_cast<uint16_t>(sbus_buf[2]) << 8)) & 0x07FFu) -
        kChannelOffset);
    cur.rc.rocker_r1 = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[2]) >> 3) | (static_cast<uint16_t>(sbus_buf[3]) << 5)) & 0x07FFu) -
        kChannelOffset);
    cur.rc.rocker_l1 = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[3]) >> 6) | (static_cast<uint16_t>(sbus_buf[4]) << 2) |
          (static_cast<uint16_t>(sbus_buf[5]) << 10)) &
         0x07FFu) -
        kChannelOffset);
    cur.rc.rocker_l_ = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[5]) >> 1) | (static_cast<uint16_t>(sbus_buf[6]) << 7)) & 0x07FFu) -
        kChannelOffset);

    clampAxis(cur.rc.rocker_l_, kChannelDeadLimit);
    clampAxis(cur.rc.rocker_l1, kChannelDeadLimit);
    clampAxis(cur.rc.rocker_r_, kChannelDeadLimit);
    clampAxis(cur.rc.rocker_r1, kChannelDeadLimit);

    // 通道 5、6：左右旋钮，以低端值 kFsSwitchLow 为零点偏移
    cur.rc.knob_l = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[6]) >> 4) | (static_cast<uint16_t>(sbus_buf[7]) << 4)) & 0x07FFu) -
        kFsSwitchLow);
    cur.rc.knob_r = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[7]) >> 7) | (static_cast<uint16_t>(sbus_buf[8]) << 1) |
          (static_cast<uint16_t>(sbus_buf[9]) << 9)) &
         0x07FFu) -
        kFsSwitchLow);

    // 通道 7~10（索引 6~9）：四个三档拨杆原始脉宽值，随后按容差窗口量化为 Up(0)/Mid(1)/Down(2)
    cur.channel[6] = static_cast<int16_t>(((static_cast<uint16_t>(sbus_buf[9]) >> 2) | (static_cast<uint16_t>(sbus_buf[10]) << 6)) & 0x07FFu);
    cur.channel[7] = static_cast<int16_t>(((static_cast<uint16_t>(sbus_buf[10]) >> 5) | (static_cast<uint16_t>(sbus_buf[11]) << 3)) & 0x07FFu);
    cur.channel[8] = static_cast<int16_t>((static_cast<uint16_t>(sbus_buf[12]) | (static_cast<uint16_t>(sbus_buf[13]) << 8)) & 0x07FFu);
    cur.channel[9] = static_cast<int16_t>(((static_cast<uint16_t>(sbus_buf[13]) >> 3) | (static_cast<uint16_t>(sbus_buf[14]) << 5)) & 0x07FFu);

    for (int i = 6; i <= 9; ++i) {
        const uint16_t val = static_cast<uint16_t>(cur.channel[i]);
        if (val > kFsSwitchHigh - kFsSwitchTolerance && val < kFsSwitchHigh + kFsSwitchTolerance) {
            cur.channel[i] = static_cast<int16_t>(FsSwitchState::Down);
        } else if (val > kFsSwitchMid - kFsSwitchTolerance && val < kFsSwitchMid + kFsSwitchTolerance) {
            cur.channel[i] = static_cast<int16_t>(FsSwitchState::Mid);
        } else if (val > kFsSwitchLow - kFsSwitchTolerance && val < kFsSwitchLow + kFsSwitchTolerance) {
            cur.channel[i] = static_cast<int16_t>(FsSwitchState::Up);
        } else {
            cur.channel[i] = static_cast<int16_t>(FsSwitchState::Mid);
        }
    }

    cur.rc.switch_left_1  = static_cast<uint8_t>(cur.channel[6]);
    cur.rc.switch_left_2  = static_cast<uint8_t>(cur.channel[7]);
    cur.rc.switch_right_1 = static_cast<uint8_t>(cur.channel[8]);
    cur.rc.switch_right_2 = static_cast<uint8_t>(cur.channel[9]);

    fs_rc_ctrl_[kLast] = cur;
}

/**
 * @brief DBUS 串口接收实例处理：喂狗并解包最新一帧遥控数据
 */
void RemoteControl::onDbusRx(bsp::UsartDevice *dev) noexcept {
    daemon_.reload();
    if (dev != nullptr) {
        decodeDbus(dev->rxBuff());
    }
}

/**
 * @brief 富斯 SBUS 串口接收实例处理：喂狗并解包最新一帧遥控数据
 */
void RemoteControl::onFsRx(bsp::UsartDevice *dev) noexcept {
    daemon_.reload();
    if (dev != nullptr) {
        decodeFsSbus(dev->rxBuff());
    }
}

/**
 * @brief DBUS 离线守护恢复处理：清零遥控数据以防失控，并重启串口 DMA 接收
 */
void RemoteControl::onDbusLost() noexcept {
    rc_ctrl_ = {};
    usart_.serviceInit();
    bsp::log::warning("[rc] remote control lost");
}

/**
 * @brief 富斯 SBUS 离线守护恢复处理：清零遥控数据并重启串口 DMA 接收
 */
void RemoteControl::onFsLost() noexcept {
    fs_rc_ctrl_ = {};
    usart_.serviceInit();
    bsp::log::warning("[rc] remote control lost");
}

/**
 * @brief DBUS 串口接收静态回调跳板
 */
void RemoteControl::dbusRxTrampoline(bsp::UsartDevice *dev) {
    if (dev != nullptr && dev->owner() != nullptr) {
        static_cast<RemoteControl *>(dev->owner())->onDbusRx(dev);
    }
}

/**
 * @brief 富斯 SBUS 串口接收静态回调跳板
 */
void RemoteControl::fsRxTrampoline(bsp::UsartDevice *dev) {
    if (dev != nullptr && dev->owner() != nullptr) {
        static_cast<RemoteControl *>(dev->owner())->onFsRx(dev);
    }
}

/**
 * @brief DBUS 离线守护静态回调跳板
 */
void RemoteControl::dbusLostTrampoline(void *owner) {
    if (owner != nullptr) {
        static_cast<RemoteControl *>(owner)->onDbusLost();
    }
}

/**
 * @brief 富斯 SBUS 离线守护静态回调跳板
 */
void RemoteControl::fsLostTrampoline(void *owner) {
    if (owner != nullptr) {
        static_cast<RemoteControl *>(owner)->onFsLost();
    }
}

/**
 * @brief 初始化 DJI DBUS 遥控接收串口与 100ms 离线看门狗
 */
bool RemoteControl::init(UART_HandleTypeDef *rc_usart_handle) {
    if (rc_usart_handle == nullptr || initialized_) {
        return false;
    }

    bsp::UsartDevice::Config usart_cfg{};
    usart_cfg.recv_buff_size  = kDbusFrameSize;
    usart_cfg.usart_handle    = rc_usart_handle;
    usart_cfg.device_callback = &RemoteControl::dbusRxTrampoline;
    usart_cfg.owner           = this;
    if (!usart_.init(usart_cfg)) {
        return false;
    }

    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = 10; // 100ms未收到数据视为离线 (DBUS约70Hz)
    daemon_cfg.init_count   = 0;
    daemon_cfg.callback     = &RemoteControl::dbusLostTrampoline;
    daemon_cfg.owner        = this;
    if (!daemon_.init(daemon_cfg)) {
        return false;
    }

    initialized_ = true;
    return true;
}

/**
 * @brief 初始化富斯 SBUS 遥控接收串口与离线看门狗
 */
bool RemoteControl::initFs(UART_HandleTypeDef *rc_usart_handle) {
    if (rc_usart_handle == nullptr || initialized_) {
        return false;
    }

    bsp::UsartDevice::Config usart_cfg{};
    usart_cfg.recv_buff_size  = kSbusFrameSize;
    usart_cfg.usart_handle    = rc_usart_handle;
    usart_cfg.device_callback = &RemoteControl::fsRxTrampoline;
    usart_cfg.owner           = this;
    if (!usart_.init(usart_cfg)) {
        return false;
    }

    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = 10;
    daemon_cfg.init_count   = 0;
    daemon_cfg.callback     = &RemoteControl::fsLostTrampoline;
    daemon_cfg.owner        = this;
    if (!daemon_.init(daemon_cfg)) {
        return false;
    }

    initialized_ = true;
    return true;
}

/**
 * @brief 查询遥控器是否已初始化且处于在线状态
 */
bool RemoteControl::isOnline() const noexcept {
    return initialized_ && daemon_.isOnline();
}

} // namespace mod
