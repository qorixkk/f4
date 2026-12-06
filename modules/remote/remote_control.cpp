#include "remote_control.hpp"
#include "bsp_log.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>

namespace mod {

namespace {

inline void rectifyAxis(int16_t &val, int16_t limit) noexcept {
    if (std::abs(val) > limit) {
        val = 0;
    }
}

inline void clampAxis(int16_t &val, int16_t limit) noexcept {
    val = std::clamp<int16_t>(val, static_cast<int16_t>(-limit), limit);
}

} // namespace

RemoteControl &RemoteControl::instance() noexcept {
    static RemoteControl s_instance;
    return s_instance;
}

void RemoteControl::rectifyJoystick() noexcept {
    auto &rc = rc_ctrl_[kTemp].rc;
    rectifyAxis(rc.rocker_l_, kChannelDeadLimit);
    rectifyAxis(rc.rocker_l1, kChannelDeadLimit);
    rectifyAxis(rc.rocker_r_, kChannelDeadLimit);
    rectifyAxis(rc.rocker_r1, kChannelDeadLimit);
    rectifyAxis(rc.dial, kChannelDeadLimit);
}

void RemoteControl::decodeDbus(const uint8_t *sbus_buf) noexcept {
    if (sbus_buf == nullptr) {
        return;
    }

    auto &cur  = rc_ctrl_[kTemp];
    auto &last = rc_ctrl_[kLast];

    // 摇杆,直接解算时减去偏置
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

    // 开关
    cur.rc.switch_right = static_cast<uint8_t>((sbus_buf[5] >> 4) & 0x03u);
    cur.rc.switch_left  = static_cast<uint8_t>(((sbus_buf[5] >> 4) & 0x0Cu) >> 2);

    // 鼠标解析
    cur.mouse.x       = static_cast<int16_t>(static_cast<uint16_t>(sbus_buf[6]) | (static_cast<uint16_t>(sbus_buf[7]) << 8));
    cur.mouse.y       = static_cast<int16_t>(static_cast<uint16_t>(sbus_buf[8]) | (static_cast<uint16_t>(sbus_buf[9]) << 8));
    cur.mouse.press_l = sbus_buf[12];
    cur.mouse.press_r = sbus_buf[13];

    // 位域按键值解算 (小端低字节在前)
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

void RemoteControl::decodeFsSbus(const uint8_t *sbus_buf) noexcept {
    if (sbus_buf == nullptr) {
        return;
    }

    auto &cur = fs_rc_ctrl_[kTemp];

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

    // 旋钮
    cur.rc.knob_l = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[6]) >> 4) | (static_cast<uint16_t>(sbus_buf[7]) << 4)) & 0x07FFu) -
        kFsSwitchLow);
    cur.rc.knob_r = static_cast<int16_t>(
        (((static_cast<uint16_t>(sbus_buf[7]) >> 7) | (static_cast<uint16_t>(sbus_buf[8]) << 1) |
          (static_cast<uint16_t>(sbus_buf[9]) << 9)) &
         0x07FFu) -
        kFsSwitchLow);

    // 拨杆 0上, 1中, 2下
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

void RemoteControl::onDbusRx(bsp::UsartDevice *dev) noexcept {
    daemon_.reload();
    if (dev != nullptr) {
        decodeDbus(dev->rxBuff());
    }
}

void RemoteControl::onFsRx(bsp::UsartDevice *dev) noexcept {
    daemon_.reload();
    if (dev != nullptr) {
        decodeFsSbus(dev->rxBuff());
    }
}

void RemoteControl::onDbusLost() noexcept {
    std::memset(rc_ctrl_.data(), 0, sizeof(rc_ctrl_));
    usart_.serviceInit();
    bsp::log::warning("[rc] remote control lost");
}

void RemoteControl::onFsLost() noexcept {
    std::memset(fs_rc_ctrl_.data(), 0, sizeof(fs_rc_ctrl_));
    usart_.serviceInit();
    bsp::log::warning("[rc] remote control lost");
}

void RemoteControl::dbusRxTrampoline(bsp::UsartDevice *dev) {
    if (dev != nullptr && dev->owner() != nullptr) {
        static_cast<RemoteControl *>(dev->owner())->onDbusRx(dev);
    }
}

void RemoteControl::fsRxTrampoline(bsp::UsartDevice *dev) {
    if (dev != nullptr && dev->owner() != nullptr) {
        static_cast<RemoteControl *>(dev->owner())->onFsRx(dev);
    }
}

void RemoteControl::dbusLostTrampoline(void *owner) {
    if (owner != nullptr) {
        static_cast<RemoteControl *>(owner)->onDbusLost();
    }
}

void RemoteControl::fsLostTrampoline(void *owner) {
    if (owner != nullptr) {
        static_cast<RemoteControl *>(owner)->onFsLost();
    }
}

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

bool RemoteControl::isOnline() const noexcept {
    return initialized_ && daemon_.isOnline();
}

} // namespace mod
