#pragma once

#include "bsp_usart.hpp"
#include "daemon.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief DJI DBUS (18-byte) & FlySky SBUS (25-byte) remote control receiver module.
 *
 * Uses ping-pong DMA+IDLE reception via bsp::UsartDevice and timeout supervision
 * via mod::Daemon. Zero dynamic allocation.
 */
class RemoteControl {
public:
    static constexpr std::size_t kTemp = 0;
    static constexpr std::size_t kLast = 1;

    static constexpr uint16_t kDbusFrameSize = 18;
    static constexpr uint16_t kSbusFrameSize = 25;

    static constexpr uint16_t kChannelMin       = 364;
    static constexpr uint16_t kChannelOffset    = 1024;
    static constexpr uint16_t kChannelMax       = 1684;
    static constexpr int16_t  kChannelDeadLimit = 660;

    static constexpr std::size_t kKeyPress          = 0;
    static constexpr std::size_t kKeyState          = 1;
    static constexpr std::size_t kKeyPressWithCtrl  = 1;
    static constexpr std::size_t kKeyPressWithShift = 2;

    enum class SwitchState : uint8_t {
        Up   = 1,
        Down = 2,
        Mid  = 3,
    };

    enum class FsSwitchState : uint8_t {
        Up   = 0,
        Mid  = 1,
        Down = 2,
    };

    enum class KeyIndex : uint8_t {
        W     = 0,
        S     = 1,
        D     = 2,
        A     = 3,
        Shift = 4,
        Ctrl  = 5,
        Q     = 6,
        E     = 7,
        R     = 8,
        F     = 9,
        G     = 10,
        Z     = 11,
        X     = 12,
        C     = 13,
        V     = 14,
        B     = 15,
    };

    static constexpr bool isSwitchDown(uint8_t s) noexcept {
        return s == static_cast<uint8_t>(SwitchState::Down);
    }
    static constexpr bool isSwitchMid(uint8_t s) noexcept {
        return s == static_cast<uint8_t>(SwitchState::Mid);
    }
    static constexpr bool isSwitchUp(uint8_t s) noexcept {
        return s == static_cast<uint8_t>(SwitchState::Up);
    }

    static constexpr bool isFsSwitchDown(uint8_t s) noexcept {
        return s == static_cast<uint8_t>(FsSwitchState::Down);
    }
    static constexpr bool isFsSwitchMid(uint8_t s) noexcept {
        return s == static_cast<uint8_t>(FsSwitchState::Mid);
    }
    static constexpr bool isFsSwitchUp(uint8_t s) noexcept {
        return s == static_cast<uint8_t>(FsSwitchState::Up);
    }

    union KeyState {
        struct {
            uint16_t w : 1;
            uint16_t s : 1;
            uint16_t d : 1;
            uint16_t a : 1;
            uint16_t shift : 1;
            uint16_t ctrl : 1;
            uint16_t q : 1;
            uint16_t e : 1;
            uint16_t r : 1;
            uint16_t f : 1;
            uint16_t g : 1;
            uint16_t z : 1;
            uint16_t x : 1;
            uint16_t c : 1;
            uint16_t v : 1;
            uint16_t b : 1;
        };
        uint16_t keys;
    };

    struct RcData {
        struct {
            int16_t rocker_l_ = 0; // 左水平
            int16_t rocker_l1 = 0; // 左竖直
            int16_t rocker_r_ = 0; // 右水平
            int16_t rocker_r1 = 0; // 右竖直
            int16_t dial      = 0; // 侧边拨轮

            uint8_t switch_left  = 0; // 左侧开关
            uint8_t switch_right = 0; // 右侧开关
        } rc{};

        struct {
            int16_t x       = 0;
            int16_t y       = 0;
            uint8_t press_l = 0;
            uint8_t press_r = 0;
        } mouse{};

        KeyState key[3]{};
        uint8_t key_count[3][16]{};
    };

    struct FsRcData {
        int16_t channel[10]{};

        struct {
            int16_t rocker_l_      = 0; // 左水平
            int16_t rocker_l1      = 0; // 左竖直
            int16_t rocker_r_      = 0; // 右水平
            int16_t rocker_r1      = 0; // 右竖直
            uint8_t switch_left_1  = 0; // 左侧开关1
            uint8_t switch_left_2  = 0; // 左侧开关2
            uint8_t switch_right_1 = 0; // 右侧开关1
            uint8_t switch_right_2 = 0; // 右侧开关2
            int16_t knob_l         = 0; // 左旋钮
            int16_t knob_r         = 0; // 右旋钮
        } rc{};
    };

    RemoteControl() = default;
    ~RemoteControl() = default;

    RemoteControl(const RemoteControl &)            = delete;
    RemoteControl &operator=(const RemoteControl &) = delete;
    RemoteControl(RemoteControl &&)                 = delete;
    RemoteControl &operator=(RemoteControl &&)      = delete;

    /**
     * @brief Initialize DJI DBUS remote control on the given UART handle (e.g. USART3 on C-board).
     */
    bool init(UART_HandleTypeDef *rc_usart_handle);

    /**
     * @brief Initialize FlySky SBUS remote control on the given UART handle.
     */
    bool initFs(UART_HandleTypeDef *rc_usart_handle);

    [[nodiscard]] bool isOnline() const noexcept;
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

    [[nodiscard]] const RcData &data() const noexcept { return rc_ctrl_[kTemp]; }
    [[nodiscard]] const RcData &lastData() const noexcept { return rc_ctrl_[kLast]; }
    [[nodiscard]] RcData *dataPair() noexcept { return rc_ctrl_.data(); }
    [[nodiscard]] const RcData *dataPair() const noexcept { return rc_ctrl_.data(); }

    [[nodiscard]] const FsRcData &fsData() const noexcept { return fs_rc_ctrl_[kTemp]; }
    [[nodiscard]] const FsRcData &fsLastData() const noexcept { return fs_rc_ctrl_[kLast]; }
    [[nodiscard]] FsRcData *fsDataPair() noexcept { return fs_rc_ctrl_.data(); }
    [[nodiscard]] const FsRcData *fsDataPair() const noexcept { return fs_rc_ctrl_.data(); }

    /**
     * @brief Convenience singleton accessor for single-receiver robots.
     */
    static RemoteControl &instance() noexcept;

private:
    static constexpr uint16_t kFsSwitchHigh      = 1807;
    static constexpr uint16_t kFsSwitchMid       = 1024;
    static constexpr uint16_t kFsSwitchLow       = 240;
    static constexpr uint16_t kFsSwitchTolerance = 200;

    void rectifyJoystick() noexcept;
    void decodeDbus(const uint8_t *sbus_buf) noexcept;
    void decodeFsSbus(const uint8_t *sbus_buf) noexcept;

    void onDbusRx(bsp::UsartDevice *dev) noexcept;
    void onFsRx(bsp::UsartDevice *dev) noexcept;
    void onDbusLost() noexcept;
    void onFsLost() noexcept;

    static void dbusRxTrampoline(bsp::UsartDevice *dev);
    static void fsRxTrampoline(bsp::UsartDevice *dev);
    static void dbusLostTrampoline(void *owner);
    static void fsLostTrampoline(void *owner);

    std::array<RcData, 2> rc_ctrl_{};
    std::array<FsRcData, 2> fs_rc_ctrl_{};
    bsp::UsartDevice usart_{};
    Daemon daemon_{};
    bool initialized_ = false;
};

} // namespace mod
