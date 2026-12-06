#pragma once

#include "bsp_can.hpp"
#include "daemon.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief Super-capacitor controller CAN communication module with daemon offline monitoring.
 */
class SuperCap {
public:
    static constexpr std::size_t kMaxCount = 2;

#pragma pack(push, 1)
    struct Msg {
        float cap_vol       = 0.0f; ///< Capacitor voltage (V, typically 8.5V..23V)
        float power_in      = 0.0f; ///< Referee power input (W)
        float power_chassis = 0.0f; ///< Chassis input power (W)
    };
#pragma pack(pop)

    struct Config {
        bsp::CanDevice::Config can_config{};
        uint16_t daemon_count = 100;
    };

    SuperCap()  = default;
    ~SuperCap() = default;

    SuperCap(const SuperCap&)            = delete;
    SuperCap& operator=(const SuperCap&) = delete;
    SuperCap(SuperCap&&)                 = delete;
    SuperCap& operator=(SuperCap&&)      = delete;

    /**
     * @brief Initialize this SuperCap instance (zero heap allocation).
     */
    bool init(const Config& config);

    /**
     * @brief Allocate a SuperCap from the internal static pool (no malloc) and initialize it.
     */
    static SuperCap* registerInstance(const Config& config);

    /**
     * @brief Send an 8-byte control frame to the super-capacitor controller.
     */
    void send(const uint8_t* data);

    /**
     * @brief Send a control frame of specified length (0..8 bytes) to the super-capacitor controller.
     */
    void send(const uint8_t* data, uint8_t length);

    [[nodiscard]] Msg get() const noexcept { return msg_; }
    [[nodiscard]] const Msg& msg() const noexcept { return msg_; }
    [[nodiscard]] bool isOnline() const noexcept { return daemon_.isOnline(); }
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

private:
    static void rxCallback(bsp::CanDevice* device);
    static void lostCallback(void* owner);

    bsp::CanDevice can_dev_{};
    Daemon daemon_{};
    Msg msg_{};
    bool initialized_ = false;

    static std::array<SuperCap, kMaxCount> s_pool_;
    static std::size_t s_pool_used_;
};

} // namespace mod
