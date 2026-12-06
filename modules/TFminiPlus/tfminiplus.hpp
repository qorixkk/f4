#pragma once

#include "bsp_iic.hpp"
#include "daemon.hpp"

#include <array>
#include <cstdint>

namespace mod {

/**
 * @brief Benewake TFmini Plus single-point LiDAR driver (I2C + Daemon health monitoring).
 */
class TfMiniPlus {
public:
    static constexpr uint8_t kDefaultI2cAddress = 0x10;
    static constexpr float kInitDelaySec = 0.5f;
    static constexpr std::size_t kCmdLen = 5;
    static constexpr std::size_t kRxFrameLen = 11;

    struct Config {
        I2C_HandleTypeDef *hi2c = nullptr;
        uint8_t dev_address = kDefaultI2cAddress;
        uint16_t daemon_reload_count = 100;
        Daemon::OfflineCallback offline_callback = nullptr;
    };

    TfMiniPlus() = default;
    ~TfMiniPlus() = default;

    TfMiniPlus(const TfMiniPlus &) = delete;
    TfMiniPlus &operator=(const TfMiniPlus &) = delete;
    TfMiniPlus(TfMiniPlus &&) = delete;
    TfMiniPlus &operator=(TfMiniPlus &&) = delete;

    /**
     * @brief Initialize TFmini Plus over I2C and register its Daemon instance.
     */
    bool init(const Config &config);

    /**
     * @brief Convenience overload using default 0x10 I2C address.
     */
    bool init(I2C_HandleTypeDef *hi2c);

    /**
     * @brief Trigger one measurement over I2C and return distance (cm).
     */
    float getDistance();

    uint16_t distance() const noexcept { return dist_; }
    uint32_t strength() const noexcept { return strength_; }
    uint8_t mode() const noexcept { return mode_; }
    bool isOnline() const noexcept { return daemon_.isOnline(); }
    bool isInitialized() const noexcept { return initialized_; }

private:
    bsp::I2cDevice i2c_{};
    Daemon daemon_{};

    std::array<uint8_t, kRxFrameLen> buf_{};
    uint8_t mode_ = 0;
    uint16_t dist_ = 0;
    uint32_t strength_ = 0;
    bool initialized_ = false;
};

} // namespace mod
