#pragma once

#include "bsp_gpio.hpp"
#include "bsp_iic.hpp"

#include <array>
#include <cstdint>

namespace mod {

/**
 * @brief IST8310 3-axis magnetometer driver (I2C + reset/DRDY EXTI GPIO).
 */
class Ist8310 {
public:
    static constexpr float kMagSen = 0.3f;           // Raw int16 to uT sensitivity
    static constexpr uint8_t kI2cAddress = 0x0E;     // 7-bit I2C slave address
    static constexpr uint8_t kWhoAmIReg = 0x00;
    static constexpr uint8_t kWhoAmIValue = 0x10;
    static constexpr uint8_t kDataReg = 0x03;
    static constexpr uint8_t kWriteRegNum = 4;
    static constexpr float kResetDelaySec = 0.05f;   // 50 ms reset delay

    enum class Error : uint8_t {
        NoError = 0x00,
        RegCtrl2Error = 0x01,
        RegAvgcnError = 0x02,
        RegPdcntlError = 0x03,
        RegCtrl1Error = 0x04,
        NoSensor = 0x40,
    };

    struct Config {
        bsp::I2cDevice::Config i2c_config{};
        bsp::GpioPin::Config gpio_rst_config{};
        bsp::GpioPin::Config gpio_exti_config{};
    };

    Ist8310() = default;
    ~Ist8310() = default;

    Ist8310(const Ist8310 &) = delete;
    Ist8310 &operator=(const Ist8310 &) = delete;
    Ist8310(Ist8310 &&) = delete;
    Ist8310 &operator=(Ist8310 &&) = delete;

    /**
     * @brief Reset, probe WHO_AM_I, and configure IST8310 registers.
     * @return Error::NoError on success.
     */
    Error init(const Config &config);

    const std::array<float, 3> &mag() const noexcept { return mag_; }
    float magX() const noexcept { return mag_[0]; }
    float magY() const noexcept { return mag_[1]; }
    float magZ() const noexcept { return mag_[2]; }
    bool isInitialized() const noexcept { return initialized_; }

private:
    static void onI2cRxCplt(bsp::I2cDevice *dev);
    static void onExtiTriggered(bsp::GpioPin *pin);

    void startTransfer();
    void decode();

    bsp::I2cDevice i2c_{};
    bsp::GpioPin gpio_rst_{};
    bsp::GpioPin gpio_exti_{};

    std::array<uint8_t, 8> i2c_buffer_{};
    std::array<float, 3> mag_{};
    bool initialized_ = false;
};

} // namespace mod
