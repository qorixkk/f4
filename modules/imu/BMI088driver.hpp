#pragma once

#include "BMI088Middleware.hpp"
#include "main.h"

#include <cstdint>

namespace mod {

/**
 * @brief BMI088 error bitmask codes.
 */
enum class Bmi088Error : uint8_t {
    NoError = 0x00,
    AccPwrCtrlError = 0x01,
    AccPwrConfError = 0x02,
    AccConfError = 0x03,
    AccSelfTestError = 0x04,
    AccRangeError = 0x05,
    Int1IoCtrlError = 0x06,
    IntMapDataError = 0x07,
    GyroRangeError = 0x08,
    GyroBandwidthError = 0x09,
    GyroLpm1Error = 0x0A,
    GyroCtrlError = 0x0B,
    GyroInt3Int4IoConfError = 0x0C,
    GyroInt3Int4IoMapError = 0x0D,
    SelfTestAccelError = 0x80,
    SelfTestGyroError = 0x40,
    NoSensor = 0xFF,
};

constexpr Bmi088Error operator|(Bmi088Error lhs, Bmi088Error rhs) noexcept
{
    return static_cast<Bmi088Error>(
        static_cast<uint8_t>(lhs) | static_cast<uint8_t>(rhs));
}

inline Bmi088Error &operator|=(Bmi088Error &lhs, Bmi088Error rhs) noexcept
{
    lhs = lhs | rhs;
    return lhs;
}

/**
 * @brief Calibrated IMU measurement and calibration metadata.
 */
struct ImuData {
    float accel[3] = {0.0f, 0.0f, 0.0f};
    float gyro[3] = {0.0f, 0.0f, 0.0f};

    float temp_when_cali = 40.0f;
    float temperature = 0.0f;

    float accel_scale = 1.0f;
    float gyro_offset[3] = {0.0f, 0.0f, 0.0f};

    float g_norm = 9.81f;
};

/**
 * @brief BMI088 6-axis IMU driver (SPI).
 */
class Bmi088 {
public:
    static constexpr float kTempFactor = 0.125f;
    static constexpr float kTempOffset = 23.0f;

    static constexpr uint8_t kWriteAccelRegNum = 6;
    static constexpr uint8_t kWriteGyroRegNum = 6;

    static constexpr uint8_t kGyroDataReadyBit = 0;
    static constexpr uint8_t kAccelDataReadyBit = 1;
    static constexpr uint8_t kAccelTempDataReadyBit = 2;

    static constexpr uint8_t kLongDelayTimeMs = 80;
    static constexpr uint8_t kComWaitSensorTimeUs = 150;

    static constexpr uint8_t kAccelI2cAddress = static_cast<uint8_t>(0x18U << 1U);
    static constexpr uint8_t kGyroI2cAddress = static_cast<uint8_t>(0x68U << 1U);

    static constexpr float kAccel3gSen = 0.0008974358974f;
    static constexpr float kAccel6gSen = 0.00179443359375f;
    static constexpr float kAccel12gSen = 0.0035888671875f;
    static constexpr float kAccel24gSen = 0.007177734375f;

    static constexpr float kGyro2000Sen = 0.00106526443603169529841533860381f;
    static constexpr float kGyro1000Sen = 0.00053263221801584764920766930190693f;
    static constexpr float kGyro500Sen = 0.00026631610900792382460383465095346f;
    static constexpr float kGyro250Sen = 0.00013315805450396191230191732547673f;
    static constexpr float kGyro125Sen = 0.000066579027251980956150958662738366f;

#if INFANTRY_ID == 0
    static constexpr float kDefaultGxOffset = 0.00247530174f;
    static constexpr float kDefaultGyOffset = 0.000393082853f;
    static constexpr float kDefaultGzOffset = 0.000393082853f;
    static constexpr float kDefaultGNorm = 9.69293118f;
#elif INFANTRY_ID == 1
    static constexpr float kDefaultGxOffset = 0.0007222f;
    static constexpr float kDefaultGyOffset = -0.001786f;
    static constexpr float kDefaultGzOffset = 0.0004346f;
    static constexpr float kDefaultGNorm = 9.876785f;
#elif INFANTRY_ID == 2
    static constexpr float kDefaultGxOffset = 0.0007222f;
    static constexpr float kDefaultGyOffset = -0.001786f;
    static constexpr float kDefaultGzOffset = 0.0004346f;
    static constexpr float kDefaultGNorm = 9.876785f;
#elif INFANTRY_ID == 3
    static constexpr float kDefaultGxOffset = 0.00270364084f;
    static constexpr float kDefaultGyOffset = -0.000532632112f;
    static constexpr float kDefaultGzOffset = 0.00478090625f;
    static constexpr float kDefaultGNorm = 9.73574924f;
#elif INFANTRY_ID == 4
    static constexpr float kDefaultGxOffset = 0.0007222f;
    static constexpr float kDefaultGyOffset = -0.001786f;
    static constexpr float kDefaultGzOffset = 0.0004346f;
    static constexpr float kDefaultGNorm = 9.876785f;
#else
    static constexpr float kDefaultGxOffset = 0.00247530174f;
    static constexpr float kDefaultGyOffset = 0.000393082853f;
    static constexpr float kDefaultGzOffset = 0.000393082853f;
    static constexpr float kDefaultGNorm = 9.69293118f;
#endif

    Bmi088() = default;
    ~Bmi088() = default;

    Bmi088(const Bmi088 &) = delete;
    Bmi088 &operator=(const Bmi088 &) = delete;
    Bmi088(Bmi088 &&) = delete;
    Bmi088 &operator=(Bmi088 &&) = delete;

    /**
     * @brief Initialize BMI088 using default board CS pins.
     * @param spi_handle SPI peripheral handle
     * @param calibrate  true for online static calibration, false for offline defaults
     * @return Bmi088Error::NoError on success
     */
    Bmi088Error init(SPI_HandleTypeDef *spi_handle, bool calibrate = true);

    /**
     * @brief Initialize BMI088 using explicit bus/CS configuration.
     */
    Bmi088Error init(const Bmi088Bus::Config &bus_config, bool calibrate = true);

    /**
     * @brief Read accelerometer, gyroscope, and temperature into internal ImuData.
     */
    void read();

    /**
     * @brief Read sensor data and copy to @p out.
     */
    void read(ImuData &out);

    void setCaliOffsetEnabled(bool enable) noexcept { cali_offset_enabled_ = enable; }
    bool caliOffsetEnabled() const noexcept { return cali_offset_enabled_; }

    const ImuData &data() const noexcept { return data_; }
    ImuData &data() noexcept { return data_; }
    int16_t caliCount() const noexcept { return cali_count_; }

private:
    Bmi088Error accelInit();
    Bmi088Error gyroInit();
    void calibrateOffset();
    void applyOfflineCalibration() noexcept;

    Bmi088Bus bus_{};
    ImuData data_{};
    float accel_sen_ = kAccel6gSen;
    float gyro_sen_ = kGyro2000Sen;
    float gyro_diff_[3] = {0.0f, 0.0f, 0.0f};
    float g_norm_diff_ = 0.0f;
    bool cali_offset_enabled_ = true;
    int16_t cali_count_ = 0;
};

} // namespace mod
