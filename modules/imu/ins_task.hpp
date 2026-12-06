#pragma once

#include "BMI088driver.hpp"
#include "QuaternionEKF.hpp"
#include "VQF_filter.hpp"
#include "alg_pid.hpp"
#include "bsp_pwm.hpp"

#include <cstdint>

namespace mod {

/**
 * @brief Attitude fusion algorithm selection.
 */
enum class InsAlgorithm : uint8_t {
    Ekf = 0,
    Vqf = 1,
};

/**
 * @brief Solved attitude and calibrated IMU measurements.
 */
struct AttitudeData {
    float gyro[3] = {0.0f, 0.0f, 0.0f};
    float accel[3] = {0.0f, 0.0f, 0.0f};
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
    float yaw_total_angle = 0.0f;
};

/**
 * @brief IMU mounting misalignment and scale correction parameters.
 */
struct ImuMountParam {
    bool dirty = true;
    float scale[3] = {1.0f, 1.0f, 1.0f};
    float yaw = 0.0f;
    float pitch = 0.0f;
    float roll = 0.0f;
};

/**
 * @brief Inertial Navigation System (INS) singleton managing BMI088, VQF/EKF fusion,
 *        and closed-loop heater temperature control.
 */
class Ins {
public:
    static constexpr uint32_t kTaskPeriodMs = 1U;
    static constexpr InsAlgorithm kDefaultAlgorithm = InsAlgorithm::Vqf;
    static constexpr float kDefaultRefTemp = 40.0f;
    static constexpr float kDefaultAccelLpf = 0.0085f;

    using AttitudeCallback = void (*)(float yaw, float pitch, float roll);

    static Ins &instance() noexcept;

    Ins(const Ins &) = delete;
    Ins &operator=(const Ins &) = delete;
    Ins(Ins &&) = delete;
    Ins &operator=(Ins &&) = delete;

    /**
     * @brief Initialize BMI088, heater PWM/PID, and attitude estimator.
     * @note Call from application init before starting the 1 kHz INS RTOS task.
     */
    const AttitudeData &init(InsAlgorithm algorithm = kDefaultAlgorithm);

    /**
     * @brief 1 kHz periodic INS update and 500 Hz temperature control task.
     */
    void task();

    const AttitudeData &data() const noexcept { return attitude_; }
    const ImuData &imuData() const noexcept { return bmi088_.data(); }
    const float *quaternion() const noexcept { return q_; }
    const float *motionAccelBody() const noexcept { return motion_accel_b_; }
    const float *motionAccelEarth() const noexcept { return motion_accel_n_; }
    const float *bodyXInEarth() const noexcept { return xn_; }
    const float *bodyYInEarth() const noexcept { return yn_; }
    const float *bodyZInEarth() const noexcept { return zn_; }
    bool isInitialized() const noexcept { return initialized_; }
    InsAlgorithm algorithm() const noexcept { return algorithm_; }
    float dt() const noexcept { return dt_; }
    float elapsedTime() const noexcept { return elapsed_time_; }

    void setRefTemp(float ref_temp) noexcept { ref_temp_ = ref_temp; }
    void setAttitudeCallback(AttitudeCallback cb) noexcept { attitude_cb_ = cb; }

    /* ======================= Quaternion & Frame Math ======================= */

    static void quaternionUpdate(float *q, float gx, float gy, float gz, float dt) noexcept;
    static void quaternionToEulerAngle(const float *q, float &yaw, float &pitch, float &roll) noexcept;
    static void eulerAngleToQuaternion(float yaw, float pitch, float roll, float *q) noexcept;
    static void bodyFrameToEarthFrame(const float *vec_bf, float *vec_ef, const float *q) noexcept;
    static void earthFrameToBodyFrame(const float *vec_ef, float *vec_bf, const float *q) noexcept;

private:
    Ins() = default;

    void initQuaternion(float init_q4[4]);
    void temperatureControl();
    void applyMountCorrection(ImuMountParam &param, float gyro[3], float accel[3]) noexcept;

    Bmi088 bmi088_{};
    bsp::PwmChannel heat_pwm_{};
    alg::Pid temp_ctrl_{};
    alg::VqfFilter vqf_{};
    alg::QuaternionEkf ekf_{};

    AttitudeData attitude_{};
    ImuMountParam mount_param_{};

    float q_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float motion_accel_b_[3] = {0.0f, 0.0f, 0.0f};
    float motion_accel_n_[3] = {0.0f, 0.0f, 0.0f};
    float xn_[3] = {1.0f, 0.0f, 0.0f};
    float yn_[3] = {0.0f, 1.0f, 0.0f};
    float zn_[3] = {0.0f, 0.0f, 1.0f};
    float accel_lpf_ = kDefaultAccelLpf;

    InsAlgorithm algorithm_ = kDefaultAlgorithm;
    AttitudeCallback attitude_cb_ = nullptr;

    uint32_t dwt_count_ = 0;
    uint32_t task_count_ = 0;
    float dt_ = 0.0f;
    float elapsed_time_ = 0.0f;
    float ref_temp_ = kDefaultRefTemp;
    bool initialized_ = false;

    /* Cached rotation matrix for mounting misalignment correction */
    float last_yaw_offset_ = 0.0f;
    float last_pitch_offset_ = 0.0f;
    float last_roll_offset_ = 0.0f;
    float rot_c_[3][3] = {
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f},
    };
};

} // namespace mod
