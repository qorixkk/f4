/**
 * @file QuaternionEKF.hpp
 * @brief 带陀螺仪零偏在线估计与卡方检验的四元数扩展卡尔曼滤波（QEKF）姿态解算（纯 C++20）
 *
 * 基于 alg::KalmanFilter 实现 6 维状态（四元数 q0~q3 + 陀螺仪 X/Y 轴零偏）的 IMU 姿态融合：
 *   - 状态向量 x = [q0, q1, q2, q3, bgx, bgy]^T（6 维）
 *   - 观测向量 z = 单位化后的加速度计重力方向向量 [ax, ay, az]^T（3 维）
 *   - 集成渐消记忆滤波、卡方检验（抗线性加速度/撞击干扰）、自适应增益缩放与发散保护。
 */

#pragma once

#include "kalman_filter.hpp"
#include "user_lib.hpp"

#include <cstdint>

namespace alg {

class QuaternionEkf {
public:
    QuaternionEkf() = default;

    /**
     * @brief 初始化四元数 EKF 姿态解算器
     * @param init_quaternion 初始姿态四元数数组 [q0, q1, q2, q3]
     * @param process_noise1  四元数过程噪声 Q1（典型参考值：10.0f）
     * @param process_noise2  陀螺仪零偏过程噪声 Q2（典型参考值：0.001f）
     * @param measure_noise   加速度计量测噪声 R（典型参考值：1000000.0f）
     * @param lambda          零偏方差渐消因子（典型参考值：0.9996f，超过 1 自动钳位到 1）
     * @param lpf             加速度计一阶低通滤波时间常数（典型参考值：0.0f 或 0.0085f）
     */
    void init(const float init_quaternion[4],
              float process_noise1,
              float process_noise2,
              float measure_noise,
              float lambda,
              float lpf);

    /**
     * @brief 执行一次四元数 EKF 姿态更新与欧拉角反解
     * @param gx, gy, gz 陀螺仪三轴原始角速度（单位：rad/s）
     * @param ax, ay, az 加速度计三轴原始加速度（单位：m/s^2）
     * @param dt         距离上次更新的时间间隔（单位：s）
     */
    void update(float gx, float gy, float gz, float ax, float ay, float az, float dt);

    /* ======================= 只读状态查询 ======================= */

    bool initialized() const { return initialized_; }
    bool converged() const { return converge_flag_; }
    bool stable() const { return stable_flag_; }
    uint64_t errorCount() const { return error_count_; }
    uint64_t updateCount() const { return update_count_; }

    const float *q() const { return q_; }
    const float *gyroBias() const { return gyro_bias_; }
    const float *gyro() const { return gyro_; }
    const float *accel() const { return accel_; }

    float roll() const { return roll_; }
    float pitch() const { return pitch_; }
    float yaw() const { return yaw_; }
    float yawTotalAngle() const { return yaw_total_angle_; }
    int16_t yawRoundCount() const { return yaw_round_count_; }

    float gyroNorm() const { return gyro_norm_; }
    float accelNorm() const { return accl_norm_; }
    float chiSquare() const { return chi_square_data_[0]; }
    float adaptiveGainScale() const { return adaptive_gain_scale_; }

    const float *debugP() const { return debug_p_; }
    const float *debugK() const { return debug_k_; }
    const float *debugH() const { return debug_h_; }

private:
    static float invSqrt(float x);
    static void onObserve(KalmanFilter &kf, void *ctx);
    static void onFLinearizationPFading(KalmanFilter &kf, void *ctx);
    static void onSetH(KalmanFilter &kf, void *ctx);
    static void onXhatUpdate(KalmanFilter &kf, void *ctx);

    void observe(KalmanFilter &kf);
    void fLinearizationPFading(KalmanFilter &kf);
    void setH(KalmanFilter &kf);
    void xhatUpdate(KalmanFilter &kf);

    bool initialized_ = false;
    KalmanFilter kf_{};
    bool converge_flag_ = false;
    bool stable_flag_ = false;
    uint64_t error_count_ = 0;
    uint64_t update_count_ = 0;

    float q_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float gyro_bias_[3] = {0.0f, 0.0f, 0.0f};
    float gyro_[3] = {0.0f, 0.0f, 0.0f};
    float accel_[3] = {0.0f, 0.0f, 0.0f};
    float orientation_cosine_[3] = {0.0f, 0.0f, 0.0f};

    float acc_lpf_coef_ = 0.0f;
    float gyro_norm_ = 0.0f;
    float accl_norm_ = 0.0f;
    float adaptive_gain_scale_ = 1.0f;

    float roll_ = 0.0f;
    float pitch_ = 0.0f;
    float yaw_ = 0.0f;
    float yaw_total_angle_ = 0.0f;

    float q1_ = 0.0f;
    float q2_ = 0.0f;
    float r_ = 0.0f;
    float dt_ = 0.0f;

    Mat chi_square_{};
    float chi_square_data_[1] = {0.0f};
    float chi_square_test_threshold_ = 1e-8f;
    float lambda_ = 1.0f;

    int16_t yaw_round_count_ = 0;
    float yaw_angle_last_ = 0.0f;

    /* 调试观测镜像缓冲 */
    float debug_p_[36] = {};
    float debug_k_[18] = {};
    float debug_h_[18] = {};
};

} // namespace alg
