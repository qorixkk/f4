/**
 * @file VQF_filter.hpp
 * @brief VQF（Versatile Quaternion-based Filter）6 轴 IMU 姿态解算算法（纯 C++20）
 *
 * 源自 Laidig & Seel 提出的 VQF 开源姿态估计算法（6D 无磁力计模式）：
 *   1. 解耦设计：陀螺仪纯积分四元数 gyr_quat 与加速度计倾角修正四元数 acc_quat 分离；
 *   2. 惯性系低通滤波：在陀螺仪积分坐标系下对加速度做二阶巴特沃斯低通滤波，
 *      有效滤除载体线加速度干扰且不引入旋转相位滞后；
 *   3. 静止检测 + 运动零偏估计：通过 3×3 卡尔曼滤波器在线估计三轴陀螺仪零偏；
 *   4. 纯静态内存，无动态 malloc，支持多实例。
 */

#pragma once

#include "alg_common.hpp"

#include <cstddef>
#include <cstdint>

namespace alg {

class VqfFilter {
public:
    using Real = float;
    using Double = double;

    /** @brief VQF 可配置参数集 */
    struct Params {
        Real tau_acc = 3.0f;                        /**< 加速度计倾角修正低通滤波时间常数（s） */
        bool motion_bias_est_enabled = true;        /**< 是否启用运动状态下的陀螺仪零偏估计 */
        bool rest_bias_est_enabled = true;          /**< 是否启用静止检测与静止零偏估计 */
        Real bias_sigma_init = 0.5f;                /**< 零偏初始不确定度标准差（deg/s） */
        Real bias_forgetting_time = 100.0f;         /**< 零偏遗忘时间常数（s） */
        Real bias_clip = 2.0f;                      /**< 陀螺仪零偏最大允许幅值（deg/s） */
        Real bias_sigma_motion = 0.1f;              /**< 运动零偏估计观测噪声标准差（deg/s） */
        Real bias_vertical_forgetting_factor = 0.0001f; /**< 运动状态下垂直轴零偏遗忘因子 */
        Real bias_sigma_rest = 0.03f;               /**< 静止零偏估计观测噪声标准差（deg/s） */
        Real rest_min_t = 1.5f;                     /**< 判定进入静止状态的最短持续时间（s） */
        Real rest_filter_tau = 0.5f;                /**< 静止检测用二阶低通滤波时间常数（s） */
        Real rest_th_gyr = 2.0f;                    /**< 静止检测陀螺仪波动阈值（deg/s） */
        Real rest_th_acc = 0.5f;                    /**< 静止检测加速度计波动阈值（m/s^2） */
    };

    VqfFilter() = default;
    explicit VqfFilter(float dt) { init(dt); }

    /** @brief 使用默认参数初始化 VQF 滤波器 */
    void init(float dt);

    /** @brief 使用自定义参数初始化 VQF 滤波器 */
    void init(float dt, const Params &params);

    /**
     * @brief 输入一帧 6 轴 IMU 数据，执行陀螺仪积分、加速度计倾角修正与在线零偏估计
     * @param gx, gy, gz 陀螺仪三轴角速度（单位：rad/s）
     * @param ax, ay, az 加速度计三轴加速度（单位：m/s^2）
     */
    void update(float gx, float gy, float gz, float ax, float ay, float az);

    /** @brief 合成最终 6D 姿态四元数 q，反解欧拉角（度）并更新多圈累计偏航角 */
    void output();

    /* ======================= 只读状态与输出查询 ======================= */

    const float *q() const { return q_; }
    const Real *gyrQuat() const { return gyr_quat_; }
    const Real *accQuat() const { return acc_quat_; }
    const Real *bias() const { return bias_; }
    bool restDetected() const { return rest_detected_; }

    float pitch() const { return pitch_; }
    float roll() const { return roll_; }
    float yaw() const { return yaw_; }
    float yawTotalAngle() const { return yaw_total_angle_; }
    float yawLaps() const { return yaw_laps_; }
    Real lastAccCorrAngularRate() const { return last_acc_corr_angular_rate_; }

private:
    /* 参数 */
    Params params_{};

    /* 预计算系数 */
    Real gyr_ts_ = 0.0f;
    Real acc_ts_ = 0.0f;
    Double acc_lp_b_[3] = {};
    Double acc_lp_a_[2] = {};
    Real bias_p0_ = 0.0f;
    Real bias_v_ = 0.0f;
    Real bias_motion_w_ = 0.0f;
    Real bias_vertical_w_ = 0.0f;
    Real bias_rest_w_ = 0.0f;
    Double rest_gyr_lp_b_[3] = {};
    Double rest_gyr_lp_a_[2] = {};
    Double rest_acc_lp_b_[3] = {};
    Double rest_acc_lp_a_[2] = {};

    /* 内部状态 */
    Real gyr_quat_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    Real acc_quat_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    bool rest_detected_ = false;
    Real last_acc_lp_[3] = {};
    Double acc_lp_state_[6] = {};
    Real last_acc_corr_angular_rate_ = 0.0f;
    Real bias_[3] = {};
    Real bias_p_[9] = {};
    Double motion_bias_est_r_lp_state_[18] = {};
    Double motion_bias_est_bias_lp_state_[4] = {};
    Real rest_last_squared_deviations_[2] = {};
    Real rest_t_ = 0.0f;
    Real rest_last_gyr_lp_[3] = {};
    Double rest_gyr_lp_state_[6] = {};
    Real rest_last_acc_lp_[3] = {};
    Double rest_acc_lp_state_[6] = {};

    /* 输出 */
    float q_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float pitch_ = 0.0f;
    float roll_ = 0.0f;
    float yaw_ = 0.0f;
    float yaw_laps_ = 0.0f;
    float last_yaw_ = 0.0f;
    float yaw_total_angle_ = 0.0f;
    float r_mat_[3][3] = {};
};

} // namespace alg
