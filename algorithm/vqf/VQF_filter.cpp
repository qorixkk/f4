/**
 * @file VQF_filter.cpp
 * @brief VQF（Versatile Quaternion-based Filter）6 轴姿态解算算法实现（纯 C++20）
 */

#include "VQF_filter.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace alg {

namespace {

using Real = VqfFilter::Real;
using Double = VqfFilter::Double;

constexpr float kEps = std::numeric_limits<float>::epsilon();
constexpr double kSqrt2 = 1.41421356237309504880;
constexpr float kRadToDeg = 180.0f / kPi;
constexpr float kDegToRad = kPi / 180.0f;

inline float square(float x) { return x * x; }
inline float maxVal(float a, float b) { return (a > b) ? a : b; }

/**
 * @brief 计算 n 维向量欧几里得范数
 */
Real vecNorm(const Real vec[], size_t n)
{
    Real s = 0.0f;
    for (size_t i = 0; i < n; ++i)
    {
        s += vec[i] * vec[i];
    }
    return std::sqrt(s);
}

/**
 * @brief 将 n 维向量原地单位化（模长小于机器精度时跳过，防止除零）
 */
void vecNormalize(Real vec[], size_t n)
{
    const Real norm = vecNorm(vec, n);
    if (norm < kEps)
    {
        return;
    }
    for (size_t i = 0; i < n; ++i)
    {
        vec[i] /= norm;
    }
}

/**
 * @brief 将 n 维向量逐分量限幅到 [min_val, max_val]
 */
void vecClip(Real vec[], size_t n, Real min_val, Real max_val)
{
    for (size_t i = 0; i < n; ++i)
    {
        if (vec[i] < min_val)
        {
            vec[i] = min_val;
        }
        else if (vec[i] > max_val)
        {
            vec[i] = max_val;
        }
    }
}

/**
 * @brief 四元数哈密顿乘法 out = q1 ⊗ q2（支持 out 与输入别名重叠）
 */
void quatMultiply(const Real q1[4], const Real q2[4], Real out[4])
{
    const Real w = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
    const Real x = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
    const Real y = q1[0] * q2[2] - q1[1] * q2[3] + q1[2] * q2[0] + q1[3] * q2[1];
    const Real z = q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1] + q1[3] * q2[0];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

/**
 * @brief 用单位四元数 q 旋转三维向量 v（out = q ⊗ [0, v] ⊗ q*）
 */
void quatRotate(const Real q[4], const Real v[3], Real out[3])
{
    const Real x = (1.0f - 2.0f * q[2] * q[2] - 2.0f * q[3] * q[3]) * v[0] +
                   2.0f * v[1] * (q[2] * q[1] - q[0] * q[3]) +
                   2.0f * v[2] * (q[0] * q[2] + q[3] * q[1]);
    const Real y = 2.0f * v[0] * (q[0] * q[3] + q[2] * q[1]) +
                   v[1] * (1.0f - 2.0f * q[1] * q[1] - 2.0f * q[3] * q[3]) +
                   2.0f * v[2] * (q[2] * q[3] - q[1] * q[0]);
    const Real z = 2.0f * v[0] * (q[3] * q[1] - q[0] * q[2]) +
                   2.0f * v[1] * (q[0] * q[1] + q[3] * q[2]) +
                   v[2] * (1.0f - 2.0f * q[1] * q[1] - 2.0f * q[2] * q[2]);
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

/**
 * @brief 按时间常数 tau 与采样周期 ts 生成双线性变换二阶巴特沃斯低通滤波器系数
 */
void filterCoeffs(Real tau, Real ts, Double out_b[3], Double out_a[2])
{
    const Double fc = (kSqrt2 / (2.0 * static_cast<Double>(kPi))) / static_cast<Double>(tau);
    const Double c = static_cast<Double>(
        std::tan(static_cast<float>(static_cast<Double>(kPi) * fc * static_cast<Double>(ts))));
    const Double d = c * c + kSqrt2 * c + 1.0;
    const Double b0 = (c * c) / d;
    out_b[0] = b0;
    out_b[1] = 2.0 * b0;
    out_b[2] = b0;
    out_a[0] = 2.0 * (c * c - 1.0) / d;
    out_a[1] = (1.0 - kSqrt2 * c + c * c) / d;
}

/**
 * @brief 计算二阶转置直接 II 型（TDF-II）滤波器在常值输入 x0 下的稳态初始状态
 */
void filterInitialState(Real x0, const Double b[3], const Double a[2], Double out[2])
{
    out[0] = static_cast<Double>(x0) * (1.0 - b[0]);
    out[1] = static_cast<Double>(x0) * (b[2] - a[1]);
}

/**
 * @brief 执行单步双精度内部状态的二阶 TDF-II IIR 滤波递推
 */
Real filterStep(Real x, const Double b[3], const Double a[2], Double state[2])
{
    const Double xd = static_cast<Double>(x);
    const Double y = b[0] * xd + state[0];
    state[0] = b[1] * xd - a[0] * y + state[1];
    state[1] = b[2] * xd - a[1] * y;
    return static_cast<Real>(y);
}

/**
 * @brief 向量级二阶巴特沃斯低通滤波：启动前 tau 秒内先用累计均值预热，随后无缝切换至 IIR 稳态递推
 */
void filterVec(const Real x[],
               size_t n,
               Real tau,
               Real ts,
               const Double b[3],
               const Double a[2],
               Double state[],
               Real out[])
{
    if (std::isnan(state[0]))
    {
        if (std::isnan(state[1]))
        {
            state[1] = 0.0;
            for (size_t i = 0; i < n; ++i)
            {
                state[2 + i] = 0.0;
            }
        }
        state[1] += 1.0;
        for (size_t i = 0; i < n; ++i)
        {
            state[2 + i] += static_cast<Double>(x[i]);
            out[i] = static_cast<Real>(state[2 + i] / state[1]);
        }
        if (state[1] * static_cast<Double>(ts) >= static_cast<Double>(tau))
        {
            for (size_t i = 0; i < n; ++i)
            {
                filterInitialState(out[i], b, a, state + 2 * i);
            }
        }
        return;
    }

    for (size_t i = 0; i < n; ++i)
    {
        out[i] = filterStep(x[i], b, a, state + 2 * i);
    }
}

/**
 * @brief 将 3×3 矩阵设为缩放单位阵 scale * I
 */
void matrix3SetToScaledIdentity(Real scale, Real out[9])
{
    std::memset(out, 0, 9 * sizeof(Real));
    out[0] = scale;
    out[4] = scale;
    out[8] = scale;
}

/**
 * @brief 3×3 矩阵乘法 out = in1 * in2（内部使用临时缓冲支持原地写回）
 */
void matrix3Multiply(const Real in1[9], const Real in2[9], Real out[9])
{
    Real tmp[9];
    tmp[0] = in1[0] * in2[0] + in1[1] * in2[3] + in1[2] * in2[6];
    tmp[1] = in1[0] * in2[1] + in1[1] * in2[4] + in1[2] * in2[7];
    tmp[2] = in1[0] * in2[2] + in1[1] * in2[5] + in1[2] * in2[8];
    tmp[3] = in1[3] * in2[0] + in1[4] * in2[3] + in1[5] * in2[6];
    tmp[4] = in1[3] * in2[1] + in1[4] * in2[4] + in1[5] * in2[7];
    tmp[5] = in1[3] * in2[2] + in1[4] * in2[5] + in1[5] * in2[8];
    tmp[6] = in1[6] * in2[0] + in1[7] * in2[3] + in1[8] * in2[6];
    tmp[7] = in1[6] * in2[1] + in1[7] * in2[4] + in1[8] * in2[7];
    tmp[8] = in1[6] * in2[2] + in1[7] * in2[5] + in1[8] * in2[8];
    std::memcpy(out, tmp, sizeof(tmp));
}

/**
 * @brief 3×3 矩阵转置乘法 out = in1^T * in2
 */
void matrix3MultiplyTpsFirst(const Real in1[9], const Real in2[9], Real out[9])
{
    Real tmp[9];
    tmp[0] = in1[0] * in2[0] + in1[3] * in2[3] + in1[6] * in2[6];
    tmp[1] = in1[0] * in2[1] + in1[3] * in2[4] + in1[6] * in2[7];
    tmp[2] = in1[0] * in2[2] + in1[3] * in2[5] + in1[6] * in2[8];
    tmp[3] = in1[1] * in2[0] + in1[4] * in2[3] + in1[7] * in2[6];
    tmp[4] = in1[1] * in2[1] + in1[4] * in2[4] + in1[7] * in2[7];
    tmp[5] = in1[1] * in2[2] + in1[4] * in2[5] + in1[7] * in2[8];
    tmp[6] = in1[2] * in2[0] + in1[5] * in2[3] + in1[8] * in2[6];
    tmp[7] = in1[2] * in2[1] + in1[5] * in2[4] + in1[8] * in2[7];
    tmp[8] = in1[2] * in2[2] + in1[5] * in2[5] + in1[8] * in2[8];
    std::memcpy(out, tmp, sizeof(tmp));
}

/**
 * @brief 3×3 矩阵转置乘法 out = in1 * in2^T
 */
void matrix3MultiplyTpsSecond(const Real in1[9], const Real in2[9], Real out[9])
{
    Real tmp[9];
    tmp[0] = in1[0] * in2[0] + in1[1] * in2[1] + in1[2] * in2[2];
    tmp[1] = in1[0] * in2[3] + in1[1] * in2[4] + in1[2] * in2[5];
    tmp[2] = in1[0] * in2[6] + in1[1] * in2[7] + in1[2] * in2[8];
    tmp[3] = in1[3] * in2[0] + in1[4] * in2[1] + in1[5] * in2[2];
    tmp[4] = in1[3] * in2[3] + in1[4] * in2[4] + in1[5] * in2[5];
    tmp[5] = in1[3] * in2[6] + in1[4] * in2[7] + in1[5] * in2[8];
    tmp[6] = in1[6] * in2[0] + in1[7] * in2[1] + in1[8] * in2[2];
    tmp[7] = in1[6] * in2[3] + in1[7] * in2[4] + in1[8] * in2[5];
    tmp[8] = in1[6] * in2[6] + in1[7] * in2[7] + in1[8] * in2[8];
    std::memcpy(out, tmp, sizeof(tmp));
}

/**
 * @brief 双精度伴随矩阵法求 3×3 矩阵逆（奇异时清零输出并返回 false）
 */
bool matrix3Inv(const Real in[9], Real out[9])
{
    const Double a = static_cast<Double>(in[4]) * in[8] - static_cast<Double>(in[5]) * in[7];
    const Double d = static_cast<Double>(in[2]) * in[7] - static_cast<Double>(in[1]) * in[8];
    const Double g = static_cast<Double>(in[1]) * in[5] - static_cast<Double>(in[2]) * in[4];
    const Double b = static_cast<Double>(in[5]) * in[6] - static_cast<Double>(in[3]) * in[8];
    const Double e = static_cast<Double>(in[0]) * in[8] - static_cast<Double>(in[2]) * in[6];
    const Double h = static_cast<Double>(in[2]) * in[3] - static_cast<Double>(in[0]) * in[5];
    const Double c = static_cast<Double>(in[3]) * in[7] - static_cast<Double>(in[4]) * in[6];
    const Double f = static_cast<Double>(in[1]) * in[6] - static_cast<Double>(in[0]) * in[7];
    const Double i = static_cast<Double>(in[0]) * in[4] - static_cast<Double>(in[1]) * in[3];
    const Double det = static_cast<Double>(in[0]) * a +
                       static_cast<Double>(in[1]) * b +
                       static_cast<Double>(in[2]) * c;
    if (det >= -static_cast<Double>(kEps) && det <= static_cast<Double>(kEps))
    {
        std::memset(out, 0, 9 * sizeof(Real));
        return false;
    }
    out[0] = static_cast<Real>(a / det);
    out[1] = static_cast<Real>(d / det);
    out[2] = static_cast<Real>(g / det);
    out[3] = static_cast<Real>(b / det);
    out[4] = static_cast<Real>(e / det);
    out[5] = static_cast<Real>(h / det);
    out[6] = static_cast<Real>(c / det);
    out[7] = static_cast<Real>(f / det);
    out[8] = static_cast<Real>(i / det);
    return true;
}

} // namespace

/**
 * @brief 使用默认参数与采样周期 dt 初始化 VQF 6 轴姿态解算器
 */
void VqfFilter::init(float dt)
{
    init(dt, Params{});
}

/**
 * @brief 使用自定义参数初始化 VQF：预计算巴特沃斯低通系数、零偏 KF 噪声方差并复位状态
 * @param dt     IMU 采样周期（s）
 * @param params VQF 算法参数（低通时间常数、静止检测阈值、零偏估计方差等）
 */
void VqfFilter::init(float dt, const Params &params)
{
    params_ = params;
    gyr_ts_ = dt;
    acc_ts_ = dt;

    filterCoeffs(params_.tau_acc, acc_ts_, acc_lp_b_, acc_lp_a_);
    bias_p0_ = square(params_.bias_sigma_init * 100.0f);
    bias_v_ = square(0.1f * 100.0f) * acc_ts_ / params_.bias_forgetting_time;

    const Real p_motion = square(params_.bias_sigma_motion * 100.0f);
    bias_motion_w_ = square(p_motion) / bias_v_ + p_motion;
    bias_vertical_w_ = bias_motion_w_ / maxVal(params_.bias_vertical_forgetting_factor, 1e-10f);

    const Real p_rest = square(params_.bias_sigma_rest * 100.0f);
    bias_rest_w_ = square(p_rest) / bias_v_ + p_rest;

    filterCoeffs(params_.rest_filter_tau, gyr_ts_, rest_gyr_lp_b_, rest_gyr_lp_a_);
    filterCoeffs(params_.rest_filter_tau, acc_ts_, rest_acc_lp_b_, rest_acc_lp_a_);

    gyr_quat_[0] = 1.0f;
    gyr_quat_[1] = 0.0f;
    gyr_quat_[2] = 0.0f;
    gyr_quat_[3] = 0.0f;

    acc_quat_[0] = 1.0f;
    acc_quat_[1] = 0.0f;
    acc_quat_[2] = 0.0f;
    acc_quat_[3] = 0.0f;

    rest_detected_ = false;
    std::memset(last_acc_lp_, 0, sizeof(last_acc_lp_));
    std::memset(bias_, 0, sizeof(bias_));
    matrix3SetToScaledIdentity(bias_p0_, bias_p_);

    /* 用 NaN 哨兵标记低通滤波器处于启动均值预热阶段 */
    const Double nan_d = std::numeric_limits<Double>::quiet_NaN();
    const Real nan_f = std::numeric_limits<Real>::quiet_NaN();

    for (size_t i = 0; i < 6; ++i)
    {
        acc_lp_state_[i] = nan_d;
        rest_gyr_lp_state_[i] = nan_d;
        rest_acc_lp_state_[i] = nan_d;
    }
    for (size_t i = 0; i < 18; ++i)
    {
        motion_bias_est_r_lp_state_[i] = nan_d;
    }
    for (size_t i = 0; i < 4; ++i)
    {
        motion_bias_est_bias_lp_state_[i] = nan_d;
    }
    for (size_t i = 0; i < 3; ++i)
    {
        rest_last_gyr_lp_[i] = nan_f;
        rest_last_acc_lp_[i] = 0.0f;
    }

    rest_last_squared_deviations_[0] = 0.0f;
    rest_last_squared_deviations_[1] = 0.0f;
    rest_t_ = 0.0f;

    pitch_ = 0.0f;
    roll_ = 0.0f;
    yaw_ = 0.0f;
    yaw_laps_ = 0.0f;
    last_yaw_ = 0.0f;
    yaw_total_angle_ = 0.0f;
}

/**
 * @brief 执行一拍 VQF 6 轴 IMU 融合更新（陀螺积分 + 惯性系重力低通倾角修正 + 运动/静止零偏 KF）
 * @param gx 陀螺仪 X 轴角速度（rad/s）
 * @param gy 陀螺仪 Y 轴角速度（rad/s）
 * @param gz 陀螺仪 Z 轴角速度（rad/s）
 * @param ax 加速度计 X 轴比力（m/s^2）
 * @param ay 加速度计 Y 轴比力（m/s^2）
 * @param az 加速度计 Z 轴比力（m/s^2）
 */
void VqfFilter::update(float gx, float gy, float gz, float ax, float ay, float az)
{
    const Real gyr[3] = {gx, gy, gz};
    const Real acc[3] = {ax, ay, az};

    /* 1. 陀螺仪静止检测与四元数积分 */
    if (params_.rest_bias_est_enabled)
    {
        filterVec(gyr, 3, params_.rest_filter_tau, gyr_ts_, rest_gyr_lp_b_, rest_gyr_lp_a_,
                  rest_gyr_lp_state_, rest_last_gyr_lp_);
        rest_last_squared_deviations_[0] =
            square(gyr[0] - rest_last_gyr_lp_[0]) +
            square(gyr[1] - rest_last_gyr_lp_[1]) +
            square(gyr[2] - rest_last_gyr_lp_[2]);

        const Real bias_clip_rad = params_.bias_clip * kDegToRad;
        if (rest_last_squared_deviations_[0] >= square(params_.rest_th_gyr * kDegToRad) ||
            std::fabs(rest_last_gyr_lp_[0]) > bias_clip_rad ||
            std::fabs(rest_last_gyr_lp_[1]) > bias_clip_rad ||
            std::fabs(rest_last_gyr_lp_[2]) > bias_clip_rad)
        {
            rest_t_ = 0.0f;
            rest_detected_ = false;
        }
    }

    const Real gyr_no_bias[3] = {gyr[0] - bias_[0], gyr[1] - bias_[1], gyr[2] - bias_[2]};
    const Real gyr_norm = vecNorm(gyr_no_bias, 3);
    const Real angle = gyr_norm * gyr_ts_;
    if (gyr_norm > kEps)
    {
        const Real c = std::cos(angle * 0.5f);
        const Real s = std::sin(angle * 0.5f) / gyr_norm;
        const Real gyr_step_quat[4] = {c, s * gyr_no_bias[0], s * gyr_no_bias[1], s * gyr_no_bias[2]};
        quatMultiply(gyr_quat_, gyr_step_quat, gyr_quat_);
        vecNormalize(gyr_quat_, 4);
    }

    /* 2. 加速度计静止检测与惯性系倾角修正 */
    if (acc[0] == 0.0f && acc[1] == 0.0f && acc[2] == 0.0f)
    {
        return;
    }

    if (params_.rest_bias_est_enabled)
    {
        filterVec(acc, 3, params_.rest_filter_tau, acc_ts_, rest_acc_lp_b_, rest_acc_lp_a_,
                  rest_acc_lp_state_, rest_last_acc_lp_);
        rest_last_squared_deviations_[1] =
            square(acc[0] - rest_last_acc_lp_[0]) +
            square(acc[1] - rest_last_acc_lp_[1]) +
            square(acc[2] - rest_last_acc_lp_[2]);

        if (rest_last_squared_deviations_[1] >= square(params_.rest_th_acc))
        {
            rest_t_ = 0.0f;
            rest_detected_ = false;
        }
        else
        {
            rest_t_ += acc_ts_;
            if (rest_t_ >= params_.rest_min_t)
            {
                rest_detected_ = true;
            }
        }
    }

    /* 将机体系比力旋转到近惯性系做低通以滤除线性运动加速度，再用最短弧四元数修正倾角 */
    Real acc_earth[3];
    quatRotate(gyr_quat_, acc, acc_earth);
    filterVec(acc_earth, 3, params_.tau_acc, acc_ts_, acc_lp_b_, acc_lp_a_, acc_lp_state_, last_acc_lp_);

    quatRotate(acc_quat_, last_acc_lp_, acc_earth);
    vecNormalize(acc_earth, 3);

    Real acc_corr_quat[4];
    const Real q_w = std::sqrt((acc_earth[2] + 1.0f) * 0.5f);
    if (q_w > 1e-6f)
    {
        acc_corr_quat[0] = q_w;
        acc_corr_quat[1] = 0.5f * acc_earth[1] / q_w;
        acc_corr_quat[2] = -0.5f * acc_earth[0] / q_w;
        acc_corr_quat[3] = 0.0f;
    }
    else
    {
        acc_corr_quat[0] = 0.0f;
        acc_corr_quat[1] = 1.0f;
        acc_corr_quat[2] = 0.0f;
        acc_corr_quat[3] = 0.0f;
    }
    quatMultiply(acc_corr_quat, acc_quat_, acc_quat_);
    vecNormalize(acc_quat_, 4);

    last_acc_corr_angular_rate_ = std::acos(acc_earth[2]) / acc_ts_;

    /* 3. 基于 3×3 卡尔曼滤波的陀螺仪零偏在线估计 */
    if (params_.motion_bias_est_enabled || params_.rest_bias_est_enabled)
    {
        const Real bias_clip_rad = params_.bias_clip * kDegToRad;
        Real acc_gyr_quat[4];
        Real r_mat[9];
        Real bias_lp[2];

        quatMultiply(acc_quat_, gyr_quat_, acc_gyr_quat);
        r_mat[0] = 1.0f - 2.0f * square(acc_gyr_quat[2]) - 2.0f * square(acc_gyr_quat[3]);
        r_mat[1] = 2.0f * (acc_gyr_quat[2] * acc_gyr_quat[1] - acc_gyr_quat[0] * acc_gyr_quat[3]);
        r_mat[2] = 2.0f * (acc_gyr_quat[0] * acc_gyr_quat[2] + acc_gyr_quat[3] * acc_gyr_quat[1]);
        r_mat[3] = 2.0f * (acc_gyr_quat[0] * acc_gyr_quat[3] + acc_gyr_quat[2] * acc_gyr_quat[1]);
        r_mat[4] = 1.0f - 2.0f * square(acc_gyr_quat[1]) - 2.0f * square(acc_gyr_quat[3]);
        r_mat[5] = 2.0f * (acc_gyr_quat[2] * acc_gyr_quat[3] - acc_gyr_quat[1] * acc_gyr_quat[0]);
        r_mat[6] = 2.0f * (acc_gyr_quat[3] * acc_gyr_quat[1] - acc_gyr_quat[0] * acc_gyr_quat[2]);
        r_mat[7] = 2.0f * (acc_gyr_quat[0] * acc_gyr_quat[1] + acc_gyr_quat[3] * acc_gyr_quat[2]);
        r_mat[8] = 1.0f - 2.0f * square(acc_gyr_quat[1]) - 2.0f * square(acc_gyr_quat[2]);

        bias_lp[0] = r_mat[0] * bias_[0] + r_mat[1] * bias_[1] + r_mat[2] * bias_[2];
        bias_lp[1] = r_mat[3] * bias_[0] + r_mat[4] * bias_[1] + r_mat[5] * bias_[2];

        filterVec(r_mat, 9, params_.tau_acc, acc_ts_, acc_lp_b_, acc_lp_a_,
                  motion_bias_est_r_lp_state_, r_mat);
        filterVec(bias_lp, 2, params_.tau_acc, acc_ts_, acc_lp_b_, acc_lp_a_,
                  motion_bias_est_bias_lp_state_, bias_lp);

        Real w[3];
        Real e[3];
        if (rest_detected_ && params_.rest_bias_est_enabled)
        {
            e[0] = rest_last_gyr_lp_[0] - bias_[0];
            e[1] = rest_last_gyr_lp_[1] - bias_[1];
            e[2] = rest_last_gyr_lp_[2] - bias_[2];
            matrix3SetToScaledIdentity(1.0f, r_mat);
            w[0] = bias_rest_w_;
            w[1] = bias_rest_w_;
            w[2] = bias_rest_w_;
        }
        else if (params_.motion_bias_est_enabled)
        {
            e[0] = -acc_earth[1] / acc_ts_ + bias_lp[0] -
                   r_mat[0] * bias_[0] - r_mat[1] * bias_[1] - r_mat[2] * bias_[2];
            e[1] = acc_earth[0] / acc_ts_ + bias_lp[1] -
                   r_mat[3] * bias_[0] - r_mat[4] * bias_[1] - r_mat[5] * bias_[2];
            e[2] = -r_mat[6] * bias_[0] - r_mat[7] * bias_[1] - r_mat[8] * bias_[2];
            w[0] = bias_motion_w_;
            w[1] = bias_motion_w_;
            w[2] = bias_vertical_w_;
        }
        else
        {
            w[0] = -1.0f;
            w[1] = -1.0f;
            w[2] = -1.0f;
        }

        if (bias_p_[0] < bias_p0_)
        {
            bias_p_[0] += bias_v_;
        }
        if (bias_p_[4] < bias_p0_)
        {
            bias_p_[4] += bias_v_;
        }
        if (bias_p_[8] < bias_p0_)
        {
            bias_p_[8] += bias_v_;
        }

        /* 4. 3×3 卡尔曼增益与后验零偏/协方差更新：K = P*R^T*(R*P*R^T + diag(w))^{-1} */
        if (w[0] >= 0.0f)
        {
            vecClip(e, 3, -bias_clip_rad, bias_clip_rad);
            Real k[9];
            matrix3MultiplyTpsSecond(bias_p_, r_mat, k);
            matrix3Multiply(r_mat, k, k);
            k[0] += w[0];
            k[4] += w[1];
            k[8] += w[2];
            matrix3Inv(k, k);
            matrix3MultiplyTpsFirst(r_mat, k, k);
            matrix3Multiply(bias_p_, k, k);

            bias_[0] += k[0] * e[0] + k[1] * e[1] + k[2] * e[2];
            bias_[1] += k[3] * e[0] + k[4] * e[1] + k[5] * e[2];
            bias_[2] += k[6] * e[0] + k[7] * e[1] + k[8] * e[2];

            matrix3Multiply(k, r_mat, k);
            matrix3Multiply(k, bias_p_, k);
            for (size_t i = 0; i < 9; ++i)
            {
                bias_p_[i] -= k[i];
            }

            vecClip(bias_, 3, -bias_clip_rad, bias_clip_rad);
        }
    }
}

/**
 * @brief 合成最终 6 轴姿态四元数 q = acc_quat ⊗ gyr_quat，并解算欧拉角与多圈连续偏航角
 */
void VqfFilter::output()
{
    quatMultiply(acc_quat_, gyr_quat_, q_);

    const float q0 = q_[0];
    const float q1 = q_[1];
    const float q2 = q_[2];
    const float q3 = q_[3];

    /* 钳位 sin(pitch) 至 [-1, 1]，防止浮点舍入超出 asin 定义域产生 NaN */
    float sinp = 2.0f * (q0 * q2 - q1 * q3);
    if (sinp > 1.0f)
    {
        sinp = 1.0f;
    }
    if (sinp < -1.0f)
    {
        sinp = -1.0f;
    }

    pitch_ = std::asin(sinp) * kRadToDeg;
    roll_ = std::atan2(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * kRadToDeg;
    yaw_ = std::atan2(2.0f * (q1 * q2 + q0 * q3), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * kRadToDeg;

    float yaw_diff = yaw_ - last_yaw_;
    if (yaw_diff > 180.0f)
    {
        yaw_diff -= 360.0f;
        yaw_laps_ -= 1.0f;
    }
    else if (yaw_diff < -180.0f)
    {
        yaw_diff += 360.0f;
        yaw_laps_ += 1.0f;
    }
    yaw_total_angle_ += yaw_diff;
    last_yaw_ = yaw_;
}

} // namespace alg
