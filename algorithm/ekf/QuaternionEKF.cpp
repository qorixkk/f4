/**
 * @file QuaternionEKF.cpp
 * @brief 带陀螺仪零偏在线估计与卡方检验的四元数扩展卡尔曼滤波（QEKF）实现（纯 C++20）
 *
 * 加速度计一阶低通滤波器（LPF）离散化形式：
 *   y[k] = y[k-1] * a/(dt+a) + x[k] * dt/(dt+a)，其中 a = acc_lpf_coef_
 */

#include "QuaternionEKF.hpp"

#include <bit>
#include <cmath>
#include <cstring>

namespace alg {

namespace {

/* 状态转移矩阵 F 的 6×6 单位阵模板 */
constexpr float kInitF[36] = {
    1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f,
};

/* 初始协方差矩阵 P（四元数初始方差 1e5 快速收敛，零偏初始方差 100） */
constexpr float kInitP[36] = {
    100000.0f, 0.1f,      0.1f,      0.1f,      0.1f,   0.1f,
    0.1f,      100000.0f, 0.1f,      0.1f,      0.1f,   0.1f,
    0.1f,      0.1f,      100000.0f, 0.1f,      0.1f,   0.1f,
    0.1f,      0.1f,      0.1f,      100000.0f, 0.1f,   0.1f,
    0.1f,      0.1f,      0.1f,      0.1f,      100.0f, 0.1f,
    0.1f,      0.1f,      0.1f,      0.1f,      0.1f,   100.0f,
};

constexpr float kRadToDeg = 57.295779513f;

} // namespace

void QuaternionEkf::init(const float init_quaternion[4],
                         float process_noise1,
                         float process_noise2,
                         float measure_noise,
                         float lambda,
                         float lpf)
{
    initialized_ = true;
    q1_ = process_noise1;
    q2_ = process_noise2;
    r_ = measure_noise;
    chi_square_test_threshold_ = 1e-8f;
    converge_flag_ = false;
    stable_flag_ = false;
    error_count_ = 0;
    update_count_ = 0;
    lambda_ = (lambda > 1.0f) ? 1.0f : lambda;
    acc_lpf_coef_ = lpf;

    yaw_round_count_ = 0;
    yaw_angle_last_ = 0.0f;
    yaw_total_angle_ = 0.0f;

    kf_.init(6, 0, 3);
    matInit(&chi_square_, 1, 1, chi_square_data_);

    for (int i = 0; i < 4; ++i)
    {
        kf_.xhatData()[i] = init_quaternion[i];
        q_[i] = init_quaternion[i];
    }

    kf_.setUserContext(this);
    kf_.setUserFunc0(&QuaternionEkf::onObserve);
    kf_.setUserFunc1(&QuaternionEkf::onFLinearizationPFading);
    kf_.setUserFunc2(&QuaternionEkf::onSetH);
    kf_.setUserFunc3(&QuaternionEkf::onXhatUpdate);

    kf_.setSkipEq3(true);
    kf_.setSkipEq4(true);

    std::memcpy(kf_.fData(), kInitF, sizeof(kInitF));
    std::memcpy(kf_.pData(), kInitP, sizeof(kInitP));
    std::memcpy(debug_p_, kInitP, sizeof(kInitP));
}

void QuaternionEkf::update(float gx, float gy, float gz, float ax, float ay, float az, float dt)
{
    dt_ = dt;

    gyro_[0] = gx - gyro_bias_[0];
    gyro_[1] = gy - gyro_bias_[1];
    gyro_[2] = gz - gyro_bias_[2];

    const float halfgxdt = 0.5f * gyro_[0] * dt;
    const float halfgydt = 0.5f * gyro_[1] * dt;
    const float halfgzdt = 0.5f * gyro_[2] * dt;

    /* 每次 predict 前重置 F 为单位阵，填充左上角 4×4 四元数运动学子块 */
    std::memcpy(kf_.fData(), kInitF, sizeof(kInitF));
    float *f_data = kf_.fData();

    f_data[1] = -halfgxdt;
    f_data[2] = -halfgydt;
    f_data[3] = -halfgzdt;

    f_data[6] = halfgxdt;
    f_data[8] = halfgzdt;
    f_data[9] = -halfgydt;

    f_data[12] = halfgydt;
    f_data[13] = -halfgzdt;
    f_data[15] = halfgxdt;

    f_data[18] = halfgzdt;
    f_data[19] = halfgydt;
    f_data[20] = -halfgxdt;

    /* 加速度计一阶低通滤波平滑数据 */
    if (update_count_ == 0)
    {
        accel_[0] = ax;
        accel_[1] = ay;
        accel_[2] = az;
    }
    const float denom = dt_ + acc_lpf_coef_;
    const float alpha_prev = acc_lpf_coef_ / denom;
    const float alpha_curr = dt_ / denom;
    accel_[0] = accel_[0] * alpha_prev + ax * alpha_curr;
    accel_[1] = accel_[1] * alpha_prev + ay * alpha_curr;
    accel_[2] = accel_[2] * alpha_prev + az * alpha_curr;

    /* 单位化重力加速度量测向量 z */
    const float accel_inv_norm =
        invSqrt(accel_[0] * accel_[0] + accel_[1] * accel_[1] + accel_[2] * accel_[2]);
    for (uint8_t i = 0; i < 3; ++i)
    {
        kf_.measuredVector()[i] = accel_[i] * accel_inv_norm;
    }

    /* 载体运动稳定性判据 */
    gyro_norm_ = 1.0f / invSqrt(gyro_[0] * gyro_[0] + gyro_[1] * gyro_[1] + gyro_[2] * gyro_[2]);
    accl_norm_ = 1.0f / accel_inv_norm;
    stable_flag_ = (gyro_norm_ < 0.3f && accl_norm_ > (9.8f - 0.5f) && accl_norm_ < (9.8f + 0.5f));

    /* 更新过程噪声 Q 与量测噪声 R */
    float *q_data = kf_.qData();
    q_data[0] = q1_ * dt_;
    q_data[7] = q1_ * dt_;
    q_data[14] = q1_ * dt_;
    q_data[21] = q1_ * dt_;
    q_data[28] = q2_ * dt_;
    q_data[35] = q2_ * dt_;

    float *r_data = kf_.rData();
    r_data[0] = r_;
    r_data[4] = r_;
    r_data[8] = r_;

    /* 执行底层卡尔曼滤波更新 */
    kf_.update();

    /* 提取后验四元数与陀螺仪零偏 */
    const float *filtered = kf_.filteredValue();
    q_[0] = filtered[0];
    q_[1] = filtered[1];
    q_[2] = filtered[2];
    q_[3] = filtered[3];
    gyro_bias_[0] = filtered[4];
    gyro_bias_[1] = filtered[5];
    gyro_bias_[2] = 0.0f;

    /* 四元数反解欧拉角（度） */
    yaw_ = std::atan2(2.0f * (q_[0] * q_[3] + q_[1] * q_[2]),
                      2.0f * (q_[0] * q_[0] + q_[1] * q_[1]) - 1.0f) *
           kRadToDeg;
    pitch_ = std::atan2(2.0f * (q_[0] * q_[1] + q_[2] * q_[3]),
                        2.0f * (q_[0] * q_[0] + q_[3] * q_[3]) - 1.0f) *
             kRadToDeg;
    roll_ = std::asin(-2.0f * (q_[1] * q_[3] - q_[0] * q_[2])) * kRadToDeg;

    /* 多圈连续偏航角展开 */
    if (yaw_ - yaw_angle_last_ > 180.0f)
    {
        --yaw_round_count_;
    }
    else if (yaw_ - yaw_angle_last_ < -180.0f)
    {
        ++yaw_round_count_;
    }
    yaw_total_angle_ = 360.0f * static_cast<float>(yaw_round_count_) + yaw_;
    yaw_angle_last_ = yaw_;
    ++update_count_;
}

void QuaternionEkf::onObserve(KalmanFilter &kf, void *ctx)
{
    static_cast<QuaternionEkf *>(ctx)->observe(kf);
}

void QuaternionEkf::onFLinearizationPFading(KalmanFilter &kf, void *ctx)
{
    static_cast<QuaternionEkf *>(ctx)->fLinearizationPFading(kf);
}

void QuaternionEkf::onSetH(KalmanFilter &kf, void *ctx)
{
    static_cast<QuaternionEkf *>(ctx)->setH(kf);
}

void QuaternionEkf::onXhatUpdate(KalmanFilter &kf, void *ctx)
{
    static_cast<QuaternionEkf *>(ctx)->xhatUpdate(kf);
}

void QuaternionEkf::observe(KalmanFilter &kf)
{
    std::memcpy(debug_p_, kf.pData(), sizeof(debug_p_));
    std::memcpy(debug_k_, kf.kData(), sizeof(debug_k_));
    std::memcpy(debug_h_, kf.hData(), sizeof(debug_h_));
}

void QuaternionEkf::fLinearizationPFading(KalmanFilter &kf)
{
    float *xm = kf.xhatMinusData();
    const float q0 = xm[0];
    const float q1 = xm[1];
    const float q2 = xm[2];
    const float q3 = xm[3];

    /* 四元数先验归一化 */
    const float q_inv_norm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    for (uint8_t i = 0; i < 4; ++i)
    {
        xm[i] *= q_inv_norm;
    }

    /* 更新线性化后的状态转移矩阵 F 右上角 4×2 分块矩阵 */
    float *f_data = kf.fData();
    const float half_dt = dt_ * 0.5f;
    f_data[4] = q1 * half_dt;
    f_data[5] = q2 * half_dt;

    f_data[10] = -q0 * half_dt;
    f_data[11] = q3 * half_dt;

    f_data[16] = -q3 * half_dt;
    f_data[17] = -q0 * half_dt;

    f_data[22] = q2 * half_dt;
    f_data[23] = -q1 * half_dt;

    /* 渐消滤波，防止零偏协方差过度收敛，并限幅防发散 */
    float *p_data = kf.pData();
    p_data[28] /= lambda_;
    p_data[35] /= lambda_;

    if (p_data[28] > 10000.0f)
    {
        p_data[28] = 10000.0f;
    }
    if (p_data[35] > 10000.0f)
    {
        p_data[35] = 10000.0f;
    }
}

void QuaternionEkf::setH(KalmanFilter &kf)
{
    const float *xm = kf.xhatMinusData();
    const float double_q0 = 2.0f * xm[0];
    const float double_q1 = 2.0f * xm[1];
    const float double_q2 = 2.0f * xm[2];
    const float double_q3 = 2.0f * xm[3];

    float *h_data = kf.hData();
    std::memset(h_data, 0, sizeof(float) * kf.zSize() * kf.xhatSize());

    h_data[0] = -double_q2;
    h_data[1] = double_q3;
    h_data[2] = -double_q0;
    h_data[3] = double_q1;

    h_data[6] = double_q1;
    h_data[7] = double_q0;
    h_data[8] = double_q3;
    h_data[9] = double_q2;

    h_data[12] = double_q0;
    h_data[13] = -double_q1;
    h_data[14] = -double_q2;
    h_data[15] = double_q3;
}

void QuaternionEkf::xhatUpdate(KalmanFilter &kf)
{
    kf.setMatStatus(static_cast<int8_t>(matTranspose(&kf.H(), &kf.HT())));
    kf.tempMatrix().numRows = kf.H().numRows;
    kf.tempMatrix().numCols = kf.Pminus().numCols;
    kf.setMatStatus(static_cast<int8_t>(matMultiply(&kf.H(), &kf.Pminus(), &kf.tempMatrix())));
    kf.tempMatrix1().numRows = kf.tempMatrix().numRows;
    kf.tempMatrix1().numCols = kf.HT().numCols;
    kf.setMatStatus(static_cast<int8_t>(matMultiply(&kf.tempMatrix(), &kf.HT(), &kf.tempMatrix1())));
    kf.S().numRows = kf.R().numRows;
    kf.S().numCols = kf.R().numCols;
    kf.setMatStatus(static_cast<int8_t>(matAdd(&kf.tempMatrix1(), &kf.R(), &kf.S())));
    kf.setMatStatus(static_cast<int8_t>(matInverse(&kf.S(), &kf.tempMatrix1())));

    const float *xm = kf.xhatMinusData();
    const float q0 = xm[0];
    const float q1 = xm[1];
    const float q2 = xm[2];
    const float q3 = xm[3];

    kf.tempVector().numRows = kf.H().numRows;
    kf.tempVector().numCols = 1;
    float *tv = kf.tempVectorData();
    tv[0] = 2.0f * (q1 * q3 - q0 * q2);
    tv[1] = 2.0f * (q0 * q1 + q2 * q3);
    tv[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    for (uint8_t i = 0; i < 3; ++i)
    {
        orientation_cosine_[i] = std::acos(std::fabs(tv[i]));
    }

    kf.tempVector1().numRows = kf.z().numRows;
    kf.tempVector1().numCols = 1;
    kf.setMatStatus(static_cast<int8_t>(matSubtract(&kf.z(), &kf.tempVector(), &kf.tempVector1())));

    /* 卡方检验 */
    kf.tempMatrix().numRows = kf.tempVector1().numRows;
    kf.tempMatrix().numCols = 1;
    kf.setMatStatus(static_cast<int8_t>(matMultiply(&kf.tempMatrix1(), &kf.tempVector1(), &kf.tempMatrix())));
    kf.tempVector().numRows = 1;
    kf.tempVector().numCols = kf.tempVector1().numRows;
    kf.setMatStatus(static_cast<int8_t>(matTranspose(&kf.tempVector1(), &kf.tempVector())));
    kf.setMatStatus(static_cast<int8_t>(matMultiply(&kf.tempVector(), &kf.tempMatrix(), &chi_square_)));

    if (chi_square_data_[0] < 0.5f * chi_square_test_threshold_)
    {
        converge_flag_ = true;
    }

    if (chi_square_data_[0] > chi_square_test_threshold_ && converge_flag_)
    {
        if (stable_flag_)
        {
            ++error_count_;
        }
        else
        {
            error_count_ = 0;
        }

        if (error_count_ > 50)
        {
            /* 滤波器发散，重新允许量测更新 */
            converge_flag_ = false;
            kf.setSkipEq5(false);
        }
        else
        {
            /* 残差未通过卡方检验，仅保留先验预测 */
            std::memcpy(kf.xhatData(), kf.xhatMinusData(), sizeof(float) * kf.xhatSize());
            std::memcpy(kf.pData(), kf.pMinusData(), sizeof(float) * kf.xhatSize() * kf.xhatSize());
            kf.setSkipEq5(true);
            return;
        }
    }
    else
    {
        if (chi_square_data_[0] > 0.1f * chi_square_test_threshold_ && converge_flag_)
        {
            adaptive_gain_scale_ = (chi_square_test_threshold_ - chi_square_data_[0]) /
                                   (0.9f * chi_square_test_threshold_);
        }
        else
        {
            adaptive_gain_scale_ = 1.0f;
        }
        error_count_ = 0;
        kf.setSkipEq5(false);
    }

    /* 计算卡尔曼增益 K */
    kf.tempMatrix().numRows = kf.Pminus().numRows;
    kf.tempMatrix().numCols = kf.HT().numCols;
    kf.setMatStatus(static_cast<int8_t>(matMultiply(&kf.Pminus(), &kf.HT(), &kf.tempMatrix())));
    kf.setMatStatus(static_cast<int8_t>(matMultiply(&kf.tempMatrix(), &kf.tempMatrix1(), &kf.K())));

    /* 应用自适应增益缩放与轴向可观性缩放 */
    float *k_data = kf.kData();
    const uint16_t k_len = static_cast<uint16_t>(kf.K().numRows * kf.K().numCols);
    for (uint16_t i = 0; i < k_len; ++i)
    {
        k_data[i] *= adaptive_gain_scale_;
    }
    for (uint8_t i = 4; i < 6; ++i)
    {
        for (uint8_t j = 0; j < 3; ++j)
        {
            k_data[i * 3 + j] *= orientation_cosine_[i - 4] / 1.5707963f;
        }
    }

    kf.tempVector().numRows = kf.K().numRows;
    kf.tempVector().numCols = 1;
    kf.setMatStatus(static_cast<int8_t>(matMultiply(&kf.K(), &kf.tempVector1(), &kf.tempVector())));

    /* 零偏修正限幅 */
    if (converge_flag_)
    {
        const float bias_limit = 1e-2f * dt_;
        for (uint8_t i = 4; i < 6; ++i)
        {
            if (kf.tempVector().pData[i] > bias_limit)
            {
                kf.tempVector().pData[i] = bias_limit;
            }
            if (kf.tempVector().pData[i] < -bias_limit)
            {
                kf.tempVector().pData[i] = -bias_limit;
            }
        }
    }

    /* 不修正 yaw 轴数据 */
    kf.tempVector().pData[3] = 0.0f;
    kf.setMatStatus(static_cast<int8_t>(matAdd(&kf.xhatMinus(), &kf.tempVector(), &kf.xhat())));
}

float QuaternionEkf::invSqrt(float x)
{
    const float halfx = 0.5f * x;
    int32_t i = std::bit_cast<int32_t>(x);
    i = 0x5f375a86 - (i >> 1);
    float y = std::bit_cast<float>(i);
    y = y * (1.5f - (halfx * y * y));
    return y;
}

} // namespace alg
