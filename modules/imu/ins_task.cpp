/**
 * @file ins_task.cpp
 * @brief 惯性导航（INS）姿态解算与 IMU 恒温控制任务实现，支持 VQF 与四元数 EKF 算法
 */
#include "ins_task.hpp"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "general_def.hpp"
#include "spi.h"
#include "tim.h"
#include "user_lib.hpp"

#include <cmath>
#include <cstring>

namespace mod {

namespace {

constexpr std::size_t kX = 0;
constexpr std::size_t kY = 1;
constexpr std::size_t kZ = 2;

constexpr float kXb[3] = {1.0f, 0.0f, 0.0f};
constexpr float kYb[3] = {0.0f, 1.0f, 0.0f};
constexpr float kZb[3] = {0.0f, 0.0f, 1.0f};
constexpr float kGravityEarth[3] = {0.0f, 0.0f, 9.81f};

// TIM10 时钟 168 MHz，预分频 167（1 MHz 计数），周期 5000 - 1（5 ms）
constexpr float kHeatPwmPeriodSec = 0.005f;
constexpr float kHeatPwmPeriodTicks = 5000.0f;

} // namespace

/**
 * @brief 获取全局唯一 INS 单例引用
 */
Ins &Ins::instance() noexcept
{
    static Ins s_instance;
    return s_instance;
}

/**
 * @brief 执行 IMU 加热电阻 PID 闭环恒温控制，输出占空比至 TIM10_CH1
 */
void Ins::temperatureControl()
{
    const float out = temp_ctrl_.calculate(ref_temp_, bmi088_.data().temperature);
    const float pwm = alg::floatConstrain(
        static_cast<float>(alg::floatRounding(out)),
        0.0f,
        kHeatPwmPeriodTicks);
    heat_pwm_.setDutyRatio(pwm / kHeatPwmPeriodTicks);
}

/**
 * @brief 采集 100 帧静止加速度计均值并构造初始姿态四元数（对齐重力方向，Yaw 置 0）
 */
void Ins::initQuaternion(float init_q4[4])
{
    float acc_init[3] = {0.0f, 0.0f, 0.0f};
    constexpr float kGravityNorm[3] = {0.0f, 0.0f, 1.0f};
    float axis_rot[3] = {0.0f, 0.0f, 0.0f};

    // 累加 100 次加速度计采样以平滑噪声，初始化横滚与俯仰角
    for (uint8_t i = 0; i < 100; ++i)
    {
        bmi088_.read();
        const ImuData &imu = bmi088_.data();
        acc_init[kX] += imu.accel[kX];
        acc_init[kY] += imu.accel[kY];
        acc_init[kZ] += imu.accel[kZ];
        bsp::Dwt::delay(0.001f);
    }

    for (std::size_t i = 0; i < 3; ++i)
    {
        acc_init[i] /= 100.0f;
    }

    // 通过实测重力单位向量与大地 Z 轴的夹角及叉乘旋转轴生成四元数
    alg::norm3d(acc_init);
    const float dot_val = alg::floatConstrain(alg::dot3d(acc_init, kGravityNorm), -1.0f, 1.0f);
    const float angle = std::acos(dot_val);
    alg::cross3d(acc_init, kGravityNorm, axis_rot);
    alg::norm3d(axis_rot);

    init_q4[0] = std::cos(angle * 0.5f);
    init_q4[1] = axis_rot[kX] * std::sin(angle * 0.5f);
    init_q4[2] = axis_rot[kY] * std::sin(angle * 0.5f);
    init_q4[3] = 0.0f;
}

/**
 * @brief 初始化 INS 模块：配置加热 PWM、BMI088 传感器、姿态滤波器（VQF/EKF）及温控 PID
 */
const AttitudeData &Ins::init(InsAlgorithm algorithm)
{
    if (initialized_)
    {
        return attitude_;
    }

    initialized_ = true;
    algorithm_ = algorithm;

    bsp::PwmChannel::Config pwm_cfg{};
    pwm_cfg.htim = &htim10;
    pwm_cfg.channel = TIM_CHANNEL_1;
    pwm_cfg.period = kHeatPwmPeriodSec;
    pwm_cfg.duty_ratio = 0.0f;
    heat_pwm_.init(pwm_cfg);

    // 阻塞重试直至 BMI088 初始化及上电标定成功
    while (bmi088_.init(&hspi1, true) != Bmi088Error::NoError)
    {
    }

    mount_param_.scale[kX] = 1.0f;
    mount_param_.scale[kY] = 1.0f;
    mount_param_.scale[kZ] = 1.0f;
    mount_param_.yaw = 0.0f;
    mount_param_.pitch = 0.0f;
    mount_param_.roll = 0.0f;
    mount_param_.dirty = true;

    float init_quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    initQuaternion(init_quaternion);

    const float task_dt = static_cast<float>(kTaskPeriodMs) * 0.001f;
    if (algorithm_ == InsAlgorithm::Vqf)
    {
        vqf_.init(task_dt);
        std::memcpy(q_, vqf_.q(), sizeof(q_));
        attitude_.yaw = vqf_.yaw();
        attitude_.pitch = vqf_.pitch();
        attitude_.roll = vqf_.roll();
        attitude_.yaw_total_angle = vqf_.yawTotalAngle();
    }
    else
    {
        ekf_.init(init_quaternion, 10.0f, 0.001f, 1000000.0f, 0.9996f, 0.0f);
        std::memcpy(q_, ekf_.q(), sizeof(q_));
        attitude_.yaw = ekf_.yaw();
        attitude_.pitch = ekf_.pitch();
        attitude_.roll = ekf_.roll();
        attitude_.yaw_total_angle = ekf_.yawTotalAngle();
    }

    alg::Pid::Config pid_cfg{};
    pid_cfg.k_p = 1000.0f;
    pid_cfg.k_i = 20.0f;
    pid_cfg.k_d = 0.0f;
    pid_cfg.i_out_max = 300.0f;
    pid_cfg.out_max = 2000.0f;
    pid_cfg.d_t = task_dt;
    pid_cfg.dead_zone = 0.0f;
    temp_ctrl_.init(pid_cfg);

    accel_lpf_ = kDefaultAccelLpf;
    bsp::Dwt::getDeltaT(&dwt_count_);

    return attitude_;
}

/**
 * @brief INS 1 kHz 周期任务：读取 IMU、更新姿态解算、剔除重力分量并按 500 Hz 调度恒温控制
 */
void Ins::task()
{
    dt_ = bsp::Dwt::getDeltaT(&dwt_count_);
    elapsed_time_ += dt_;

    // 1 kHz 姿态解算更新
    bmi088_.read();
    const ImuData &imu = bmi088_.data();

    attitude_.accel[kX] = imu.accel[kX];
    attitude_.accel[kY] = imu.accel[kY];
    attitude_.accel[kZ] = imu.accel[kZ];
    attitude_.gyro[kX] = imu.gyro[kX];
    attitude_.gyro[kY] = imu.gyro[kY];
    attitude_.gyro[kZ] = imu.gyro[kZ];

    if (algorithm_ == InsAlgorithm::Vqf)
    {
        vqf_.update(attitude_.gyro[kX], attitude_.gyro[kY], attitude_.gyro[kZ],
                    attitude_.accel[kX], attitude_.accel[kY], attitude_.accel[kZ]);
        vqf_.output();

        std::memcpy(q_, vqf_.q(), sizeof(q_));
        attitude_.yaw = vqf_.yaw();
        attitude_.pitch = vqf_.pitch();
        attitude_.roll = vqf_.roll();
        attitude_.yaw_total_angle = vqf_.yawTotalAngle();
    }
    else
    {
        ekf_.update(attitude_.gyro[kX], attitude_.gyro[kY], attitude_.gyro[kZ],
                    attitude_.accel[kX], attitude_.accel[kY], attitude_.accel[kZ],
                    dt_);

        std::memcpy(q_, ekf_.q(), sizeof(q_));
        attitude_.yaw = ekf_.yaw();
        attitude_.pitch = ekf_.pitch();
        attitude_.roll = ekf_.roll();
        attitude_.yaw_total_angle = ekf_.yawTotalAngle();
    }

    // 将机体坐标系基向量投影至大地（导航）坐标系
    bodyFrameToEarthFrame(kXb, xn_, q_);
    bodyFrameToEarthFrame(kYb, yn_, q_);
    bodyFrameToEarthFrame(kZb, zn_, q_);

    // 将重力矢量投影至机体系并扣除，再经一阶低通滤波得到机体系与大地系线加速度
    float gravity_b[3] = {0.0f, 0.0f, 0.0f};
    earthFrameToBodyFrame(kGravityEarth, gravity_b, q_);
    const float denom = accel_lpf_ + dt_;
    if (denom > 0.0f)
    {
        for (std::size_t i = 0; i < 3; ++i)
        {
            motion_accel_b_[i] =
                (attitude_.accel[i] - gravity_b[i]) * dt_ / denom +
                motion_accel_b_[i] * accel_lpf_ / denom;
        }
    }
    bodyFrameToEarthFrame(motion_accel_b_, motion_accel_n_, q_);

    if (attitude_cb_ != nullptr)
    {
        attitude_cb_(attitude_.yaw, attitude_.pitch, attitude_.roll);
    }

    // 500 Hz（每两拍一次）执行 IMU 恒温 PID 控制
    if ((task_count_ % 2U) == 0U)
    {
        temperatureControl();
    }

    ++task_count_;
}

/**
 * @brief 使用当前姿态四元数将向量从机体坐标系旋转至大地坐标系
 */
void Ins::bodyFrameToEarthFrame(const float *vec_bf, float *vec_ef, const float *q) noexcept
{
    vec_ef[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vec_bf[0] +
                        (q[1] * q[2] - q[0] * q[3]) * vec_bf[1] +
                        (q[1] * q[3] + q[0] * q[2]) * vec_bf[2]);

    vec_ef[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vec_bf[0] +
                        (0.5f - q[1] * q[1] - q[3] * q[3]) * vec_bf[1] +
                        (q[2] * q[3] - q[0] * q[1]) * vec_bf[2]);

    vec_ef[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vec_bf[0] +
                        (q[2] * q[3] + q[0] * q[1]) * vec_bf[1] +
                        (0.5f - q[1] * q[1] - q[2] * q[2]) * vec_bf[2]);
}

/**
 * @brief 使用当前姿态四元数将向量从大地坐标系旋转至机体坐标系
 */
void Ins::earthFrameToBodyFrame(const float *vec_ef, float *vec_bf, const float *q) noexcept
{
    vec_bf[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vec_ef[0] +
                        (q[1] * q[2] + q[0] * q[3]) * vec_ef[1] +
                        (q[1] * q[3] - q[0] * q[2]) * vec_ef[2]);

    vec_bf[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vec_ef[0] +
                        (0.5f - q[1] * q[1] - q[3] * q[3]) * vec_ef[1] +
                        (q[2] * q[3] + q[0] * q[1]) * vec_ef[2]);

    vec_bf[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vec_ef[0] +
                        (q[2] * q[3] - q[0] * q[1]) * vec_ef[1] +
                        (0.5f - q[1] * q[1] - q[2] * q[2]) * vec_ef[2]);
}

/**
 * @brief 对 IMU 原始角速度与加速度施加安装欧拉角旋转与比例因子修正
 */
void Ins::applyMountCorrection(ImuMountParam &param, float gyro[3], float accel[3]) noexcept
{
    // 仅当安装角发生显著变化或脏标志置位时重算 3x3 旋转矩阵
    if (std::fabs(param.yaw - last_yaw_offset_) > 0.001f ||
        std::fabs(param.pitch - last_pitch_offset_) > 0.001f ||
        std::fabs(param.roll - last_roll_offset_) > 0.001f ||
        param.dirty)
    {
        const float cos_yaw = alg::cos(param.yaw * kDeg2Rad);
        const float cos_pitch = alg::cos(param.pitch * kDeg2Rad);
        const float cos_roll = alg::cos(param.roll * kDeg2Rad);
        const float sin_yaw = alg::sin(param.yaw * kDeg2Rad);
        const float sin_pitch = alg::sin(param.pitch * kDeg2Rad);
        const float sin_roll = alg::sin(param.roll * kDeg2Rad);

        // 旋转顺序：1. yaw (alpha)  2. pitch (beta)  3. roll (gamma)
        rot_c_[0][0] = cos_yaw * cos_roll + sin_yaw * sin_pitch * sin_roll;
        rot_c_[0][1] = cos_pitch * sin_yaw;
        rot_c_[0][2] = cos_yaw * sin_roll - cos_roll * sin_yaw * sin_pitch;
        rot_c_[1][0] = cos_yaw * sin_pitch * sin_roll - cos_roll * sin_yaw;
        rot_c_[1][1] = cos_yaw * cos_pitch;
        rot_c_[1][2] = -sin_yaw * sin_roll - cos_yaw * cos_roll * sin_pitch;
        rot_c_[2][0] = -cos_pitch * sin_roll;
        rot_c_[2][1] = sin_pitch;
        rot_c_[2][2] = cos_pitch * cos_roll;
        param.dirty = false;
    }

    const float gyro_temp[3] = {
        gyro[kX] * param.scale[kX],
        gyro[kY] * param.scale[kY],
        gyro[kZ] * param.scale[kZ],
    };

    gyro[kX] = rot_c_[0][0] * gyro_temp[kX] + rot_c_[0][1] * gyro_temp[kY] + rot_c_[0][2] * gyro_temp[kZ];
    gyro[kY] = rot_c_[1][0] * gyro_temp[kX] + rot_c_[1][1] * gyro_temp[kY] + rot_c_[1][2] * gyro_temp[kZ];
    gyro[kZ] = rot_c_[2][0] * gyro_temp[kX] + rot_c_[2][1] * gyro_temp[kY] + rot_c_[2][2] * gyro_temp[kZ];

    const float accel_temp[3] = {accel[kX], accel[kY], accel[kZ]};
    accel[kX] = rot_c_[0][0] * accel_temp[kX] + rot_c_[0][1] * accel_temp[kY] + rot_c_[0][2] * accel_temp[kZ];
    accel[kY] = rot_c_[1][0] * accel_temp[kX] + rot_c_[1][1] * accel_temp[kY] + rot_c_[1][2] * accel_temp[kZ];
    accel[kZ] = rot_c_[2][0] * accel_temp[kX] + rot_c_[2][1] * accel_temp[kY] + rot_c_[2][2] * accel_temp[kZ];

    last_yaw_offset_ = param.yaw;
    last_pitch_offset_ = param.pitch;
    last_roll_offset_ = param.roll;
}

/**
 * @brief 一阶龙格-库塔（欧拉法）四元数角速度积分更新
 */
void Ins::quaternionUpdate(float *q, float gx, float gy, float gz, float dt) noexcept
{
    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;

    const float qa = q[0];
    const float qb = q[1];
    const float qc = q[2];

    q[0] += (-qb * gx - qc * gy - q[3] * gz);
    q[1] += (qa * gx + qc * gz - q[3] * gy);
    q[2] += (qa * gy - qb * gz + q[3] * gx);
    q[3] += (qa * gz + qb * gy - qc * gx);
}

/**
 * @brief 将单位四元数转换为欧拉角（单位：度）
 */
void Ins::quaternionToEulerAngle(const float *q, float &yaw, float &pitch, float &roll) noexcept
{
    yaw = std::atan2(2.0f * (q[0] * q[3] + q[1] * q[2]),
                     2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f) * kRad2Deg;
    pitch = std::atan2(2.0f * (q[0] * q[1] + q[2] * q[3]),
                       2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f) * kRad2Deg;
    roll = std::asin(2.0f * (q[0] * q[2] - q[1] * q[3])) * kRad2Deg;
}

/**
 * @brief 将欧拉角（单位：度）转换为单位四元数
 */
void Ins::eulerAngleToQuaternion(float yaw, float pitch, float roll, float *q) noexcept
{
    yaw *= kDeg2Rad;
    pitch *= kDeg2Rad;
    roll *= kDeg2Rad;

    const float cos_pitch = alg::cos(pitch * 0.5f);
    const float cos_yaw = alg::cos(yaw * 0.5f);
    const float cos_roll = alg::cos(roll * 0.5f);
    const float sin_pitch = alg::sin(pitch * 0.5f);
    const float sin_yaw = alg::sin(yaw * 0.5f);
    const float sin_roll = alg::sin(roll * 0.5f);

    q[0] = cos_pitch * cos_roll * cos_yaw + sin_pitch * sin_roll * sin_yaw;
    q[1] = sin_pitch * cos_roll * cos_yaw - cos_pitch * sin_roll * sin_yaw;
    q[2] = sin_pitch * cos_roll * sin_yaw + cos_pitch * sin_roll * cos_yaw;
    q[3] = cos_pitch * cos_roll * sin_yaw - sin_pitch * sin_roll * cos_yaw;
}

} // namespace mod
