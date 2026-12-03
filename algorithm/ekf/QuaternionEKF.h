/**
 ******************************************************************************
 * @file    QuaternionEKF.h
 * @author  Wang Hongxi
 * @version V1.2.0
 * @date    2022/3/8
 * @brief   带陀螺仪零偏在线估计与卡方检验的四元数扩展卡尔曼滤波（QEKF）姿态解算头文件
 ******************************************************************************
 * @attention
 *  本模块基于 kalman_filter 框架实现 6 维状态（四元数 q0~q3 + 陀螺仪 X/Y 轴零偏）的
 *  IMU 姿态融合算法：
 *  - 状态向量 x = [q0, q1, q2, q3, bgx, bgy]^T（6 维）
 *  - 观测向量 z = 单位化后的加速度计重力方向向量 [ax, ay, az]^T（3 维）
 *  - 集成渐消记忆滤波、卡方检验（抗线性加速度/撞击干扰）、自适应增益缩放与发散保护。
 ******************************************************************************
 */
#ifndef _QUAT_EKF_H
#define _QUAT_EKF_H
#include "kalman_filter.h"

/* 布尔常量定义 */
#ifndef TRUE
#define TRUE 1 /**< 布尔真 */
#endif

#ifndef FALSE
#define FALSE 0 /**< 布尔假 */
#endif

/**
 * @brief 四元数扩展卡尔曼滤波（QEKF）惯性导航实例结构体
 */
typedef struct
{
    uint8_t Initialized;              /**< 初始化完成标志位（1: 已初始化） */
    KalmanFilter_t IMU_QuaternionEKF; /**< 底层通用卡尔曼滤波器对象（6 维状态，3 维观测） */
    uint8_t ConvergeFlag;             /**< 滤波器收敛标志位（卡方值低于 0.5 倍阈值后置 1） */
    uint8_t StableFlag;               /**< 载体静止/运动平稳标志位（角速度小且合加速度接近 1g 时置 1） */
    uint64_t ErrorCount;              /**< 静止状态下连续未通过卡方检验的计数（>50 判定为发散） */
    uint64_t UpdateCount;             /**< 累计姿态更新次数（同时用于首帧低通滤波器初始化） */

    float q[4];        /**< 后验四元数姿态估计值 [q0(w), q1(x), q2(y), q3(z)] */
    float GyroBias[3]; /**< 陀螺仪三轴零偏估计值 [bx, by, bz]（rad/s，Z 轴不可观恒为 0） */

    float Gyro[3];  /**< 扣除零偏后的三轴角速度（rad/s） */
    float Accel[3]; /**< 经一阶低通滤波后的三轴加速度（m/s^2） */

    float OrientationCosine[3]; /**< 预测重力方向与载体三轴夹角（rad），用于按轴向可观性缩放零偏增益 */

    float accLPFcoef;        /**< 加速度计一阶低通滤波时间常数 τ（秒，0 表示关闭滤波） */
    float gyro_norm;         /**< 去零偏后角速度矢量模长（rad/s） */
    float accl_norm;         /**< 滤波后加速度矢量模长（m/s^2） */
    float AdaptiveGainScale; /**< 自适应卡尔曼增益缩放系数 ∈ (0, 1]，残差越大越信任陀螺仪预测 */

    float Roll;  /**< 横滚角（单位：度 °） */
    float Pitch; /**< 俯仰角（单位：度 °） */
    float Yaw;   /**< 偏航角（单位：度 °，范围 -180° ~ 180°） */

    float YawTotalAngle; /**< 连续多圈累计偏航角（单位：度 °，适用于小陀螺等连续旋转场景） */

    float Q1; /**< 四元数更新过程噪声强度（越大越信任加速度计，越小越信任陀螺仪） */
    float Q2; /**< 陀螺仪零偏随机游走过程噪声强度 */
    float R;  /**< 加速度计量测噪声方差（越大越抑制加速度计高频噪声与运动干扰） */

    float dt; /**< 本次姿态更新周期（单位：秒 s） */
    mat ChiSquare;                /**< 卡方检验统计量 1×1 矩阵句柄 */
    float ChiSquare_Data[1];      /**< 卡方检验统计量 r_k = e^T * S^(-1) * e */
    float ChiSquareTestThreshold; /**< 卡方检验判定阈值（默认 1e-8） */
    float lambda;                 /**< 渐消因子 ∈ (0, 1]，用于防止陀螺仪零偏协方差过度收敛 */

    int16_t YawRoundCount; /**< Yaw 轴跨 ±180° 边界的圈数计数 */

    float YawAngleLast; /**< 上一周期的 Yaw 角（度），用于检测 ±180° 过零跳变 */
} QEKF_INS_t;

/** @brief 全局默认四元数 EKF 实例 */
extern QEKF_INS_t QEKF_INS;
extern float chiSquare;
extern float ChiSquareTestThreshold;

/**
 * @brief  初始化四元数 EKF 姿态解算器
 * @param  init_quaternion 初始姿态四元数数组 [q0, q1, q2, q3]（建议由静止加速度计重力对齐求得）
 * @param  process_noise1  四元数过程噪声 Q1（典型参考值：10.0f）
 * @param  process_noise2  陀螺仪零偏过程噪声 Q2（典型参考值：0.001f）
 * @param  measure_noise   加速度计量测噪声 R（典型参考值：1000000.0f）
 * @param  lambda          零偏方差渐消因子（典型参考值：0.9996f，超过 1 自动钳位到 1）
 * @param  lpf             加速度计一阶低通滤波时间常数（典型参考值：0.0f 或 0.0085f）
 */
void IMU_QuaternionEKF_Init(float* init_quaternion,float process_noise1, float process_noise2, float measure_noise, float lambda, float lpf);

/**
 * @brief  执行一次四元数 EKF 姿态更新与欧拉角反解
 * @param  gx, gy, gz 陀螺仪三轴原始角速度（单位：rad/s）
 * @param  ax, ay, az 加速度计三轴原始加速度（单位：m/s^2）
 * @param  dt         距离上次更新的时间间隔（单位：s）
 */
void IMU_QuaternionEKF_Update(float gx, float gy, float gz, float ax, float ay, float az, float dt);

#endif
