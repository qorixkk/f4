/**
 ******************************************************************************
 * @file    kalman_filter.h
 * @author  Wang Hongxi
 * @version V1.2.2
 * @date    2022/1/8
 * @brief   基于 ARM CMSIS-DSP 的通用多维卡尔曼滤波器框架头文件
 ******************************************************************************
 * @attention
 *  本模块实现了标准线性卡尔曼滤波器的完整五步迭代框架，并支持：
 *  1. 多传感器异频采样下的 H/K/R 矩阵维度动态自适应调整（UseAutoAdjustment）；
 *  2. 状态协方差最小方差钳位（StateMinVariance），防止滤波器过度收敛失去跟踪能力；
 *  3. 通过 7 个用户钩子函数（User_Func0_f ~ User_Func6_f）与 SkipEq1~5 跳过标志，
 *     可灵活扩展为 EKF（如本工程的 QuaternionEKF）、UKF、ESKF 等非线性滤波器。
 ******************************************************************************
 */
#ifndef __KALMAN_FILTER_H
#define __KALMAN_FILTER_H

// Cortex-M4 DSP 库编译选项参考
/*
#define __CC_ARM    // Keil
#define ARM_MATH_CM4
#define ARM_MATH_MATRIX_CHECK
#define ARM_MATH_ROUNDING
#define ARM_MATH_DSP    // define in arm_math.h
*/

#include "stm32f407xx.h"
#include "arm_math.h"
//#include "dsp/matrix_functions.h"
#include "math.h"
#include "stdint.h"
#include "stdlib.h"

/* 动态内存分配宏：启用 CMSIS-OS / FreeRTOS 时使用 pvPortMalloc，否则使用标准 malloc */
#ifndef user_malloc
#ifdef _CMSIS_OS_H
#define user_malloc pvPortMalloc
#else
#define user_malloc malloc
#endif
#endif

// 若运算速度不够，可以使用 q31 代替 f32，但是精度会降低
#define mat arm_matrix_instance_f32
#define Matrix_Init arm_mat_init_f32
#define Matrix_Add arm_mat_add_f32
#define Matrix_Subtract arm_mat_sub_f32
#define Matrix_Multiply arm_mat_mult_f32
#define Matrix_Transpose arm_mat_trans_f32
#define Matrix_Inverse arm_mat_inverse_f32

/**
 * @brief 通用多维卡尔曼滤波器实例结构体
 */
typedef struct kf_t
{
    float *FilteredValue;  /**< 本周期最优后验状态估计输出数组（长度 xhatSize，只读使用） */
    float *MeasuredVector; /**< 传感器量测输入缓冲区（长度 zSize，外部写入，Update 时自动清零） */
    float *ControlVector;  /**< 外部控制输入缓冲区（长度 uSize，外部写入） */

    uint8_t xhatSize; /**< 状态向量 x 维度（n） */
    uint8_t uSize;    /**< 控制向量 u 维度（m，无控制输入时填 0） */
    uint8_t zSize;    /**< 观测量向量 z 维度（p） */

    uint8_t UseAutoAdjustment;   /**< 是否启用异频传感器自动维数调整（1: 启用，0: 关闭） */
    uint8_t MeasurementValidNum; /**< 自动调整模式下，当前周期有效的非零观测量个数 */

    uint8_t *MeasurementMap;      /**< 量测与状态映射表（长度 zSize，从 1 开始编号，指示第 i 个量测对应第几个状态） */
    float *MeasurementDegree;     /**< 各量测在观测矩阵 H 中对应的系数（长度 zSize） */
    float *MatR_DiagonalElements; /**< 各量测对应的观测噪声方差，即 R 矩阵对角元素（长度 zSize） */
    float *StateMinVariance;      /**< 各状态方差下限（长度 xhatSize），避免 P 对角线过小导致滤波器僵化 */
    uint8_t *temp;                /**< 内部临时索引缓冲，记录当前有效量测的原始下标 */

    /* 配合用户钩子函数使用，置 1 时跳过标准 KF 五个方程中的对应步骤（常用于 EKF 替换） */
    uint8_t SkipEq1, SkipEq2, SkipEq3, SkipEq4, SkipEq5;

    /* CMSIS-DSP 矩阵句柄（包含行列数与指向下方 *_data 缓冲区的指针） */
    mat xhat;      /**< 后验状态估计 x(k|k)       [xhatSize × 1] */
    mat xhatminus; /**< 先验状态预测 x(k|k-1)     [xhatSize × 1] */
    mat u;         /**< 控制输入向量 u(k)         [uSize × 1] */
    mat z;         /**< 有效观测向量 z(k)         [zSize × 1] */
    mat P;         /**< 后验误差协方差 P(k|k)     [xhatSize × xhatSize] */
    mat Pminus;    /**< 先验误差协方差 P(k|k-1)   [xhatSize × xhatSize] */
    mat F, FT;     /**< 状态转移矩阵 F 及其转置 FT [xhatSize × xhatSize] */
    mat B;         /**< 控制输入矩阵 B            [xhatSize × uSize] */
    mat H, HT;     /**< 观测矩阵 H 及其转置 HT    [zSize × xhatSize] / [xhatSize × zSize] */
    mat Q;         /**< 过程噪声协方差矩阵 Q      [xhatSize × xhatSize] */
    mat R;         /**< 观测噪声协方差矩阵 R      [zSize × zSize] */
    mat K;         /**< 卡尔曼增益矩阵 K          [xhatSize × zSize] */
    mat S, temp_matrix, temp_matrix1, temp_vector, temp_vector1; /**< 新息协方差 S 及中间矩阵/向量缓冲 */

    int8_t MatStatus; /**< 最近一次 CMSIS-DSP 矩阵运算返回的状态码（0 为 ARM_MATH_SUCCESS） */

    /* 用户自定义扩展钩子函数（在 Kalman_Filter_Update 的 0~6 阶段依次回调，NULL 则忽略） */
    void (*User_Func0_f)(struct kf_t *kf); /**< 阶段 0：量测读取后、先验预测前调用 */
    void (*User_Func1_f)(struct kf_t *kf); /**< 阶段 1：先验状态 xhatminus 计算后调用（如归一化、线性化 F） */
    void (*User_Func2_f)(struct kf_t *kf); /**< 阶段 2：先验协方差 Pminus 计算后调用（如更新雅可比矩阵 H） */
    void (*User_Func3_f)(struct kf_t *kf); /**< 阶段 3：卡尔曼增益 K 计算后调用（如卡方检验、自适应增益） */
    void (*User_Func4_f)(struct kf_t *kf); /**< 阶段 4：后验状态 xhat 更新后调用 */
    void (*User_Func5_f)(struct kf_t *kf); /**< 阶段 5：后验协方差 P 更新后、方差下限钳位前调用 */
    void (*User_Func6_f)(struct kf_t *kf); /**< 阶段 6：FilteredValue 拷贝完成后的最终后处理 */

    /* 各矩阵对应的底层浮点数据数组指针（由 Kalman_Filter_Init 动态分配） */
    float *xhat_data, *xhatminus_data;
    float *u_data;
    float *z_data;
    float *P_data, *Pminus_data;
    float *F_data, *FT_data;
    float *B_data;
    float *H_data, *HT_data;
    float *Q_data;
    float *R_data;
    float *K_data;
    float *S_data, *temp_matrix_data, *temp_matrix_data1, *temp_vector_data, *temp_vector_data1;
} KalmanFilter_t;

/** @brief 缓存 sizeof(float) 与 sizeof(double)，由 Kalman_Filter_Init 初始化 */
extern uint16_t sizeof_float, sizeof_double;

/**
 * @brief  初始化卡尔曼滤波器结构体，按指定维度动态分配所有矩阵与缓存空间
 * @param  kf       滤波器实例指针
 * @param  xhatSize 状态向量维度
 * @param  uSize    控制向量维度（无控制输入时填 0）
 * @param  zSize    观测量维度
 */
void Kalman_Filter_Init(KalmanFilter_t *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize);

/**
 * @brief  阶段 0：搬运量测向量与控制向量；若开启 UseAutoAdjustment 则动态压缩 H/K/R 矩阵
 * @param  kf 滤波器实例指针
 */
void Kalman_Filter_Measure(KalmanFilter_t *kf);

/**
 * @brief  阶段 1（方程 1）：计算先验状态预测 xhat'(k) = F * xhat(k-1) + B * u(k)
 * @param  kf 滤波器实例指针
 */
void Kalman_Filter_xhatMinusUpdate(KalmanFilter_t *kf);

/**
 * @brief  阶段 2（方程 2）：计算先验误差协方差 P'(k) = F * P(k-1) * F^T + Q
 * @param  kf 滤波器实例指针
 */
void Kalman_Filter_PminusUpdate(KalmanFilter_t *kf);

/**
 * @brief  阶段 3（方程 3）：计算卡尔曼增益 K(k) = P'(k) * H^T * (H * P'(k) * H^T + R)^(-1)
 * @param  kf 滤波器实例指针
 */
void Kalman_Filter_SetK(KalmanFilter_t *kf);

/**
 * @brief  阶段 4（方程 4）：量测融合更新后验状态 xhat(k) = xhat'(k) + K(k) * (z(k) - H * xhat'(k))
 * @param  kf 滤波器实例指针
 */
void Kalman_Filter_xhatUpdate(KalmanFilter_t *kf);

/**
 * @brief  阶段 5（方程 5）：更新后验误差协方差 P(k) = (I - K(k) * H) * P'(k)
 * @param  kf 滤波器实例指针
 */
void Kalman_Filter_P_Update(KalmanFilter_t *kf);

/**
 * @brief  执行一次完整的卡尔曼滤波周期更新（包含全部五式、钩子函数与最小方差钳位）
 * @param  kf 滤波器实例指针
 * @return float* 指向 kf->FilteredValue 的后验状态估计数组
 */
float *Kalman_Filter_Update(KalmanFilter_t *kf);

#endif //__KALMAN_FILTER_H
