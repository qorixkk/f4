/**
 ******************************************************************************
 * @file    VQF_filter.h
 * @brief   VQF（Versatile Quaternion-based Filter）6 轴 IMU 姿态解算算法头文件
 * @note    源自 Laidig & Seel 提出的 VQF 开源姿态估计算法（6D 无磁力计模式）：
 *          1. 解耦设计：陀螺仪纯积分四元数 gyrQuat 与加速度计倾角修正四元数 accQuat 分离；
 *          2. 惯性系低通滤波：在陀螺仪积分坐标系下对加速度做二阶巴特沃斯低通滤波，
 *             有效滤除载体线加速度干扰且不引入旋转相位滞后；
 *          3. 静止检测 + 运动零偏估计：通过 3×3 卡尔曼滤波器在线估计三轴陀螺仪零偏
 *             （静止时可同时消除 Z 轴偏航零漂）；
 *          4. 纯静态内存，无动态 malloc，支持多实例。
 ******************************************************************************
 */

#ifndef HORIZON_VQF_FILTER_H
#define HORIZON_VQF_FILTER_H

#include <stdbool.h>
#include <stdint.h>
#include "general_def.h"


/** @brief VQF 常规单精度浮点类型（用于四元数、向量与 3×3 矩阵运算） */
typedef float vqf_real_t;
/** @brief VQF 双精度浮点类型（用于二阶 IIR 巴特沃斯滤波器系数与内部状态，防止低截止频率下数值精度损失） */
typedef double vqf_double_t;

/**
 * @brief VQF 6 轴姿态滤波器完整实例结构体
 */
struct VQF_FILTER_t {
    /* ================= 参数 (Params) ================= */
    vqf_real_t tauAcc;                       /**< 加速度计倾角修正低通滤波时间常数（s，默认 3.0s；越大越抗线加速度，收敛越慢） */
    bool motionBiasEstEnabled;               /**< 是否启用运动状态下的陀螺仪零偏估计（默认 true） */
    bool restBiasEstEnabled;                 /**< 是否启用静止检测与静止零偏估计（默认 true，静止时可校准 Z 轴） */
    vqf_real_t biasSigmaInit;                /**< 零偏初始不确定度标准差（deg/s，默认 0.5） */
    vqf_real_t biasForgettingTime;           /**< 零偏遗忘时间常数（s，默认 100.0s，决定零偏协方差增长速率） */
    vqf_real_t biasClip;                     /**< 陀螺仪零偏最大允许幅值（deg/s，默认 2.0，防止异常发散） */
    vqf_real_t biasSigmaMotion;              /**< 运动零偏估计观测噪声标准差（deg/s，默认 0.1） */
    vqf_real_t biasVerticalForgettingFactor; /**< 运动状态下垂直（重力）轴零偏遗忘因子（默认 0.0001） */
    vqf_real_t biasSigmaRest;                /**< 静止零偏估计观测噪声标准差（deg/s，默认 0.03） */
    vqf_real_t restMinT;                     /**< 判定进入静止状态所需的最短持续时间（s，默认 1.5s） */
    vqf_real_t restFilterTau;                /**< 静止检测用二阶低通滤波时间常数（s，默认 0.5s） */
    vqf_real_t restThGyr;                    /**< 静止检测陀螺仪波动阈值（deg/s，默认 2.0） */
    vqf_real_t restThAcc;                    /**< 静止检测加速度计波动阈值（m/s^2，默认 0.5） */

    /* ================= 系数 (Coeffs，由 vqf_init 自动预计算) ================= */
    vqf_real_t gyrTs;          /**< 陀螺仪采样周期（s） */
    vqf_real_t accTs;          /**< 加速度计采样周期（s） */
    vqf_double_t accLpB[3];    /**< 加速度计二阶巴特沃斯低通滤波器分子系数 b0, b1, b2 */
    vqf_double_t accLpA[2];    /**< 加速度计二阶巴特沃斯低通滤波器分母系数 a1, a2 */
    vqf_real_t biasP0;         /**< 零偏协方差对角线初始值/上限（按内部放大比例计算） */
    vqf_real_t biasV;          /**< 单周期零偏过程噪声方差增量 */
    vqf_real_t biasMotionW;    /**< 运动零偏估计水平轴量测噪声方差 */
    vqf_real_t biasVerticalW;  /**< 运动零偏估计垂直轴量测噪声方差 */
    vqf_real_t biasRestW;      /**< 静止零偏估计量测噪声方差 */
    vqf_double_t restGyrLpB[3];/**< 静止检测陀螺仪低通滤波器分子系数 */
    vqf_double_t restGyrLpA[2];/**< 静止检测陀螺仪低通滤波器分母系数 */
    vqf_double_t restAccLpB[3];/**< 静止检测加速度低通滤波器分子系数 */
    vqf_double_t restAccLpA[2];/**< 静止检测加速度低通滤波器分母系数 */

    /* ================= 状态 (State) ================= */
    vqf_real_t gyrQuat[4];                 /**< 陀螺仪纯积分四元数 [w, x, y, z]（含高动态细节） */
    vqf_real_t accQuat[4];                 /**< 加速度计倾角修正四元数 [w, x, y, z]（修正重力垂直方向） */
    bool restDetected;                     /**< 当前是否处于静止状态标志（true: 静止） */
    vqf_real_t lastAccLp[3];               /**< 陀螺仪坐标系下经低通滤波后的加速度向量 */
    vqf_double_t accLpState[6];            /**< 三轴加速度低通滤波器内部状态（每轴 2 个 double） */
    vqf_real_t lastAccCorrAngularRate;     /**< 最近一次倾角修正等效角速率（rad/s） */
    vqf_real_t bias[3];                    /**< 当前在线估计的三轴陀螺仪零偏 [bx, by, bz]（rad/s） */
    vqf_real_t biasP[9];                   /**< 零偏估计 3×3 误差协方差矩阵（行主序） */
    vqf_double_t motionBiasEstRLpState[18];/**< 运动零偏估计中 3×3 旋转矩阵 R 的低通滤波状态（9×2） */
    vqf_double_t motionBiasEstBiasLpState[4]; /**< 运动零偏估计中水平零偏投影的低通滤波状态（2×2） */
    vqf_real_t restLastSquaredDeviations[2];  /**< 静止检测最近一拍偏差平方：[0] 陀螺仪，[1] 加速度计 */
    vqf_real_t restT;                      /**< 满足静止条件的累计持续时间（s） */
    vqf_real_t restLastGyrLp[3];           /**< 静止检测陀螺仪低通输出（静止时即为零偏观测量） */
    vqf_double_t restGyrLpState[6];        /**< 静止检测陀螺仪低通滤波状态（3×2） */
    vqf_real_t restLastAccLp[3];           /**< 静止检测加速度低通输出 */
    vqf_double_t restAccLpState[6];        /**< 静止检测加速度低通滤波状态（3×2） */

    /* ================= 输出 (Outputs，由 vqf_output 更新) ================= */
    float q[4];                    /**< 融合后的最终 6D 姿态四元数 q = accQuat ⊗ gyrQuat */
    float pitch, roll, yaw;        /**< 俯仰 / 横滚 / 偏航角（单位：度 °） */
    float yaw_laps;                /**< 偏航角跨 ±180° 边界的圈数计数 */
    float last_yaw, YawTotalAngle; /**< 上一周期偏航角与连续多圈累计偏航角（单位：度 °） */
    float rMat[3][3];              /**< 预留 3×3 旋转矩阵字段 */
};

/** @brief 全局默认 VQF 滤波器实例 */
extern struct VQF_FILTER_t vqf_filter;

/**
 * @brief  初始化 VQF 滤波器默认参数、二阶巴特沃斯低通系数及全部内部状态
 * @param  f  VQF 滤波器实例指针
 * @param  dt 固定调用周期（单位：秒 s，例如 1 kHz 传入 0.001f）
 */
void vqf_init(struct VQF_FILTER_t *f, float dt);

/**
 * @brief  输入一帧 6 轴 IMU 数据，执行陀螺仪积分、加速度计倾角修正与在线零偏估计
 * @param  f          VQF 滤波器实例指针
 * @param  gx, gy, gz 陀螺仪三轴角速度（单位：rad/s）
 * @param  ax, ay, az 加速度计三轴加速度（单位：m/s^2）
 */
void vqf_update(struct VQF_FILTER_t *f, float gx, float gy, float gz, float ax, float ay, float az);

/**
 * @brief  合成最终姿态四元数 q，反解欧拉角（pitch/roll/yaw，单位：度）并更新多圈累计偏航角 YawTotalAngle
 * @param  f VQF 滤波器实例指针
 */
void vqf_output(struct VQF_FILTER_t *f);

#endif //HORIZON_VQF_FILTER_H