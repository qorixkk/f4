/**
 * @file alg_filter_iir.h
 * @brief 一阶低通 / 二阶陷波 / 二阶低通 IIR 滤波器 (纯 C 移植自 H7_BSP)
 *
 * 提供三类嵌入式控制常用 IIR 滤波器：
 *   1. 一阶 IIR 低通（匹配极点法）：计算量极小，适用于微分速率滤波、编码器/电流信号平滑；
 *   2. 二阶 IIR 陷波（Biquad 直接 I 型）：针对特定频点窄带抑制，适用于结构共振与电源/电机谐波消除；
 *   3. 二阶 IIR 低通（Biquad 直接 I 型）：-40 dB/dec 滚降，支持通过品质因数 Q 灵活切换巴特沃斯/临界阻尼等响应。
 */

#ifndef ALG_FILTER_IIR_H
#define ALG_FILTER_IIR_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief 一阶 IIR 低通滤波器（匹配极点法）
 *
 * 差分方程：y[k] = y[k-1] + alpha * (x[k] - y[k-1])
 * 其中 alpha = 1 - exp(-2 * pi * cutoff_hz / sample_hz) ∈ [0, 1]。
 */
typedef struct
{
    float alpha;      /**< 离散滤波系数，越大响应越快、滤波越弱；为 1.0f 时表示直通不滤波。 */
    float now;        /**< 当前周期送入的原始输入样本 x[k]。 */
    float out;        /**< 最近一次计算得到的滤波输出 y[k]。 */
    bool initialized; /**< 首帧初始化标志：false 时首次 SetNow 会直接令 out = now 以避免从 0 爬坡。 */
} ALG_IIR_FirstOrder_t;

/**
 * @brief 二阶 IIR 陷波滤波器（归一化 Biquad 直接 I 型）
 *
 * 差分方程：y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2] - a1*y[k-1] - a2*y[k-2]
 * 系数均已除以 a0 完成归一化。
 */
typedef struct
{
    float b0; /**< 前向通道 x[k] 系数（已归一化）。 */
    float b1; /**< 前向通道 x[k-1] 系数（已归一化）。 */
    float b2; /**< 前向通道 x[k-2] 系数（已归一化）。 */
    float a1; /**< 反馈通道 y[k-1] 系数（已归一化，差分方程中取负号）。 */
    float a2; /**< 反馈通道 y[k-2] 系数（已归一化，差分方程中取负号）。 */

    float now;        /**< 当前周期原始输入 x[k]。 */
    float input_1;    /**< 上一周期输入历史 x[k-1]。 */
    float input_2;    /**< 上两周期输入历史 x[k-2]。 */
    float output_1;   /**< 上一周期输出历史 y[k-1]。 */
    float output_2;   /**< 上两周期输出历史 y[k-2]。 */
    float out;        /**< 最近一次计算得到的滤波输出 y[k]。 */
    bool initialized; /**< 首帧初始化标志：false 时首次 SetNow 会用当前值填满历史状态以消除启动瞬态。 */
} ALG_IIR_Notch_t;

/**
 * @brief 二阶 IIR 低通滤波器（归一化 Biquad 直接 I 型）
 *
 * 差分方程：y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2] - a1*y[k-1] - a2*y[k-2]
 * 系数均已除以 a0 完成归一化；低频分子采用 2*sin^2(omega/2) 形式提升单精度浮点数值稳定性。
 */
typedef struct
{
    float b0; /**< 前向通道 x[k] 系数（已归一化）。 */
    float b1; /**< 前向通道 x[k-1] 系数（已归一化）。 */
    float b2; /**< 前向通道 x[k-2] 系数（已归一化）。 */
    float a1; /**< 反馈通道 y[k-1] 系数（已归一化，差分方程中取负号）。 */
    float a2; /**< 反馈通道 y[k-2] 系数（已归一化，差分方程中取负号）。 */

    float now;        /**< 当前周期原始输入 x[k]。 */
    float input_1;    /**< 上一周期输入历史 x[k-1]。 */
    float input_2;    /**< 上两周期输入历史 x[k-2]。 */
    float output_1;   /**< 上一周期输出历史 y[k-1]。 */
    float output_2;   /**< 上两周期输出历史 y[k-2]。 */
    float out;        /**< 最近一次计算得到的滤波输出 y[k]。 */
    bool initialized; /**< 首帧初始化标志：false 时首次 SetNow 会用当前值填满历史状态以消除启动瞬态。 */
} ALG_IIR_LPF2_t;

/* ======================= 一阶 IIR 低通 ======================= */

/**
 * @brief 初始化一阶 IIR 低通滤波器系数并清空状态
 * @param f         滤波器实例指针
 * @param cutoff_hz 截止频率（Hz）；<= 0 或非法时退化为直通（alpha = 1），高于奈奎斯特频率时自动限幅至 sample_hz/2
 * @param sample_hz 采样频率（Hz），须大于 0
 */
void ALG_IIR_FirstOrder_Init(ALG_IIR_FirstOrder_t *f, float cutoff_hz, float sample_hz);

/**
 * @brief 用指定初值复位一阶低通滤波器，并标记为已初始化
 * @note  适用于已知初始稳态值或希望关闭首帧直通行为的场景（如 PID 微分支路从 0 启动）。
 */
void ALG_IIR_FirstOrder_Reset(ALG_IIR_FirstOrder_t *f, float value);

/**
 * @brief 写入本周期新输入样本（忽略 NaN/Inf；未初始化时自动用该值对齐初值）
 */
void ALG_IIR_FirstOrder_SetNow(ALG_IIR_FirstOrder_t *f, float now);

/**
 * @brief 便捷单步更新接口：等价于 SetNow + Calculate 并返回滤波输出
 */
float ALG_IIR_FirstOrder_Update(ALG_IIR_FirstOrder_t *f, float now);

/**
 * @brief 使用当前 now 执行一次一阶低通递推计算，结果写入 f->out
 */
void ALG_IIR_FirstOrder_Calculate(ALG_IIR_FirstOrder_t *f);

/* ======================= 二阶 IIR 陷波 ======================= */

/**
 * @brief 初始化二阶 IIR 陷波滤波器系数并清空历史状态
 * @param f              滤波器实例指针
 * @param center_hz      陷波中心频率（Hz），须满足 0 < center_hz < sample_hz / 2
 * @param sample_hz      采样频率（Hz），须大于 0
 * @param quality_factor 品质因数 Q（> 0），带宽近似为 center_hz / Q；Q 越大陷波越窄
 * @note  任一参数不满足约束时自动退化为全通直通滤波器（b0 = 1，其余系数为 0）。
 */
void ALG_IIR_Notch_Init(ALG_IIR_Notch_t *f, float center_hz, float sample_hz, float quality_factor);

/**
 * @brief 用指定初值填满二阶陷波滤波器所有输入/输出历史，并标记为已初始化
 */
void ALG_IIR_Notch_Reset(ALG_IIR_Notch_t *f, float value);

/**
 * @brief 写入本周期新输入样本（忽略 NaN/Inf；未初始化时自动调用 Reset 对齐初值）
 */
void ALG_IIR_Notch_SetNow(ALG_IIR_Notch_t *f, float now);

/**
 * @brief 便捷单步更新接口：等价于 SetNow + Calculate 并返回滤波输出
 */
float ALG_IIR_Notch_Update(ALG_IIR_Notch_t *f, float now);

/**
 * @brief 执行一次二阶陷波 Biquad 递推计算，结果写入 f->out（输出异常时自动复位至当前输入）
 */
void ALG_IIR_Notch_Calculate(ALG_IIR_Notch_t *f);

/* ======================= 二阶 IIR 低通 ======================= */

/**
 * @brief 初始化二阶 IIR 低通滤波器系数并清空历史状态
 * @param f              滤波器实例指针
 * @param cutoff_hz      截止频率（Hz），须满足 0 < cutoff_hz < sample_hz / 2
 * @param sample_hz      采样频率（Hz），须大于 0
 * @param quality_factor 品质因数 Q（> 0）：0.7071f 为巴特沃斯（最平坦通带），0.5f 为临界阻尼（无超调）
 * @note  任一参数不满足约束时自动退化为全通直通滤波器（b0 = 1，其余系数为 0）。
 */
void ALG_IIR_LPF2_Init(ALG_IIR_LPF2_t *f, float cutoff_hz, float sample_hz, float quality_factor);

/**
 * @brief 用指定初值填满二阶低通滤波器所有输入/输出历史，并标记为已初始化
 */
void ALG_IIR_LPF2_Reset(ALG_IIR_LPF2_t *f, float value);

/**
 * @brief 写入本周期新输入样本（忽略 NaN/Inf；未初始化时自动调用 Reset 对齐初值）
 */
void ALG_IIR_LPF2_SetNow(ALG_IIR_LPF2_t *f, float now);

/**
 * @brief 便捷单步更新接口：等价于 SetNow + Calculate 并返回滤波输出
 */
float ALG_IIR_LPF2_Update(ALG_IIR_LPF2_t *f, float now);

/**
 * @brief 执行一次二阶低通 Biquad 递推计算，结果写入 f->out（输出异常时自动复位至当前输入）
 */
void ALG_IIR_LPF2_Calculate(ALG_IIR_LPF2_t *f);

#ifdef __cplusplus
}
#endif

#endif /* ALG_FILTER_IIR_H */
