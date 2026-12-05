/**
 * @file alg_filter_alpha_beta.h
 * @brief 固定周期与变步长标量 Alpha-Beta 滤波器（纯 C11 移植自 MermaidFAR/H7_BSP）
 *
 * 基于常速度模型同时估计位置与速度，并支持任意提前量 delta_t 的位置外推预测：
 *   - 固定周期模式：Init / InitGain 后周期调用 SetNow + Calculate；
 *   - 变步长异步模式：每次收到新测量（如视觉帧、测距帧）调用 Update(meas, d_t)，
 *     临界阻尼模式下按实际 d_t 自动重算最优 (alpha, beta) 增益。
 */

#ifndef ALG_FILTER_ALPHA_BETA_H
#define ALG_FILTER_ALPHA_BETA_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief 标量 Alpha-Beta 滤波器实例
 * @note  位置与测量值同单位 U，速度单位 U/s，时间常数 tau 与步长 d_t 单位 s。
 */
typedef struct
{
    float tau;           /**< 观测器时间常数（s）；0 表示手动增益模式 */
    float d_t;           /**< 固定采样周期（s）；0 表示尚未初始化 */
    float alpha;         /**< 位置校正增益 ∈ (0, 1] */
    float beta;          /**< 速度校正增益 ∈ [0, 2] */
    float velocity_gain; /**< 固定周期预计算的 beta / d_t */

    float now;           /**< 固定周期模式待处理的最新测量值 */
    float position;      /**< 位置估计输出 */
    float velocity;      /**< 速度估计输出 */
    bool initialized;    /**< 首帧状态是否已建立 */
} ALG_AlphaBeta_t;

/**
 * @brief 以临界阻尼时间常数配置 Alpha-Beta 滤波器并清空状态
 * @param f   滤波器实例指针
 * @param tau 观测器时间常数（s，> 0）；越小响应越快，越大越平滑
 * @param d_t 固定采样周期（s，> 0）
 * @return 参数合法时返回 true；失败返回 false 且保留原配置与状态
 */
bool ALG_AlphaBeta_Init(ALG_AlphaBeta_t *f, float tau, float d_t);

/**
 * @brief 使用手动增益配置 Alpha-Beta 滤波器并清空状态
 * @param f     滤波器实例指针
 * @param alpha 位置校正增益，范围 (0, 1]
 * @param beta  速度校正增益，范围 [0, 2]
 * @param d_t   固定采样周期（s，> 0）
 * @return 参数合法时返回 true；失败返回 false 且保留原配置与状态
 */
bool ALG_AlphaBeta_InitGain(ALG_AlphaBeta_t *f, float alpha, float beta, float d_t);

/**
 * @brief 清空历史估计，等待首个有效测量直接确定位置（速度置零），保留参数配置
 */
void ALG_AlphaBeta_Reset(ALG_AlphaBeta_t *f);

/**
 * @brief 硬复位到已知位置与速度（标记 initialized = true，下一帧执行常规预测更新）
 */
void ALG_AlphaBeta_ResetState(ALG_AlphaBeta_t *f, float position, float velocity);

/**
 * @brief 固定周期模式：写入本周期测量值
 */
void ALG_AlphaBeta_SetNow(ALG_AlphaBeta_t *f, float now);

/**
 * @brief 固定周期模式：使用配置周期 d_t 执行一次预测与校正
 */
void ALG_AlphaBeta_Calculate(ALG_AlphaBeta_t *f);

/**
 * @brief 变步长模式：按实际采样间隔 d_t 更新状态（不修改固定周期配置）
 * @param f           滤波器实例指针
 * @param measurement 当前测量值
 * @param d_t         距上次被接受测量的时间间隔（s，> 0）
 * @return 已配置且成功更新返回 true；非法输入或溢出返回 false 且保留原估计
 */
bool ALG_AlphaBeta_Update(ALG_AlphaBeta_t *f, float measurement, float d_t);

/**
 * @brief 从最近一次估计时刻向前外推 delta_t 秒的位置
 * @param f       滤波器实例指针
 * @param delta_t 外推时间（s，>= 0）
 * @return 外推位置；未初始化、步长非法或溢出时返回当前 position
 */
float ALG_AlphaBeta_PredictPosition(const ALG_AlphaBeta_t *f, float delta_t);

#ifdef __cplusplus
}
#endif

#endif /* ALG_FILTER_ALPHA_BETA_H */
