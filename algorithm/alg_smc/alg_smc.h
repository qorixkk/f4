/**
 * @file alg_smc.h
 * @brief 单轴二阶对象线性滑模面 + 饱和边界层滑模控制器 (SMC，纯 C 移植自 H7_BSP)
 *
 * 面向二阶动力学模型 d2y/dt2 = model + gain * u + d，采用线性滑模面与指数趋近律，
 * 并以连续饱和函数 sat(s / boundary) 替代不连续符号函数 sgn(s) 以削弱执行器高频抖振。
 * 本模块为无内部时间积分的纯代数控制律（不依赖 d_t），支持在线更新时变控制增益与标称动力学项。
 */

#ifndef ALG_SMC_H
#define ALG_SMC_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief 单轴二阶滑模控制器实例
 *
 * 模型: d2y/dt2 = model + gain * u + d
 * 滑模面: s = de/dt + lambda * e, 趋近律: ds/dt = -k*s - eta*sat(s/boundary)
 */
typedef struct
{
    /* 控制器参数（由 ALG_SMC_Init 初始化，gain 可通过 ALG_SMC_SetGain 在线更新） */
    float lambda;   /**< 滑模面斜率系数 (1/s), 必须 > 0；决定进入滑模面后的误差指数收敛速度 */
    float k;        /**< 指数趋近律线性增益 (1/s), 必须 >= 0；远离滑模面时加快趋近，0 为纯等速趋近 */
    float eta;      /**< 切换趋近增益 (与 d2y/dt2 同单位), 必须 > 0；需大于未知扰动上界 |d|_max */
    float boundary; /**< 饱和边界层半宽 (与 s 同单位), 必须 > 0；越大越平滑，越小稳态精度越高 */
    float gain;     /**< 名义输入增益 g (与 d2y/dt2 / u 同单位), 必须非零 */
    float gain_inv; /**< 1 / gain 的缓存值，避免每拍除法运算 */
    float out_max;  /**< 对称输出幅值上限，必须 >= 0；为 0.0f 时关闭输出限幅 */

    /* 本周期外部输入量（通过 SetTarget / SetNow / SetModel 写入） */
    float target;      /**< 期望位置 y_d */
    float target_dot;  /**< 期望速度 y_d'（无速度参考时填 0） */
    float target_ddot; /**< 期望加速度 y_d''（作为前馈项，无加速度参考时填 0） */
    float now;         /**< 当前实际位置 y */
    float now_dot;     /**< 当前实际速度 y'（来自陀螺仪/编码器测速或观测器） */
    float model;       /**< 已知标称动力学项 f_model（如重力、阻尼加速度；未知或无需补偿时填 0） */

    /* 计算输出（由 ALG_SMC_Calculate 更新） */
    float surface; /**< 最近一次计算的滑模面值 s = (target_dot - now_dot) + lambda * (target - now) */
    float out;     /**< 最近一次计算的限幅后控制输出 u */
} ALG_SMC_t;

/**
 * @brief 初始化单轴二阶滑模控制器并清零所有输入与输出状态
 * @param smc      SMC 实例指针
 * @param lambda   滑模面斜率系数（1/s，必须 > 0）
 * @param k        指数趋近增益（1/s，必须 >= 0）
 * @param eta      切换趋近增益（加速度量纲，必须 > 0）
 * @param boundary 饱和边界层半宽（与 s 同量纲，必须 > 0）
 * @param gain     名义控制增益（非零有限值，物理意义为控制量到加速度的系数）
 * @param out_max  对称输出幅值上限（必须 >= 0；0.0f 表示不限制）
 * @return         参数全部合法返回 true，否则返回 false（不修改实例）
 */
bool ALG_SMC_Init(ALG_SMC_t *smc, float lambda, float k, float eta,
                  float boundary, float gain, float out_max);

/**
 * @brief 在线更新时变名义控制增益 gain（自动刷新 gain_inv）
 * @param smc  SMC 实例指针
 * @param gain 新的名义控制增益（非零有限值；非法值会被忽略）
 */
void ALG_SMC_SetGain(ALG_SMC_t *smc, float gain);

/**
 * @brief 设置本周期的目标位置、目标速度与目标加速度前馈
 * @param smc         SMC 实例指针
 * @param target      期望位置 y_d
 * @param target_dot  期望速度 y_d'
 * @param target_ddot 期望加速度 y_d''
 */
void ALG_SMC_SetTarget(ALG_SMC_t *smc, float target, float target_dot, float target_ddot);

/**
 * @brief 设置本周期的实际测量位置与实际测量速度
 * @param smc     SMC 实例指针
 * @param now     当前测量位置 y
 * @param now_dot 当前测量速度 y'
 */
void ALG_SMC_SetNow(ALG_SMC_t *smc, float now, float now_dot);

/**
 * @brief 设置本周期的已知标称动力学加速度项（如重力项、摩擦力模型或 ESO 扰动估计）
 * @param smc   SMC 实例指针
 * @param model 已知动力学加速度 f_model（与 d2y/dt2 同单位）
 */
void ALG_SMC_SetModel(ALG_SMC_t *smc, float model);

/**
 * @brief 根据当前已设置的目标、测量与模型项执行一次滑模控制律计算
 * @param smc SMC 实例指针
 * @return    限幅后的控制输出 u（同时保存在 smc->out，滑模面值保存在 smc->surface）
 */
float ALG_SMC_Calculate(ALG_SMC_t *smc);

#ifdef __cplusplus
}
#endif

#endif /* ALG_SMC_H */
