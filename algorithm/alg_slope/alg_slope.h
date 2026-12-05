/**
 * @file alg_slope.h
 * @brief 斜坡速度/位置规划函数（纯 C11 移植自 MermaidFAR/H7_BSP）
 *
 * 支持非对称加/减速率（increase_value / decrease_value）与两种规划优先模式：
 *   - ALG_SLOPE_FIRST_REAL（真实值优先）：当真实值夹在规划值与目标值之间时，从真实值起跳，
 *     避免机械受阻或外力助推后规划值与真实值脱节产生滞后；
 *   - ALG_SLOPE_FIRST_TARGET（目标值优先）：严格按上一拍规划值线性过渡（硬规划）。
 */

#ifndef ALG_SLOPE_H
#define ALG_SLOPE_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief 斜坡规划优先模式
 */
typedef enum
{
    ALG_SLOPE_FIRST_REAL = 0, /**< 真实值优先：若真实值位于规划值与目标值之间，则以真实值为起点 */
    ALG_SLOPE_FIRST_TARGET,   /**< 目标值优先：始终从上一拍规划值向目标值硬规划 */
} ALG_SlopeFirst_e;

/**
 * @brief 斜坡规划器实例
 */
typedef struct
{
    float out;                      /**< 当前规划输出 */
    ALG_SlopeFirst_e slope_first;   /**< 规划优先模式 */
    float now_planning;             /**< 内部当前规划值 */
    float now_real;                 /**< 外部反馈的当前真实值 */
    float increase_value;           /**< 绝对值增大方向每周期最大步长（>= 0） */
    float decrease_value;           /**< 绝对值减小方向每周期最大步长（>= 0） */
    float target;                   /**< 目标值 */
} ALG_Slope_t;

/**
 * @brief 初始化斜坡规划器（非法或负步长自动钳位为 0）
 * @param s              规划器实例指针
 * @param increase_value 绝对值增大方向每周期步长（>= 0）
 * @param decrease_value 绝对值减小方向每周期步长（>= 0）
 * @param slope_first    规划优先模式
 */
void ALG_Slope_Init(ALG_Slope_t *s, float increase_value, float decrease_value,
                    ALG_SlopeFirst_e slope_first);

/**
 * @brief 将规划值、输出和目标同步复位到指定值，保留步长与模式配置
 */
void ALG_Slope_Reset(ALG_Slope_t *s, float value);

/**
 * @brief 设置目标值（忽略 NaN/Inf）
 */
void ALG_Slope_SetTarget(ALG_Slope_t *s, float target);

/**
 * @brief 更新外部反馈的真实值（忽略 NaN/Inf）
 */
void ALG_Slope_SetNowReal(ALG_Slope_t *s, float now_real);

/**
 * @brief 运行时更新增大/减小步长（非法或负值钳位为 0）
 */
void ALG_Slope_SetStep(ALG_Slope_t *s, float increase_value, float decrease_value);

/**
 * @brief 执行单周期斜坡推进，结果写入 s->out
 */
void ALG_Slope_Calculate(ALG_Slope_t *s);

/**
 * @brief 便捷单步更新接口：写入 target 与 now_real、执行计算并返回 s->out
 */
float ALG_Slope_Update(ALG_Slope_t *s, float target, float now_real);

#ifdef __cplusplus
}
#endif

#endif /* ALG_SLOPE_H */
