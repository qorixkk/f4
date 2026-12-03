/**
 * @file alg_adrc.h
 * @brief 临界阻尼线性跟踪微分器 (TD) 与二阶线性自抗扰控制器 (LADRC) (纯 C 移植自 H7_BSP)
 *
 * 包含两个可独立或组合使用的组件：
 *   1. ALG_TD_t：临界阻尼二阶线性跟踪微分器（ZOH 精确离散），用于将阶跃/粗糙目标值平滑为
 *      无超调的位置过渡曲线及其解析速度导数；
 *   2. ALG_LADRC_SecondOrder_t：面向二阶对象 y'' = b0*u + f 的线性自抗扰控制器，
 *      内部集成二阶 LESO（alg_eso）与带宽参数化离散状态反馈律，支持外环抗饱和输入回传。
 */

#ifndef ALG_ADRC_H
#define ALG_ADRC_H

#include "alg_common.h"
#include "alg_eso.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief 临界阻尼线性跟踪微分器（ZOH 精确离散）
 *
 * 对应连续系统 v1' = v2, v2' = -omega^2 * (v1 - r) - 2*omega * v2，
 * 对阶跃目标无超调，同时输出平滑过渡位置 position 和速度前馈 velocity。
 */
typedef struct
{
    /* 预计算的 ZOH 精确离散状态转移系数（由 ALG_TD_Init 写入） */
    float position_gain;          /**< 目标位置误差对下一拍位置增量的增益：1 - e^(-w*dt) - w*dt*e^(-w*dt) */
    float position_from_velocity; /**< 当前速度对下一拍位置增量的增益：dt * e^(-w*dt) */
    float velocity_gain;          /**< 目标位置误差对下一拍速度的增益：w^2 * dt * e^(-w*dt) */
    float velocity_retention;     /**< 当前速度的衰减保持系数：(1 - w*dt) * e^(-w*dt) */

    /* 运行时输出状态（由 ALG_TD_Update 更新） */
    float position; /**< 跟踪微分器输出的平滑目标位置 v1 */
    float velocity; /**< 跟踪微分器输出的平滑目标速度 v2（v1 的解析导数） */
} ALG_TD_t;

/**
 * @brief 二阶线性自抗扰控制器 (LESO + 带宽参数化离散反馈)
 *
 * 面向二阶被控对象 y'' = b0*u + f。内部通过 observer 实时估计位置 z1、速度 z2 与总扰动 z3，
 * 并结合目标参考 (ref_position, ref_velocity) 计算带扰动主动抵消的限幅控制量 out。
 */
typedef struct
{
    ALG_ESO_SecondOrder_t observer; /**< 内置二阶线性扩张状态观测器，估计 z1(位置)/z2(速度)/z3(总扰动) */
    float k_position;               /**< 离散闭环极点配置得到的位置误差反馈增益（已除以 b0） */
    float k_velocity;               /**< 离散闭环极点配置得到的速度误差反馈增益（已除以 b0） */
    float out_max;                  /**< 控制器对称输出限幅上限（必须 > 0），输出限制在 [-out_max, +out_max] */

    float ref_position; /**< 期望目标位置（由 ALG_LADRC_SetRef 设定） */
    float ref_velocity; /**< 期望目标速度（由 ALG_LADRC_SetRef 设定，可由 ALG_TD_t 提供或填 0） */
    float out;          /**< 最近一次成功计算的限幅后控制输出 u */
} ALG_LADRC_SecondOrder_t;

/**
 * @brief 初始化临界阻尼线性跟踪微分器（TD），并将内部状态复位到 0
 * @param td    TD 实例指针
 * @param omega 跟踪微分器带宽（rad/s，必须 > 0；越大跟踪越快，平滑度越弱）
 * @param d_t   固定采样周期（s，必须 > 0）
 * @return      参数合法且初始化成功返回 true，否则返回 false
 */
bool ALG_TD_Init(ALG_TD_t *td, float omega, float d_t);

/**
 * @brief 复位跟踪微分器状态（保留已配置的离散系数）
 * @param td       TD 实例指针
 * @param position 初始位置（通常传入当前实际位置，速度自动清零）
 * @return         复位成功返回 true，参数非法返回 false
 */
bool ALG_TD_Reset(ALG_TD_t *td, float position);

/**
 * @brief 执行一拍跟踪微分器更新
 * @param td     TD 实例指针
 * @param target 当前原始目标值 r[k]
 * @return       更新成功返回 true；若结果出现 NaN/Inf 返回 false 并保持旧状态
 */
bool ALG_TD_Update(ALG_TD_t *td, float target);

/**
 * @brief 初始化二阶线性自抗扰控制器（LADRC）
 * @param adrc    LADRC 实例指针
 * @param b0      控制增益名义估计值（必须为有限非零数，与物理模型 y'' = b0*u + f 一致）
 * @param omega_o 观测器带宽（rad/s，必须 > 0；通常取 3 ~ 5 倍 omega_c）
 * @param omega_c 期望闭环控制器带宽（rad/s，必须 > 0；决定响应快慢）
 * @param out_max 控制器对称输出幅值上限（必须 > 0）
 * @param d_t     固定控制周期（s，必须 > 0）
 * @return        初始化成功返回 true，否则返回 false（不修改实例）
 */
bool ALG_LADRC_Init(ALG_LADRC_SecondOrder_t *adrc, float b0, float omega_o,
                    float omega_c, float out_max, float d_t);

/**
 * @brief 复位 LADRC 内部状态（含内置 ESO，保留控制参数）
 * @param adrc     LADRC 实例指针
 * @param position 初始位置（同时写入 ESO 的 z1 与 ref_position，防止使能瞬间跳变）
 * @param velocity 初始速度（写入 ESO 的 z2；ref_velocity 与 out 清零）
 * @return         复位成功返回 true，参数非法返回 false
 */
bool ALG_LADRC_Reset(ALG_LADRC_SecondOrder_t *adrc, float position, float velocity);

/**
 * @brief 设置本周期的期望参考位置与参考速度
 * @param adrc     LADRC 实例指针
 * @param position 期望位置（可直接给目标值，或接入 ALG_TD_t.position）
 * @param velocity 期望速度（可接入 ALG_TD_t.velocity，无速度前馈时填 0.0f）
 */
void ALG_LADRC_SetRef(ALG_LADRC_SecondOrder_t *adrc, float position, float velocity);

/**
 * @brief 使用上一周期本控制器输出作为观测输入进行一次计算
 * @param adrc        LADRC 实例指针
 * @param measurement 当前周期传感器位置测量值 y[k]
 * @return            计算成功返回 true（结果保存在 adrc->out）；异常时置 out=0 并返回 false
 */
bool ALG_LADRC_Calculate(ALG_LADRC_SecondOrder_t *adrc, float measurement);

/**
 * @brief 外部存在二次限幅/覆盖时，显式传入上一周期实际施加的控制量
 * @param adrc          LADRC 实例指针
 * @param measurement   当前周期传感器位置测量值 y[k]
 * @param applied_input 上一周期实际施加到执行器的控制量 u[k-1]（避免观测器抗饱和失效）
 * @return              计算成功返回 true（结果保存在 adrc->out）；异常时置 out=0 并返回 false
 */
bool ALG_LADRC_CalculateWithInput(ALG_LADRC_SecondOrder_t *adrc, float measurement, float applied_input);

#ifdef __cplusplus
}
#endif

#endif /* ALG_ADRC_H */
