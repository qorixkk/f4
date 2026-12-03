/**
 * @file alg_eso.h
 * @brief 一阶与二阶线性扩张状态观测器 (LESO，纯 C 移植自 H7_BSP)
 *
 * 将被控对象的未建模动态、参数摄动与外部载荷统一归结为“总扰动 f”，
 * 并将其扩张为一个新的状态变量进行实时估计，供上层控制器（如 LADRC、PID）做前馈抵消。
 * 本模块采用零阶保持（ZOH）精确极点配置与“预测-校正”现行观测器结构，
 * 无硬件/RTOS 依赖，无内部静态变量，多实例线程安全。
 */

#ifndef ALG_ESO_H
#define ALG_ESO_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief 一阶模型 y' = b0*u + f 的线性扩张状态观测器 (ZOH 精确极点配置)
 *
 * 典型应用：电机速度环（y 为角速度，u 为电流/转矩指令，f 为负载转矩与摩擦扰动折算的角加速度）。
 */
typedef struct
{
    /* 预计算的离散参数（由 ALG_ESO_FirstOrder_Init 写入） */
    float b0;     /**< 控制增益名义估计值（非零），反映控制量 u 对 y' 的直接影响 */
    float b0_inv; /**< 1 / b0 的缓存值，用于快速计算扰动补偿量，避免每拍除法 */
    float d_t;    /**< 固定控制/采样周期，单位为秒（s），必须大于 0 */
    float l1;     /**< 观测器状态 z1 的校正增益（离散极点配置得到，无量纲） */
    float l2;     /**< 观测器扰动 z2 的校正增益（离散极点配置得到，单位 1/s） */

    /* 运行时估计状态（由 ALG_ESO_FirstOrder_Update 更新） */
    float z1;           /**< 估计状态 y（对原始测量值具有一定低通平滑效果） */
    float z2;           /**< 估计总扰动 f（与 y' 同单位） */
    float compensation; /**< 扰动补偿量 z2 / b0（与 u 同单位，上层从控制量 u 中减去以抵消扰动） */
} ALG_ESO_FirstOrder_t;

/**
 * @brief 二阶模型 y'' = b0*u + f 的线性扩张状态观测器 (ZOH 精确极点配置)
 *
 * 典型应用：云台/关节位置环（y 为角度/位置，y' 为角速度/速度，u 为电流/力矩指令，
 * f 为重力矩、摩擦力与建模误差折算的角加速度）。
 */
typedef struct
{
    /* 预计算的离散参数（由 ALG_ESO_SecondOrder_Init 写入） */
    float b0;     /**< 控制增益名义估计值（非零），反映控制量 u 对 y'' 的直接影响 */
    float b0_inv; /**< 1 / b0 的缓存值，用于快速计算扰动补偿量 */
    float d_t;    /**< 固定控制/采样周期，单位为秒（s），必须大于 0 */
    float l1;     /**< 观测器位置 z1 的校正增益（无量纲） */
    float l2;     /**< 观测器速度 z2 的校正增益（单位 1/s） */
    float l3;     /**< 观测器扰动 z3 的校正增益（单位 1/s^2） */

    /* 运行时估计状态（由 ALG_ESO_SecondOrder_Update 更新） */
    float z1;           /**< 估计位置 y */
    float z2;           /**< 估计速度 y'（可替代数值差分直接用于微分反馈） */
    float z3;           /**< 估计总扰动 f（与 y'' 同单位） */
    float compensation; /**< 扰动补偿量 z3 / b0（与 u 同单位，上层从控制量 u 中减去以抵消扰动） */
} ALG_ESO_SecondOrder_t;

/**
 * @brief 初始化一阶线性扩张状态观测器并清零内部状态
 * @param eso     观测器实例指针
 * @param b0      控制增益名义值（必须为有限非零数，符号与物理增益一致）
 * @param omega_o 观测器带宽（单位 rad/s，必须大于 0）
 * @param d_t     固定采样周期（单位 s，必须大于 0）
 * @return        参数合法且初始化成功返回 true，否则返回 false（不修改实例）
 */
bool ALG_ESO_FirstOrder_Init(ALG_ESO_FirstOrder_t *eso, float b0, float omega_o, float d_t);

/**
 * @brief 复位一阶观测器内部状态（保留已配置的参数）
 * @param eso       观测器实例指针
 * @param initial_y 初始状态估计值 z1（通常传入当前传感器测量值，避免启动瞬间大误差冲击）
 * @return          复位成功返回 true，参数非法返回 false
 */
bool ALG_ESO_FirstOrder_Reset(ALG_ESO_FirstOrder_t *eso, float initial_y);

/**
 * @brief 执行一拍一阶观测器预测与校正
 * @param eso           观测器实例指针
 * @param measurement   当前周期传感器测量值 y[k]
 * @param applied_input 上一周期实际施加到被控对象的控制量 u[k-1]（须为限幅后的实际值）
 * @return              更新成功返回 true；若出现 NaN/Inf 返回 false 并保持原状态不变
 */
bool ALG_ESO_FirstOrder_Update(ALG_ESO_FirstOrder_t *eso, float measurement, float applied_input);

/**
 * @brief 初始化二阶线性扩张状态观测器并清零内部状态
 * @param eso     观测器实例指针
 * @param b0      控制增益名义值（必须为有限非零数，符号与物理增益一致）
 * @param omega_o 观测器带宽（单位 rad/s，必须大于 0）
 * @param d_t     固定采样周期（单位 s，必须大于 0）
 * @return        参数合法且初始化成功返回 true，否则返回 false（不修改实例）
 */
bool ALG_ESO_SecondOrder_Init(ALG_ESO_SecondOrder_t *eso, float b0, float omega_o, float d_t);

/**
 * @brief 复位二阶观测器内部状态（保留已配置的参数）
 * @param eso        观测器实例指针
 * @param initial_y  初始位置估计值 z1（通常传入当前测量位置）
 * @param initial_dy 初始速度估计值 z2（通常传入当前测量速度或 0）
 * @return           复位成功返回 true，参数非法返回 false
 */
bool ALG_ESO_SecondOrder_Reset(ALG_ESO_SecondOrder_t *eso, float initial_y, float initial_dy);

/**
 * @brief 执行一拍二阶观测器预测与校正
 * @param eso           观测器实例指针
 * @param measurement   当前周期传感器位置测量值 y[k]
 * @param applied_input 上一周期实际施加到被控对象的控制量 u[k-1]（须为限幅后的实际值）
 * @return              更新成功返回 true；若出现 NaN/Inf 返回 false 并保持原状态不变
 */
bool ALG_ESO_SecondOrder_Update(ALG_ESO_SecondOrder_t *eso, float measurement, float applied_input);

#ifdef __cplusplus
}
#endif

#endif /* ALG_ESO_H */
