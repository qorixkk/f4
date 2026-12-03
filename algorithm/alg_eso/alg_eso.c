/**
 * @file alg_eso.c
 * @brief 一阶与二阶线性扩张状态观测器 (LESO，纯 C 移植自 H7_BSP)
 *
 * 实现要点：
 *   1. 采用离散现行观测器（Current Observer）：先利用上一拍实际控制量 u[k-1] 做一步预测，
 *      再用当前测量值 y[k] 与预测值的残差（新息）校正本拍状态与总扰动估计；
 *   2. 极点配置采用零阶保持（ZOH）精确映射 p = exp(-omega_o * d_t)，将离散观测误差
 *      极点全部配置在 z = p 处，相比前向欧拉法在较高带宽下仍能保持数值稳定；
 *   3. 全部中间计算先在局部变量完成，通过 isfinite() 校验后再原子写回结构体，
 *      防止单次异常测量（NaN/Inf）污染观测器历史状态。
 */

#include "alg_eso.h"

/**
 * @brief 校验基础参数并计算 1/b0 与离散极点距 1 的距离 (1 - exp(-omega_o * d_t))
 *
 * @param b0            名义控制增益（非零有限值）
 * @param omega_o       观测器带宽（rad/s，正有限值）
 * @param d_t           采样周期（s，正有限值）
 * @param inverse       输出 1 / b0
 * @param pole_distance 输出 beta = 1 - p = 1 - exp(-omega_o * d_t) ∈ (0, 1]
 * @return              全部计算合法返回 true，否则返回 false
 */
static bool eso_get_pole_distance(float b0, float omega_o, float d_t, float *inverse, float *pole_distance)
{
    /* 基础参数合法性检查：b0 不能为 0，omega_o 和 d_t 必须为正数 */
    if (!isfinite(b0) || b0 == 0.0f || !isfinite(omega_o) || omega_o <= 0.0f ||
        !isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega_o * d_t;
    if (!isfinite(bandwidth_step) || bandwidth_step <= 0.0f)
    {
        return false;
    }

    *inverse = 1.0f / b0;
    /* 使用 -expm1f(-x) 计算 1 - exp(-x)，避免 x 很小时发生相近数相减的浮点精度损失 */
    *pole_distance = -expm1f(-bandwidth_step);
    return isfinite(*inverse) && *pole_distance > 0.0f && *pole_distance <= 1.0f;
}

/**
 * @brief 初始化一阶线性扩张状态观测器 (y' = b0*u + f)
 * @note  离散误差特征多项式配置为 (z - p)^2，其中 p = exp(-omega_o * d_t)，beta = 1 - p：
 *          l1 = 1 - p^2       = beta * (2 - beta)
 *          l2 = (1 - p)^2 / dt = beta^2 / dt
 */
bool ALG_ESO_FirstOrder_Init(ALG_ESO_FirstOrder_t *eso, float b0, float omega_o, float d_t)
{
    if (eso == NULL)
    {
        return false;
    }

    float inverse = 0.0f;
    float pole_distance = 0.0f;
    if (!eso_get_pole_distance(b0, omega_o, d_t, &inverse, &pole_distance))
    {
        return false;
    }

    /* 按二阶误差矩阵（一阶对象 + 1 个扩张扰动状态）的精确极点配置公式计算增益 */
    const float l1 = pole_distance * (2.0f - pole_distance);
    const float l2 = pole_distance * (pole_distance / d_t);
    if (!isfinite(l2) || l2 <= 0.0f)
    {
        return false;
    }

    /* 参数全部有效后再写入实例，并复位初始状态为 0 */
    eso->b0 = b0;
    eso->b0_inv = inverse;
    eso->d_t = d_t;
    eso->l1 = l1;
    eso->l2 = l2;
    return ALG_ESO_FirstOrder_Reset(eso, 0.0f);
}

/**
 * @brief 复位一阶观测器内部状态（z1 设为 initial_y，扰动与补偿量清零）
 */
bool ALG_ESO_FirstOrder_Reset(ALG_ESO_FirstOrder_t *eso, float initial_y)
{
    if (eso == NULL || !isfinite(initial_y))
    {
        return false;
    }
    eso->z1 = initial_y;
    eso->z2 = 0.0f;
    eso->compensation = 0.0f;
    return true;
}

/**
 * @brief 一阶观测器单周期预测与校正
 * @note  执行步骤：
 *        1. 预测：y_hat = z1[k-1] + (z2[k-1] + b0 * u[k-1]) * d_t
 *        2. 新息：error = y[k] - y_hat
 *        3. 校正：z1[k] = y_hat + l1 * error，z2[k] = z2[k-1] + l2 * error
 *        4. 折算：compensation = z2[k] / b0（与控制量 u 同量纲）
 */
bool ALG_ESO_FirstOrder_Update(ALG_ESO_FirstOrder_t *eso, float measurement, float applied_input)
{
    if (eso == NULL)
    {
        return false;
    }
    /* 1. 基于上一拍状态与实际输入进行一步前向预测 */
    const float predicted = eso->z1 + (eso->z2 + eso->b0 * applied_input) * eso->d_t;
    /* 2. 计算当前测量值与预测值的残差（新息） */
    const float error = measurement - predicted;
    /* 3. 用新息校正状态估计与总扰动估计 */
    const float z1 = predicted + eso->l1 * error;
    const float z2 = eso->z2 + eso->l2 * error;
    /* 4. 将加速度/变化率量纲的总扰动折算为控制输入量纲的补偿量 */
    const float compensation = z2 * eso->b0_inv;
    /* 5. 数值合法性检查，异常时放弃本拍更新以保护内部状态 */
    if (!isfinite(z1) || !isfinite(z2) || !isfinite(compensation))
    {
        return false;
    }
    /* 6. 原子提交本拍估计结果 */
    eso->z1 = z1;
    eso->z2 = z2;
    eso->compensation = compensation;
    return true;
}

/**
 * @brief 初始化二阶线性扩张状态观测器 (y'' = b0*u + f)
 * @note  离散误差特征多项式配置为 (z - p)^3，其中 p = exp(-omega_o * d_t)，beta = 1 - p：
 *          l1 = 1 - p^3                  = beta * (1 + p + p^2)
 *          l2 = 1.5 * (1 - p)^2*(1 + p)/dt
 *          l3 = (1 - p)^3 / dt^2
 */
bool ALG_ESO_SecondOrder_Init(ALG_ESO_SecondOrder_t *eso, float b0, float omega_o, float d_t)
{
    if (eso == NULL)
    {
        return false;
    }

    float inverse = 0.0f;
    float pole_distance = 0.0f;
    if (!eso_get_pole_distance(b0, omega_o, d_t, &inverse, &pole_distance))
    {
        return false;
    }

    /* 按三阶误差矩阵（二阶对象位置/速度 + 1 个扩张扰动状态）的精确极点配置公式计算增益 */
    const float pole = 1.0f - pole_distance;
    const float rate = pole_distance / d_t;
    const float l1 = pole_distance * (1.0f + pole + pole * pole);
    const float l2 = (1.5f * rate) * (pole_distance * (1.0f + pole));
    const float l3 = (rate * pole_distance) * rate;
    if (!isfinite(l2) || l2 <= 0.0f || !isfinite(l3) || l3 <= 0.0f)
    {
        return false;
    }

    /* 参数全部有效后再写入实例，并复位初始状态为 0 */
    eso->b0 = b0;
    eso->b0_inv = inverse;
    eso->d_t = d_t;
    eso->l1 = l1;
    eso->l2 = l2;
    eso->l3 = l3;
    return ALG_ESO_SecondOrder_Reset(eso, 0.0f, 0.0f);
}

/**
 * @brief 复位二阶观测器内部状态（z1=initial_y，z2=initial_dy，扰动与补偿量清零）
 */
bool ALG_ESO_SecondOrder_Reset(ALG_ESO_SecondOrder_t *eso, float initial_y, float initial_dy)
{
    if (eso == NULL || !isfinite(initial_y) || !isfinite(initial_dy))
    {
        return false;
    }
    eso->z1 = initial_y;
    eso->z2 = initial_dy;
    eso->z3 = 0.0f;
    eso->compensation = 0.0f;
    return true;
}

/**
 * @brief 二阶观测器单周期预测与校正
 * @note  假设采样周期内加速度 a = z3 + b0 * u[k-1] 恒定（ZOH 匀加速运动学）：
 *        1. 速度增量：delta_v = (z3[k-1] + b0 * u[k-1]) * d_t
 *        2. 位置预测：y_hat   = z1[k-1] + d_t * (z2[k-1] + 0.5 * delta_v)
 *        3. 测量新息：error   = y[k] - y_hat
 *        4. 现行校正：z1[k] = y_hat + l1 * error
 *                     z2[k] = z2[k-1] + delta_v + l2 * error
 *                     z3[k] = z3[k-1] + l3 * error
 *        5. 扰动折算：compensation = z3[k] / b0
 */
bool ALG_ESO_SecondOrder_Update(ALG_ESO_SecondOrder_t *eso, float measurement, float applied_input)
{
    if (eso == NULL)
    {
        return false;
    }
    /* 1. ZOH 匀加速一步预测（包含 0.5 * a * dt^2 项，精度高于简单欧拉预测） */
    const float delta_velocity = (eso->z3 + eso->b0 * applied_input) * eso->d_t;
    const float predicted_position = eso->z1 + eso->d_t * (eso->z2 + 0.5f * delta_velocity);
    /* 2. 计算当前位置测量值与预测位置的新息 */
    const float error = measurement - predicted_position;
    /* 3. 用新息同时校正位置、速度与总扰动估计 */
    const float z1 = predicted_position + eso->l1 * error;
    const float z2 = eso->z2 + delta_velocity + eso->l2 * error;
    const float z3 = eso->z3 + eso->l3 * error;
    /* 4. 将总扰动折算为控制输入量纲的补偿量 */
    const float compensation = z3 * eso->b0_inv;
    /* 5. 数值合法性检查，异常时保持旧状态不变 */
    if (!isfinite(z1) || !isfinite(z2) || !isfinite(z3) || !isfinite(compensation))
    {
        return false;
    }
    /* 6. 原子提交本拍估计结果 */
    eso->z1 = z1;
    eso->z2 = z2;
    eso->z3 = z3;
    eso->compensation = compensation;
    return true;
}
