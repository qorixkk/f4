/**
 * @file alg_smc.c
 * @brief 单轴二阶对象线性滑模面 + 饱和边界层滑模控制器 (SMC，纯 C 移植自 H7_BSP)
 *
 * 控制律推导摘要：
 *   对象模型：y'' = model + gain * u + d
 *   跟踪误差：e = y_d - y，e' = y_d' - y'
 *   线性滑模面：s = e' + lambda * e
 *   期望趋近律：s' = -k * s - eta * sat(s / boundary)
 *   联立 s' = y_d'' - (model + gain * u + d) + lambda * e'，忽略未知扰动 d 解得：
 *     u = (y_d'' - model + lambda * e' + k * s + eta * sat(s / boundary)) / gain
 */

#include "alg_smc.h"

/**
 * @brief 初始化单轴二阶滑模控制器
 * @note  参数约束：lambda > 0，k >= 0，eta > 0，boundary > 0，gain != 0，out_max >= 0。
 *        初始化成功时同步清零目标、测量、模型项及上次输出。
 */
bool ALG_SMC_Init(ALG_SMC_t *smc, float lambda, float k, float eta,
                  float boundary, float gain, float out_max)
{
    /* 参数合法性与物理边界检查 */
    if (smc == NULL ||
        alg_is_invalid_float(lambda) ||
        alg_is_invalid_float(k) ||
        alg_is_invalid_float(eta) ||
        alg_is_invalid_float(boundary) ||
        alg_is_invalid_float(gain) ||
        alg_is_invalid_float(out_max) ||
        lambda <= 0.0f || k < 0.0f || eta <= 0.0f ||
        boundary <= 0.0f || gain == 0.0f || out_max < 0.0f)
    {
        return false;
    }

    /* 预计算 1 / gain，并防止极小 gain 导致溢出为 Inf */
    const float gain_inv = 1.0f / gain;
    if (alg_is_invalid_float(gain_inv))
    {
        return false;
    }

    /* 写入控制参数 */
    smc->lambda = lambda;
    smc->k = k;
    smc->eta = eta;
    smc->boundary = boundary;
    smc->gain = gain;
    smc->gain_inv = gain_inv;
    smc->out_max = out_max;

    /* 清零输入与输出状态 */
    smc->target = 0.0f;
    smc->target_dot = 0.0f;
    smc->target_ddot = 0.0f;
    smc->now = 0.0f;
    smc->now_dot = 0.0f;
    smc->model = 0.0f;
    smc->surface = 0.0f;
    smc->out = 0.0f;
    return true;
}

/**
 * @brief 在线更新名义控制增益 gain（例如机械臂转动惯量随姿态变化时）
 */
void ALG_SMC_SetGain(ALG_SMC_t *smc, float gain)
{
    if (smc == NULL || gain == 0.0f || alg_is_invalid_float(gain))
    {
        return;
    }
    smc->gain = gain;
    smc->gain_inv = 1.0f / gain;
}

/**
 * @brief 设置期望轨迹（位置、速度与加速度前馈）
 */
void ALG_SMC_SetTarget(ALG_SMC_t *smc, float target, float target_dot, float target_ddot)
{
    if (smc == NULL)
    {
        return;
    }
    smc->target = target;
    smc->target_dot = target_dot;
    smc->target_ddot = target_ddot;
}

/**
 * @brief 设置当前测量状态（位置与速度）
 */
void ALG_SMC_SetNow(ALG_SMC_t *smc, float now, float now_dot)
{
    if (smc == NULL)
    {
        return;
    }
    smc->now = now;
    smc->now_dot = now_dot;
}

/**
 * @brief 设置已知标称动力学项（如重力加速度分量、已知粘性阻尼或观测器估计的扰动）
 */
void ALG_SMC_SetModel(ALG_SMC_t *smc, float model)
{
    if (smc == NULL)
    {
        return;
    }
    smc->model = model;
}

/**
 * @brief 执行一次滑模控制律计算并返回限幅后的控制输出
 * @note  计算步骤：
 *        1. 求位置误差 e 与速度误差 e'，并构造线性滑模面 s = e' + lambda * e；
 *        2. 用饱和函数 sat(s / boundary) ∈ [-1, 1] 平滑切换项，抑制边界层内抖振；
 *        3. 计算指数趋近项 k * s（k == 0 时跳过乘法）；
 *        4. 汇总等效控制 (target_ddot - model + lambda * e') 与趋近控制 (k*s + eta*sat)，
 *           乘以 1/gain 得到控制量 u；
 *        5. 当 out_max > 0 时执行 [-out_max, +out_max] 对称限幅。
 */
float ALG_SMC_Calculate(ALG_SMC_t *smc)
{
    if (smc == NULL)
    {
        return 0.0f;
    }

    /* 1. 计算跟踪误差与线性滑模面 s = e' + lambda * e */
    const float error = smc->target - smc->now;
    const float error_dot = smc->target_dot - smc->now_dot;
    smc->surface = error_dot + smc->lambda * error;

    /* 2. 饱和边界层切换函数 sat(s / boundary) ∈ [-1, 1] */
    const float switching = alg_constrain_f32(smc->surface / smc->boundary, -1.0f, 1.0f);

    /* 3. 指数趋近项 k * s（k == 0 时退化为纯等速趋近律） */
    const float reaching = (smc->k == 0.0f) ? 0.0f : (smc->k * smc->surface);

    /* 4. 等效控制 + 趋近控制，通过 gain_inv 折算到控制输入 u */
    smc->out = (smc->target_ddot - smc->model + smc->lambda * error_dot +
                reaching + smc->eta * switching) * smc->gain_inv;

    /* 5. 对称输出限幅（out_max == 0 表示关闭限幅） */
    if (smc->out_max > 0.0f)
    {
        smc->out = alg_constrain_f32(smc->out, -smc->out_max, smc->out_max);
    }
    return smc->out;
}
