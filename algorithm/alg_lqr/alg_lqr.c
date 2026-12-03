/**
 * @file alg_lqr.c
 * @brief 定长全状态反馈 LQR 控制器 (纯 C 移植自 H7_BSP)
 *
 * 计算流程：
 *   1. 初始化阶段一次性校验维度范围、限幅区间 u_min <= u_max 与增益矩阵有限性；
 *   2. 周期执行时，先计算状态误差向量 err = x_ref - x_now；
 *   3. 逐控制通道做行向量点积 sum = K[i, :] · err，并做逐通道限幅；
 *   4. 任一误差或乘累加结果出现 NaN/Inf 时，立即触发安全回零（限幅后的 0）并返回 false。
 */

#include "alg_lqr.h"

/**
 * @brief 将全部控制通道输出置为“经 [u_min, u_max] 裁剪后的零值”（安全回零）
 * @note  若某通道限幅区间不包含 0（如单向推力 [0.1, 1.0]），会自动钳位到最近合法边界。
 */
static void lqr_set_zero_out(ALG_LQR_t *lqr)
{
    for (int i = 0; i < lqr->control_dim; ++i)
    {
        lqr->out[i] = alg_constrain_f32(0.0f, lqr->u_min[i], lqr->u_max[i]);
    }
}

/**
 * @brief 初始化 LQR 控制器：校验全部参数、拷贝矩阵与限幅并清零状态
 */
bool ALG_LQR_Init(ALG_LQR_t *lqr, int state_dim, int control_dim,
                  const float *gain_k, const float *u_min, const float *u_max)
{
    /* 1. 指针与维度合法性检查 */
    if (lqr == NULL || gain_k == NULL || u_min == NULL || u_max == NULL ||
        state_dim <= 0 || state_dim > ALG_LQR_MAX_STATE_DIM ||
        control_dim <= 0 || control_dim > ALG_LQR_MAX_CTRL_DIM)
    {
        return false;
    }

    /* 2. 校验上下限数组有限且满足 u_min[i] <= u_max[i] */
    if (!alg_vec_is_finite(u_min, control_dim) || !alg_vec_is_finite(u_max, control_dim))
    {
        return false;
    }
    for (int i = 0; i < control_dim; ++i)
    {
        if (u_min[i] > u_max[i])
        {
            return false;
        }
    }

    /* 3. 校验增益矩阵全部元素为有限浮点数 */
    if (!alg_vec_is_finite(gain_k, control_dim * state_dim))
    {
        return false;
    }

    /* 4. 整块清零后写入有效配置，并设置初始安全输出 */
    memset(lqr, 0, sizeof(*lqr));
    lqr->state_dim = state_dim;
    lqr->control_dim = control_dim;
    memcpy(lqr->k, gain_k, sizeof(float) * (size_t)(control_dim * state_dim));
    memcpy(lqr->u_min, u_min, sizeof(float) * (size_t)control_dim);
    memcpy(lqr->u_max, u_max, sizeof(float) * (size_t)control_dim);
    lqr_set_zero_out(lqr);
    lqr->initialized = true;
    return true;
}

/**
 * @brief 在线替换增益矩阵 K（不清空当前参考/实测状态），适用于变工况增益调度
 */
bool ALG_LQR_SetGain(ALG_LQR_t *lqr, const float *gain_k)
{
    if (lqr == NULL || !lqr->initialized || gain_k == NULL ||
        !alg_vec_is_finite(gain_k, lqr->control_dim * lqr->state_dim))
    {
        return false;
    }
    memcpy(lqr->k, gain_k, sizeof(float) * (size_t)(lqr->control_dim * lqr->state_dim));
    return true;
}

/**
 * @brief 拷贝新的期望参考状态向量 x_ref
 */
void ALG_LQR_SetRef(ALG_LQR_t *lqr, const float *x_ref)
{
    if (lqr == NULL || !lqr->initialized || x_ref == NULL)
    {
        return;
    }
    memcpy(lqr->x_ref, x_ref, sizeof(float) * (size_t)lqr->state_dim);
}

/**
 * @brief 拷贝新的实测/估计状态向量 x_now
 */
void ALG_LQR_SetNow(ALG_LQR_t *lqr, const float *x_now)
{
    if (lqr == NULL || !lqr->initialized || x_now == NULL)
    {
        return;
    }
    memcpy(lqr->x_now, x_now, sizeof(float) * (size_t)lqr->state_dim);
}

/**
 * @brief 执行全状态反馈计算：out[i] = clip(sum_j K[i][j] * (x_ref[j] - x_now[j]), u_min[i], u_max[i])
 */
bool ALG_LQR_Calculate(ALG_LQR_t *lqr)
{
    if (lqr == NULL || !lqr->initialized)
    {
        return false;
    }

    /* 1. 计算状态误差向量，同时检测 x_ref / x_now 中的 NaN/Inf 或相减溢出 */
    float err[ALG_LQR_MAX_STATE_DIM];
    for (int j = 0; j < lqr->state_dim; ++j)
    {
        err[j] = lqr->x_ref[j] - lqr->x_now[j];
        if (!isfinite(err[j]))
        {
            lqr_set_zero_out(lqr);
            return false;
        }
    }

    /* 2. 逐控制通道执行矩阵-向量乘法并限幅 */
    for (int i = 0; i < lqr->control_dim; ++i)
    {
        float sum = 0.0f;
        /* 定位 K 矩阵第 i 行首地址（行优先存储） */
        const float *row = &lqr->k[i * lqr->state_dim];
        for (int j = 0; j < lqr->state_dim; ++j)
        {
            sum += row[j] * err[j];
        }
        /* 若累加溢出则全部输出安全回零 */
        if (!isfinite(sum))
        {
            lqr_set_zero_out(lqr);
            return false;
        }
        lqr->out[i] = alg_constrain_f32(sum, lqr->u_min[i], lqr->u_max[i]);
    }
    return true;
}
