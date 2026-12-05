/**
 * @file alg_filter_alpha_beta.c
 * @brief 固定周期与变步长标量 Alpha-Beta 滤波器实现（纯 C11 移植自 MermaidFAR/H7_BSP）
 */

#include "alg_filter_alpha_beta.h"

static void alpha_beta_calc_gains(float tau, float d_t, float *alpha, float *beta)
{
    const float step = d_t / tau;
    /* 计算 1 - exp(-step)：小步长改用 4 阶泰勒展开，避免相近数相减丢失有效精度 */
    const float pole_dist = (step < 0.01f)
                                ? step * (1.0f - step * (0.5f - step * (1.0f / 6.0f - step / 24.0f)))
                                : (1.0f - expf(-step));
    *alpha = pole_dist * (2.0f - pole_dist);
    *beta = pole_dist * pole_dist;
}

static bool alpha_beta_update_state(ALG_AlphaBeta_t *f, float measurement,
                                    float d_t, float alpha, float velocity_gain)
{
    if (!f->initialized)
    {
        f->position = measurement;
        f->velocity = 0.0f;
        f->initialized = true;
        return true;
    }

    const float predicted = f->position + f->velocity * d_t;
    const float residual = measurement - predicted;
    const float next_pos = predicted + alpha * residual;
    const float next_vel = f->velocity + velocity_gain * residual;
    if (alg_is_invalid_float(next_pos) || alg_is_invalid_float(next_vel))
    {
        return false;
    }

    f->position = next_pos;
    f->velocity = next_vel;
    return true;
}

bool ALG_AlphaBeta_Init(ALG_AlphaBeta_t *f, float tau, float d_t)
{
    if (f == NULL ||
        alg_is_invalid_float(tau) || alg_is_invalid_float(d_t) ||
        tau <= 0.0f || d_t <= 0.0f)
    {
        return false;
    }

    float alpha = 0.0f;
    float beta = 0.0f;
    alpha_beta_calc_gains(tau, d_t, &alpha, &beta);
    const float vel_gain = beta / d_t;
    if (alg_is_invalid_float(alpha) || alg_is_invalid_float(beta) ||
        alg_is_invalid_float(vel_gain))
    {
        return false;
    }

    f->tau = tau;
    f->d_t = d_t;
    f->alpha = alpha;
    f->beta = beta;
    f->velocity_gain = vel_gain;
    ALG_AlphaBeta_Reset(f);
    return true;
}

bool ALG_AlphaBeta_InitGain(ALG_AlphaBeta_t *f, float alpha, float beta, float d_t)
{
    if (f == NULL ||
        alg_is_invalid_float(alpha) || alg_is_invalid_float(beta) ||
        alg_is_invalid_float(d_t) ||
        alpha <= 0.0f || alpha > 1.0f ||
        beta < 0.0f || beta > 2.0f || d_t <= 0.0f)
    {
        return false;
    }

    const float vel_gain = beta / d_t;
    if (alg_is_invalid_float(vel_gain))
    {
        return false;
    }

    f->tau = 0.0f;
    f->d_t = d_t;
    f->alpha = alpha;
    f->beta = beta;
    f->velocity_gain = vel_gain;
    ALG_AlphaBeta_Reset(f);
    return true;
}

void ALG_AlphaBeta_Reset(ALG_AlphaBeta_t *f)
{
    if (f == NULL)
    {
        return;
    }
    f->now = NAN;
    f->position = 0.0f;
    f->velocity = 0.0f;
    f->initialized = false;
}

void ALG_AlphaBeta_ResetState(ALG_AlphaBeta_t *f, float position, float velocity)
{
    if (f == NULL || alg_is_invalid_float(position) || alg_is_invalid_float(velocity))
    {
        return;
    }
    f->now = NAN;
    f->position = position;
    f->velocity = velocity;
    f->initialized = true;
}

void ALG_AlphaBeta_SetNow(ALG_AlphaBeta_t *f, float now)
{
    if (f == NULL)
    {
        return;
    }
    f->now = now;
}

void ALG_AlphaBeta_Calculate(ALG_AlphaBeta_t *f)
{
    if (f == NULL || f->d_t <= 0.0f || alg_is_invalid_float(f->now))
    {
        return;
    }
    (void)alpha_beta_update_state(f, f->now, f->d_t, f->alpha, f->velocity_gain);
}

bool ALG_AlphaBeta_Update(ALG_AlphaBeta_t *f, float measurement, float d_t)
{
    if (f == NULL || f->d_t <= 0.0f ||
        alg_is_invalid_float(measurement) ||
        alg_is_invalid_float(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    float alpha = f->alpha;
    float beta = f->beta;
    if (f->tau > 0.0f)
    {
        alpha_beta_calc_gains(f->tau, d_t, &alpha, &beta);
    }
    return alpha_beta_update_state(f, measurement, d_t, alpha, beta / d_t);
}

float ALG_AlphaBeta_PredictPosition(const ALG_AlphaBeta_t *f, float delta_t)
{
    if (f == NULL)
    {
        return 0.0f;
    }
    if (!f->initialized || alg_is_invalid_float(delta_t) || delta_t < 0.0f)
    {
        return f->position;
    }

    const float predicted = f->position + f->velocity * delta_t;
    return isfinite(predicted) ? predicted : f->position;
}
