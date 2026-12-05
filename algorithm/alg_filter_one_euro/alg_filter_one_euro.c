/**
 * @file alg_filter_one_euro.c
 * @brief One Euro 自适应低通滤波器实现（纯 C11 移植自 MermaidFAR/H7_BSP）
 */

#include "alg_filter_one_euro.h"

bool ALG_OneEuro_Init(ALG_OneEuro_t *f, float min_cutoff_hz, float beta,
                      float d_cutoff_hz, float d_t)
{
    if (f == NULL ||
        alg_is_invalid_float(min_cutoff_hz) ||
        alg_is_invalid_float(beta) ||
        alg_is_invalid_float(d_cutoff_hz) ||
        alg_is_invalid_float(d_t) ||
        min_cutoff_hz <= 0.0f || beta < 0.0f ||
        d_cutoff_hz <= 0.0f || d_t <= 0.0f)
    {
        return false;
    }

    const float sampling_hz = 1.0f / d_t;
    const float derivative_alpha =
        1.0f / (1.0f + sampling_hz / (2.0f * ALG_PI * d_cutoff_hz));
    const float min_alpha =
        1.0f / (1.0f + sampling_hz / (2.0f * ALG_PI * min_cutoff_hz));

    if (alg_is_invalid_float(sampling_hz) ||
        alg_is_invalid_float(derivative_alpha) || derivative_alpha <= 0.0f ||
        alg_is_invalid_float(min_alpha) || min_alpha <= 0.0f)
    {
        return false;
    }

    f->min_cutoff_hz = min_cutoff_hz;
    f->beta = beta;
    f->sampling_hz = sampling_hz;
    f->derivative_alpha = derivative_alpha;
    f->now = 0.0f;
    f->derivative_out = 0.0f;
    f->out = 0.0f;
    f->initialized = false;
    return true;
}

void ALG_OneEuro_Reset(ALG_OneEuro_t *f, float value)
{
    if (f == NULL || alg_is_invalid_float(value))
    {
        return;
    }

    f->now = value;
    f->out = value;
    f->derivative_out = 0.0f;
    f->initialized = true;
}

void ALG_OneEuro_SetNow(ALG_OneEuro_t *f, float now)
{
    if (f == NULL || alg_is_invalid_float(now))
    {
        return;
    }

    f->now = now;
    if (!f->initialized)
    {
        ALG_OneEuro_Reset(f, now);
    }
}

void ALG_OneEuro_Calculate(ALG_OneEuro_t *f)
{
    if (f == NULL || !f->initialized)
    {
        return;
    }

    const float derivative = (f->now - f->out) * f->sampling_hz;
    const float next_d_out = f->derivative_out + f->derivative_alpha * (derivative - f->derivative_out);
    const float cutoff = f->min_cutoff_hz + f->beta * fabsf(next_d_out);
    const float alpha = 1.0f / (1.0f + f->sampling_hz / (2.0f * ALG_PI * cutoff));
    const float next_out = f->out + alpha * (f->now - f->out);

    if (alg_is_invalid_float(next_d_out) || alg_is_invalid_float(next_out))
    {
        return;
    }

    f->derivative_out = next_d_out;
    f->out = next_out;
}

float ALG_OneEuro_Update(ALG_OneEuro_t *f, float now)
{
    if (f == NULL)
    {
        return 0.0f;
    }
    ALG_OneEuro_SetNow(f, now);
    ALG_OneEuro_Calculate(f);
    return f->out;
}
