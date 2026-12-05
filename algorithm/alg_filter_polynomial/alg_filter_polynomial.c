/**
 * @file alg_filter_polynomial.c
 * @brief 固定周期标量滑动多项式滤波与微分器实现（纯 C11 移植自 MermaidFAR/H7_BSP）
 */

#include "alg_filter_polynomial.h"

bool ALG_PolyFilter_Init(ALG_PolyFilter_t *f, uint32_t window_size, float d_t,
                         uint32_t polynomial_order)
{
    if (f == NULL ||
        polynomial_order > 3U ||
        window_size <= polynomial_order ||
        window_size > ALG_POLY_MAX_WINDOW_SIZE ||
        alg_is_invalid_float(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    float coefficient[4][ALG_POLY_MAX_WINDOW_SIZE] = {0};
    float coefficient_max[4] = {0};

    const double n = (double)window_size;
    const double half = (n - 1.0) / 2.0;
    const double n_squared = n * n;
    const double norm_1 = n * (n_squared - 1.0) / 12.0;
    const double mean_2 = (n_squared - 1.0) / 12.0;
    const double norm_2 = n * (n_squared - 1.0) * (n_squared - 4.0) / 180.0;
    const double projection_3 = (3.0 * n_squared - 7.0) / 20.0;
    const double norm_3 = n * (n_squared - 1.0) * (n_squared - 4.0) *
                          (n_squared - 9.0) / 2800.0;
    const double sampling_frequency = 1.0 / (double)d_t;

    for (uint32_t i = 0; i < window_size; i++)
    {
        /* 对称采样坐标上的离散正交基，在窗口末端 half 处求值及 1~3 阶导数 */
        const double u = (double)i - half;
        double value[4] = {1.0 / n, 0.0, 0.0, 0.0};
        if (polynomial_order >= 1U)
        {
            const double basis = u / norm_1;
            value[0] += half * basis;
            value[1] += basis;
        }
        if (polynomial_order >= 2U)
        {
            const double basis = (u * u - mean_2) / norm_2;
            value[0] += (half * half - mean_2) * basis;
            value[1] += 2.0 * half * basis;
            value[2] += 2.0 * basis;
        }
        if (polynomial_order >= 3U)
        {
            const double basis = (u * u * u - projection_3 * u) / norm_3;
            value[0] += (half * half * half - projection_3 * half) * basis;
            value[1] += (3.0 * half * half - projection_3) * basis;
            value[2] += 6.0 * half * basis;
            value[3] += 6.0 * basis;
        }

        double scale = 1.0;
        for (uint32_t derivative = 0; derivative <= polynomial_order; derivative++)
        {
            const double scaled = value[derivative] * scale;
            if (fabs(scaled) > (double)FLT_MAX)
            {
                return false;
            }
            const float result = (float)scaled;
            if (alg_is_invalid_float(result))
            {
                return false;
            }
            coefficient[derivative][i] = result;
            if (fabsf(result) > coefficient_max[derivative])
            {
                coefficient_max[derivative] = fabsf(result);
            }
            scale *= sampling_frequency;
        }
    }

    for (uint32_t derivative = 0; derivative <= polynomial_order; derivative++)
    {
        if (coefficient_max[derivative] == 0.0f)
        {
            return false;
        }
    }

    memcpy(f->coefficient, coefficient, sizeof(f->coefficient));
    f->window_size = window_size;
    f->polynomial_order = polynomial_order;
    ALG_PolyFilter_Reset(f, 0.0f);
    return true;
}

void ALG_PolyFilter_Reset(ALG_PolyFilter_t *f, float value)
{
    if (f == NULL || alg_is_invalid_float(value))
    {
        return;
    }

    f->now = value;
    f->out[0] = value;
    f->out[1] = 0.0f;
    f->out[2] = 0.0f;
    f->out[3] = 0.0f;
    f->signal_flag = 0U;
    f->sample_count = 0U;
}

void ALG_PolyFilter_SetNow(ALG_PolyFilter_t *f, float now)
{
    if (f == NULL || alg_is_invalid_float(now))
    {
        return;
    }
    f->now = now;
}

void ALG_PolyFilter_Calculate(ALG_PolyFilter_t *f)
{
    if (f == NULL || f->window_size == 0U || alg_is_invalid_float(f->now))
    {
        return;
    }

    f->input_signal[f->signal_flag] = f->now;
    f->signal_flag++;
    if (f->signal_flag == f->window_size)
    {
        f->signal_flag = 0U;
    }
    if (f->sample_count < f->window_size)
    {
        f->sample_count++;
    }

    f->out[0] = f->now;
    f->out[1] = 0.0f;
    f->out[2] = 0.0f;
    f->out[3] = 0.0f;
    if (f->sample_count < f->window_size)
    {
        return;
    }

    uint32_t coeff_idx = 0U;
    for (uint32_t i = f->signal_flag; i < f->window_size; i++)
    {
        const float diff = f->input_signal[i] - f->now;
        for (uint32_t derivative = 0; derivative <= f->polynomial_order; derivative++)
        {
            f->out[derivative] += f->coefficient[derivative][coeff_idx] * diff;
        }
        coeff_idx++;
    }
    for (uint32_t i = 0; i < f->signal_flag; i++)
    {
        const float diff = f->input_signal[i] - f->now;
        for (uint32_t derivative = 0; derivative <= f->polynomial_order; derivative++)
        {
            f->out[derivative] += f->coefficient[derivative][coeff_idx] * diff;
        }
        coeff_idx++;
    }
}

float ALG_PolyFilter_Update(ALG_PolyFilter_t *f, float now)
{
    if (f == NULL)
    {
        return 0.0f;
    }
    ALG_PolyFilter_SetNow(f, now);
    ALG_PolyFilter_Calculate(f);
    return f->out[0];
}
