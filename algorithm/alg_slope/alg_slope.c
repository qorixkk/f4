/**
 * @file alg_slope.c
 * @brief 斜坡速度/位置规划函数实现（纯 C11 移植自 MermaidFAR/H7_BSP）
 */

#include "alg_slope.h"

void ALG_Slope_Init(ALG_Slope_t *s, float increase_value, float decrease_value,
                    ALG_SlopeFirst_e slope_first)
{
    if (s == NULL)
    {
        return;
    }

    memset(s, 0, sizeof(*s));
    s->increase_value = (alg_is_invalid_float(increase_value) || increase_value < 0.0f) ? 0.0f : increase_value;
    s->decrease_value = (alg_is_invalid_float(decrease_value) || decrease_value < 0.0f) ? 0.0f : decrease_value;
    s->slope_first = slope_first;
}

void ALG_Slope_Reset(ALG_Slope_t *s, float value)
{
    if (s == NULL || alg_is_invalid_float(value))
    {
        return;
    }
    s->out = value;
    s->now_planning = value;
    s->now_real = value;
    s->target = value;
}

void ALG_Slope_SetTarget(ALG_Slope_t *s, float target)
{
    if (s == NULL || alg_is_invalid_float(target))
    {
        return;
    }
    s->target = target;
}

void ALG_Slope_SetNowReal(ALG_Slope_t *s, float now_real)
{
    if (s == NULL || alg_is_invalid_float(now_real))
    {
        return;
    }
    s->now_real = now_real;
}

void ALG_Slope_SetStep(ALG_Slope_t *s, float increase_value, float decrease_value)
{
    if (s == NULL)
    {
        return;
    }
    s->increase_value = (alg_is_invalid_float(increase_value) || increase_value < 0.0f) ? 0.0f : increase_value;
    s->decrease_value = (alg_is_invalid_float(decrease_value) || decrease_value < 0.0f) ? 0.0f : decrease_value;
}

void ALG_Slope_Calculate(ALG_Slope_t *s)
{
    if (s == NULL || alg_is_invalid_float(s->target) || alg_is_invalid_float(s->now_real))
    {
        return;
    }

    float start = s->now_planning;
    if (s->slope_first == ALG_SLOPE_FIRST_REAL &&
        ((s->target >= s->now_real && s->now_real >= start) ||
         (s->target <= s->now_real && s->now_real <= start)))
    {
        start = s->now_real;
    }

    const float remaining = s->target - start;
    float next_out = s->target;
    if (remaining > 0.0f)
    {
        const float step = (start < 0.0f) ? s->decrease_value : s->increase_value;
        if (remaining > step)
        {
            next_out = start + step;
        }
    }
    else if (remaining < 0.0f)
    {
        const float step = (start > 0.0f) ? s->decrease_value : s->increase_value;
        if (-remaining > step)
        {
            next_out = start - step;
        }
    }

    if (isfinite(next_out))
    {
        s->out = next_out;
        s->now_planning = next_out;
    }
}

float ALG_Slope_Update(ALG_Slope_t *s, float target, float now_real)
{
    if (s == NULL)
    {
        return 0.0f;
    }
    ALG_Slope_SetTarget(s, target);
    ALG_Slope_SetNowReal(s, now_real);
    ALG_Slope_Calculate(s);
    return s->out;
}
