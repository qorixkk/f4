/**
 * @file alg_filter_iir.c
 * @brief 一阶低通 / 二阶陷波 / 二阶低通 IIR 滤波器 (纯 C 移植自 H7_BSP)
 *
 * 设计要点：
 *   1. 一阶低通采用匹配极点法（alpha = 1 - exp(-2*pi*fc/fs)），相比后向欧拉近似
 *      在较高截止频率下频率响应更准确且天然保证 alpha ∈ [0, 1] 稳定；
 *   2. 二阶陷波与二阶低通均采用 RBJ Biquad 双线性变换系数与直接 I 型结构，
 *      且全部系数除以 a0 归一化；
 *   3. 所有滤波器在 Init 后默认未初始化（initialized = false），首次收到有效样本时
 *      自动用该样本填充历史状态，避免上电时输出从 0 缓慢爬坡；
 *   4. 所有更新入口均屏蔽 NaN/Inf，二阶滤波器若中间递推发散会自动复位至当前输入。
 */

#include "alg_filter_iir.h"

/* ======================= 一阶 IIR 低通 ======================= */

/**
 * @brief 初始化一阶低通滤波器系数
 * @note  参数非法或 <= 0 时退化为 alpha = 1.0f（直通模式），保证系统仍可安全运行。
 */
void ALG_IIR_FirstOrder_Init(ALG_IIR_FirstOrder_t *f, float cutoff_hz, float sample_hz)
{
    if (f == NULL)
    {
        return;
    }

    if (alg_is_invalid_float(cutoff_hz) || alg_is_invalid_float(sample_hz) ||
        cutoff_hz <= 0.0f || sample_hz <= 0.0f)
    {
        /* 非法参数时退化为直通，不做衰减 */
        f->alpha = 1.0f;
    }
    else
    {
        /* 将截止频率限幅在奈奎斯特频率 [0, fs/2] 内，再按匹配极点法计算 alpha */
        const float clamped_cutoff = alg_constrain_f32(cutoff_hz, 0.0f, sample_hz * 0.5f);
        f->alpha = 1.0f - expf(-2.0f * ALG_PI * clamped_cutoff / sample_hz);
        f->alpha = alg_constrain_f32(f->alpha, 0.0f, 1.0f);
    }

    /* 清空状态并等待首帧对齐 */
    f->now = 0.0f;
    f->out = 0.0f;
    f->initialized = false;
}

/**
 * @brief 显式设定一阶低通滤波器的初值并立即标记为已初始化
 */
void ALG_IIR_FirstOrder_Reset(ALG_IIR_FirstOrder_t *f, float value)
{
    if (f == NULL)
    {
        return;
    }
    f->now = value;
    f->out = value;
    f->initialized = true;
}

/**
 * @brief 写入本周期新采样值；首次有效输入时直接令 out = now 消除启动瞬态
 */
void ALG_IIR_FirstOrder_SetNow(ALG_IIR_FirstOrder_t *f, float now)
{
    if (f == NULL || alg_is_invalid_float(now))
    {
        return;
    }
    f->now = now;
    if (!f->initialized)
    {
        f->out = now;
        f->initialized = true;
    }
}

/**
 * @brief 执行一阶低通递推：y[k] = y[k-1] + alpha * (x[k] - y[k-1])
 * @note  增量写法比 alpha*x + (1-alpha)*y 少一次乘法，且稳态 x == y 时无舍入漂移。
 */
void ALG_IIR_FirstOrder_Calculate(ALG_IIR_FirstOrder_t *f)
{
    if (f == NULL || !f->initialized)
    {
        return;
    }
    f->out += f->alpha * (f->now - f->out);
}

/**
 * @brief 一步完成输入写入、滤波计算并返回当前输出
 */
float ALG_IIR_FirstOrder_Update(ALG_IIR_FirstOrder_t *f, float now)
{
    if (f == NULL)
    {
        return 0.0f;
    }
    ALG_IIR_FirstOrder_SetNow(f, now);
    ALG_IIR_FirstOrder_Calculate(f);
    return f->out;
}

/* ======================= 二阶 IIR 陷波 ======================= */

/**
 * @brief 初始化二阶 Biquad 陷波滤波器系数（RBJ 配方）
 *
 * 连续域陷波传递函数经双线性变换并按 a0 = 1 + alpha 归一化后：
 *   b0 = b2 = 1 / (1 + alpha)
 *   b1 = a1 = -2 * cos(omega) / (1 + alpha)
 *   a2      = (1 - alpha) / (1 + alpha)
 * 其中 omega = 2 * pi * center_hz / sample_hz，alpha = sin(omega) / (2 * Q)。
 */
void ALG_IIR_Notch_Init(ALG_IIR_Notch_t *f, float center_hz, float sample_hz, float quality_factor)
{
    if (f == NULL)
    {
        return;
    }

    /* 默认设为直通系数，参数不合法时直接保持安全直通 */
    f->b0 = 1.0f;
    f->b1 = 0.0f;
    f->b2 = 0.0f;
    f->a1 = 0.0f;
    f->a2 = 0.0f;

    /* 严格校验：频率须在开区间 (0, fs/2) 内，品质因数 Q > 0 */
    const bool valid = !alg_is_invalid_float(center_hz) &&
                       !alg_is_invalid_float(sample_hz) &&
                       !alg_is_invalid_float(quality_factor) &&
                       center_hz > 0.0f &&
                       sample_hz > 0.0f &&
                       center_hz < sample_hz * 0.5f &&
                       quality_factor > 0.0f;

    if (valid)
    {
        const float omega = 2.0f * ALG_PI * center_hz / sample_hz;
        const float cosine = cosf(omega);
        const float alpha = sinf(omega) / (2.0f * quality_factor);
        const float inv_a0 = 1.0f / (1.0f + alpha);

        f->b0 = inv_a0;
        f->b1 = -2.0f * cosine * inv_a0;
        f->b2 = inv_a0;
        f->a1 = f->b1;
        f->a2 = (1.0f - alpha) * inv_a0;
    }

    /* 清空延时线并等待首帧对齐 */
    f->now = 0.0f;
    f->input_1 = 0.0f;
    f->input_2 = 0.0f;
    f->output_1 = 0.0f;
    f->output_2 = 0.0f;
    f->out = 0.0f;
    f->initialized = false;
}

/**
 * @brief 用稳态常值填满二阶陷波器的全部延时单元（保证直流增益 1 下无初始跳变）
 */
void ALG_IIR_Notch_Reset(ALG_IIR_Notch_t *f, float value)
{
    if (f == NULL)
    {
        return;
    }
    f->now = value;
    f->input_1 = value;
    f->input_2 = value;
    f->output_1 = value;
    f->output_2 = value;
    f->out = value;
    f->initialized = true;
}

/**
 * @brief 写入二阶陷波器本周期输入；首帧自动复位延时线
 */
void ALG_IIR_Notch_SetNow(ALG_IIR_Notch_t *f, float now)
{
    if (f == NULL || alg_is_invalid_float(now))
    {
        return;
    }
    f->now = now;
    if (!f->initialized)
    {
        ALG_IIR_Notch_Reset(f, now);
    }
}

/**
 * @brief 执行二阶陷波器直接 I 型差分方程并推进延时线
 */
void ALG_IIR_Notch_Calculate(ALG_IIR_Notch_t *f)
{
    if (f == NULL || !f->initialized)
    {
        return;
    }

    /* 直接 I 型递推：y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2] - a1*y[k-1] - a2*y[k-2] */
    const float output = f->b0 * f->now + f->b1 * f->input_1 + f->b2 * f->input_2 -
                         f->a1 * f->output_1 - f->a2 * f->output_2;

    /* 数值发散保护：一旦出现 NaN/Inf，立即用当前输入重置延时线防止故障锁死 */
    if (alg_is_invalid_float(output))
    {
        ALG_IIR_Notch_Reset(f, f->now);
        return;
    }

    /* 推进输入/输出延时线并提交当前输出 */
    f->input_2 = f->input_1;
    f->input_1 = f->now;
    f->output_2 = f->output_1;
    f->output_1 = output;
    f->out = output;
}

/**
 * @brief 一步完成陷波器输入写入、递推计算并返回输出
 */
float ALG_IIR_Notch_Update(ALG_IIR_Notch_t *f, float now)
{
    if (f == NULL)
    {
        return 0.0f;
    }
    ALG_IIR_Notch_SetNow(f, now);
    ALG_IIR_Notch_Calculate(f);
    return f->out;
}

/* ======================= 二阶 IIR 低通 ======================= */

/**
 * @brief 初始化二阶 Biquad 低通滤波器系数（RBJ 配方）
 *
 * 归一化系数公式：
 *   numerator = 1 - cos(omega) = 2 * sin^2(omega / 2)
 *   b0 = b2 = (numerator / 2) / (1 + alpha)
 *   b1      = numerator / (1 + alpha)
 *   a1      = -2 * cos(omega) / (1 + alpha)
 *   a2      = (1 - alpha) / (1 + alpha)
 * 使用半角正弦公式 2*sin^2(omega/2) 替代 1 - cos(omega)，
 * 可避免低截止频率（omega 很小）时单精度浮点相减造成的有效位数严重丢失。
 */
void ALG_IIR_LPF2_Init(ALG_IIR_LPF2_t *f, float cutoff_hz, float sample_hz, float quality_factor)
{
    if (f == NULL)
    {
        return;
    }

    /* 默认设为直通系数，参数不合法时直接保持安全直通 */
    f->b0 = 1.0f;
    f->b1 = 0.0f;
    f->b2 = 0.0f;
    f->a1 = 0.0f;
    f->a2 = 0.0f;

    /* 严格校验：截止频率须在开区间 (0, fs/2) 内，品质因数 Q > 0 */
    const bool valid = !alg_is_invalid_float(cutoff_hz) &&
                       !alg_is_invalid_float(sample_hz) &&
                       !alg_is_invalid_float(quality_factor) &&
                       cutoff_hz > 0.0f &&
                       sample_hz > 0.0f &&
                       cutoff_hz < sample_hz * 0.5f &&
                       quality_factor > 0.0f;

    if (valid)
    {
        const float omega = 2.0f * ALG_PI * cutoff_hz / sample_hz;
        const float cosine = cosf(omega);
        const float alpha = sinf(omega) / (2.0f * quality_factor);
        const float inv_a0 = 1.0f / (1.0f + alpha);
        /* 利用三角恒等式 1 - cos(omega) = 2*sin^2(omega/2) 提升低频段浮点精度 */
        const float half_sin = sinf(0.5f * omega);
        const float numerator = 2.0f * half_sin * half_sin;

        f->b0 = 0.5f * numerator * inv_a0;
        f->b1 = numerator * inv_a0;
        f->b2 = f->b0;
        f->a1 = -2.0f * cosine * inv_a0;
        f->a2 = (1.0f - alpha) * inv_a0;
    }

    /* 清空延时线并等待首帧对齐 */
    f->now = 0.0f;
    f->input_1 = 0.0f;
    f->input_2 = 0.0f;
    f->output_1 = 0.0f;
    f->output_2 = 0.0f;
    f->out = 0.0f;
    f->initialized = false;
}

/**
 * @brief 用稳态常值填满二阶低通滤波器的全部延时单元
 */
void ALG_IIR_LPF2_Reset(ALG_IIR_LPF2_t *f, float value)
{
    if (f == NULL)
    {
        return;
    }
    f->now = value;
    f->input_1 = value;
    f->input_2 = value;
    f->output_1 = value;
    f->output_2 = value;
    f->out = value;
    f->initialized = true;
}

/**
 * @brief 写入二阶低通滤波器本周期输入；首帧自动复位延时线
 */
void ALG_IIR_LPF2_SetNow(ALG_IIR_LPF2_t *f, float now)
{
    if (f == NULL || alg_is_invalid_float(now))
    {
        return;
    }
    f->now = now;
    if (!f->initialized)
    {
        ALG_IIR_LPF2_Reset(f, now);
    }
}

/**
 * @brief 执行二阶低通滤波器直接 I 型差分方程并推进延时线
 */
void ALG_IIR_LPF2_Calculate(ALG_IIR_LPF2_t *f)
{
    if (f == NULL || !f->initialized)
    {
        return;
    }

    /* 直接 I 型递推：y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2] - a1*y[k-1] - a2*y[k-2] */
    const float output = f->b0 * f->now + f->b1 * f->input_1 + f->b2 * f->input_2 -
                         f->a1 * f->output_1 - f->a2 * f->output_2;

    /* 数值发散保护：一旦出现 NaN/Inf，立即用当前输入重置延时线 */
    if (alg_is_invalid_float(output))
    {
        ALG_IIR_LPF2_Reset(f, f->now);
        return;
    }

    /* 推进输入/输出延时线并提交当前输出 */
    f->input_2 = f->input_1;
    f->input_1 = f->now;
    f->output_2 = f->output_1;
    f->output_1 = output;
    f->out = output;
}

/**
 * @brief 一步完成二阶低通滤波器输入写入、递推计算并返回输出
 */
float ALG_IIR_LPF2_Update(ALG_IIR_LPF2_t *f, float now)
{
    if (f == NULL)
    {
        return 0.0f;
    }
    ALG_IIR_LPF2_SetNow(f, now);
    ALG_IIR_LPF2_Calculate(f);
    return f->out;
}
