/**
 * @file alg_filter_iir.cpp
 * @brief 一阶低通 / 二阶陷波 / 二阶低通 IIR 滤波器实现（纯 C++20）
 *
 * 设计要点：
 *   1. 一阶低通采用匹配极点法（alpha = 1 - exp(-2*pi*fc/fs)），相比后向欧拉近似
 *      在较高截止频率下频率响应更准确且天然保证 alpha ∈ [0, 1] 稳定；
 *   2. 二阶陷波与二阶低通均采用 RBJ Biquad 双线性变换系数与直接 I 型结构，
 *      且全部系数除以 a0 归一化；
 *   3. 所有滤波器在 init 后默认未初始化（initialized_ = false），首次收到有效样本时
 *      自动用该样本填充历史状态，避免上电时输出从 0 缓慢爬坡；
 *   4. 所有更新入口均屏蔽 NaN/Inf，二阶滤波器若中间递推发散会自动复位至当前输入。
 */

#include "alg_filter_iir.hpp"

#include <cmath>

namespace alg {

/* ======================= 一阶 IIR 低通 ======================= */

/**
 * @brief 构造一阶 IIR 低通滤波器并按截止频率与采样频率初始化
 */
IirFirstOrder::IirFirstOrder(float cutoff_hz, float sample_hz)
{
    init(cutoff_hz, sample_hz);
}

/**
 * @brief 初始化一阶 IIR 低通滤波器系数
 * @param cutoff_hz 截止频率（Hz）
 * @param sample_hz 采样频率（Hz）
 */
void IirFirstOrder::init(float cutoff_hz, float sample_hz)
{
    if (isInvalidFloat(cutoff_hz) || isInvalidFloat(sample_hz) ||
        cutoff_hz <= 0.0f || sample_hz <= 0.0f)
    {
        /* 非法参数时退化为直通，不做衰减 */
        alpha_ = 1.0f;
    }
    else
    {
        /* 将截止频率限幅在奈奎斯特频率 [0, fs/2] 内，再按匹配极点法计算 alpha */
        const float clamped_cutoff = constrain(cutoff_hz, 0.0f, sample_hz * 0.5f);
        alpha_ = 1.0f - std::exp(-2.0f * kPi * clamped_cutoff / sample_hz);
        alpha_ = constrain(alpha_, 0.0f, 1.0f);
    }

    now_ = 0.0f;
    out_ = 0.0f;
    initialized_ = false;
}

/**
 * @brief 将滤波器历史输出复位为指定初值
 */
void IirFirstOrder::reset(float value)
{
    now_ = value;
    out_ = value;
    initialized_ = true;
}

/**
 * @brief 写入当前样本（自动忽略 NaN/Inf，首拍有效样本自动对齐输出）
 */
void IirFirstOrder::setNow(float now)
{
    if (isInvalidFloat(now))
    {
        return;
    }
    now_ = now;
    if (!initialized_)
    {
        out_ = now;
        initialized_ = true;
    }
}

/**
 * @brief 执行一拍一阶指数平滑递推：y[k] = y[k-1] + alpha * (x[k] - y[k-1])
 */
void IirFirstOrder::calculate()
{
    if (!initialized_)
    {
        return;
    }
    out_ += alpha_ * (now_ - out_);
}

/**
 * @brief 写入样本并立即计算返回滤波输出
 */
float IirFirstOrder::update(float now)
{
    setNow(now);
    calculate();
    return out_;
}

/* ======================= 二阶 IIR 陷波 ======================= */

/**
 * @brief 构造二阶 IIR 陷波滤波器并初始化 RBJ Biquad 系数
 */
IirNotch::IirNotch(float center_hz, float sample_hz, float quality_factor)
{
    init(center_hz, sample_hz, quality_factor);
}

/**
 * @brief 初始化二阶陷波滤波器系数（参数非法时退化为全通直通）
 * @param center_hz      陷波中心频率（Hz）
 * @param sample_hz      采样频率（Hz）
 * @param quality_factor 品质因数 Q（越大陷波带宽越窄）
 */
void IirNotch::init(float center_hz, float sample_hz, float quality_factor)
{
    /* 默认设为直通系数，参数不合法时直接保持安全直通 */
    b0_ = 1.0f;
    b1_ = 0.0f;
    b2_ = 0.0f;
    a1_ = 0.0f;
    a2_ = 0.0f;

    /* 严格校验：频率须在开区间 (0, fs/2) 内，品质因数 Q > 0 */
    const bool valid = !isInvalidFloat(center_hz) &&
                       !isInvalidFloat(sample_hz) &&
                       !isInvalidFloat(quality_factor) &&
                       center_hz > 0.0f &&
                       sample_hz > 0.0f &&
                       center_hz < sample_hz * 0.5f &&
                       quality_factor > 0.0f;

    if (valid)
    {
        const float omega = 2.0f * kPi * center_hz / sample_hz;
        const float cosine = std::cos(omega);
        const float alpha = std::sin(omega) / (2.0f * quality_factor);
        const float inv_a0 = 1.0f / (1.0f + alpha);

        b0_ = inv_a0;
        b1_ = -2.0f * cosine * inv_a0;
        b2_ = inv_a0;
        a1_ = b1_;
        a2_ = (1.0f - alpha) * inv_a0;
    }

    now_ = 0.0f;
    input_1_ = 0.0f;
    input_2_ = 0.0f;
    output_1_ = 0.0f;
    output_2_ = 0.0f;
    out_ = 0.0f;
    initialized_ = false;
}

/**
 * @brief 将二阶陷波器延时线全部填充为指定稳态值
 */
void IirNotch::reset(float value)
{
    now_ = value;
    input_1_ = value;
    input_2_ = value;
    output_1_ = value;
    output_2_ = value;
    out_ = value;
    initialized_ = true;
}

/**
 * @brief 写入当前输入样本（屏蔽 NaN/Inf，首拍自动初始化延时线）
 */
void IirNotch::setNow(float now)
{
    if (isInvalidFloat(now))
    {
        return;
    }
    now_ = now;
    if (!initialized_)
    {
        reset(now);
    }
}

/**
 * @brief 执行一拍二阶直接 I 型差分方程递推
 */
void IirNotch::calculate()
{
    if (!initialized_)
    {
        return;
    }

    const float output = b0_ * now_ + b1_ * input_1_ + b2_ * input_2_ -
                         a1_ * output_1_ - a2_ * output_2_;

    /* 数值发散保护：一旦出现 NaN/Inf，立即用当前输入重置延时线防止故障锁死 */
    if (isInvalidFloat(output))
    {
        reset(now_);
        return;
    }

    input_2_ = input_1_;
    input_1_ = now_;
    output_2_ = output_1_;
    output_1_ = output;
    out_ = output;
}

/**
 * @brief 写入样本并立即执行二阶陷波滤波
 */
float IirNotch::update(float now)
{
    setNow(now);
    calculate();
    return out_;
}

/* ======================= 二阶 IIR 低通 ======================= */

/**
 * @brief 构造二阶 IIR 低通滤波器并初始化 RBJ Biquad 系数
 */
IirLpf2::IirLpf2(float cutoff_hz, float sample_hz, float quality_factor)
{
    init(cutoff_hz, sample_hz, quality_factor);
}

/**
 * @brief 初始化二阶低通滤波器系数（参数非法时退化为全通直通）
 * @param cutoff_hz      截止频率（Hz）
 * @param sample_hz      采样频率（Hz）
 * @param quality_factor 品质因数 Q（0.7071 对应巴特沃斯最平坦响应）
 */
void IirLpf2::init(float cutoff_hz, float sample_hz, float quality_factor)
{
    /* 默认设为直通系数，参数不合法时直接保持安全直通 */
    b0_ = 1.0f;
    b1_ = 0.0f;
    b2_ = 0.0f;
    a1_ = 0.0f;
    a2_ = 0.0f;

    /* 严格校验：截止频率须在开区间 (0, fs/2) 内，品质因数 Q > 0 */
    const bool valid = !isInvalidFloat(cutoff_hz) &&
                       !isInvalidFloat(sample_hz) &&
                       !isInvalidFloat(quality_factor) &&
                       cutoff_hz > 0.0f &&
                       sample_hz > 0.0f &&
                       cutoff_hz < sample_hz * 0.5f &&
                       quality_factor > 0.0f;

    if (valid)
    {
        const float omega = 2.0f * kPi * cutoff_hz / sample_hz;
        const float cosine = std::cos(omega);
        const float alpha = std::sin(omega) / (2.0f * quality_factor);
        const float inv_a0 = 1.0f / (1.0f + alpha);
        /* 利用三角恒等式 1 - cos(omega) = 2*sin^2(omega/2) 提升低频段浮点精度 */
        const float half_sin = std::sin(0.5f * omega);
        const float numerator = 2.0f * half_sin * half_sin;

        b0_ = 0.5f * numerator * inv_a0;
        b1_ = numerator * inv_a0;
        b2_ = b0_;
        a1_ = -2.0f * cosine * inv_a0;
        a2_ = (1.0f - alpha) * inv_a0;
    }

    now_ = 0.0f;
    input_1_ = 0.0f;
    input_2_ = 0.0f;
    output_1_ = 0.0f;
    output_2_ = 0.0f;
    out_ = 0.0f;
    initialized_ = false;
}

/**
 * @brief 将二阶低通滤波器延时线全部复位为指定稳态值
 */
void IirLpf2::reset(float value)
{
    now_ = value;
    input_1_ = value;
    input_2_ = value;
    output_1_ = value;
    output_2_ = value;
    out_ = value;
    initialized_ = true;
}

/**
 * @brief 写入当前输入样本（屏蔽 NaN/Inf，首拍自动初始化延时线）
 */
void IirLpf2::setNow(float now)
{
    if (isInvalidFloat(now))
    {
        return;
    }
    now_ = now;
    if (!initialized_)
    {
        reset(now);
    }
}

/**
 * @brief 执行一拍二阶低通直接 I 型差分方程递推
 */
void IirLpf2::calculate()
{
    if (!initialized_)
    {
        return;
    }

    const float output = b0_ * now_ + b1_ * input_1_ + b2_ * input_2_ -
                         a1_ * output_1_ - a2_ * output_2_;

    /* 数值发散保护：一旦出现 NaN/Inf，立即用当前输入重置延时线 */
    if (isInvalidFloat(output))
    {
        reset(now_);
        return;
    }

    input_2_ = input_1_;
    input_1_ = now_;
    output_2_ = output_1_;
    output_1_ = output;
    out_ = output;
}

/**
 * @brief 写入样本并立即执行二阶低通滤波
 */
float IirLpf2::update(float now)
{
    setNow(now);
    calculate();
    return out_;
}

} // namespace alg
