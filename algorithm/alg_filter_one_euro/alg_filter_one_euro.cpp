/**
 * @file alg_filter_one_euro.cpp
 * @brief One Euro 自适应低通滤波器实现（纯 C++20）
 */

#include "alg_filter_one_euro.hpp"
#include "alg_common.hpp"

#include <cmath>

namespace alg {

/**
 * @brief 构造 One Euro 自适应低通滤波器并初始化参数
 * @param min_cutoff_hz 静止/低速时的最小截止频率（Hz，> 0）
 * @param beta          速度敏感系数（>= 0，越大高速响应越快）
 * @param d_cutoff_hz   导数低通滤波器的截止频率（Hz，> 0）
 * @param d_t           采样周期（s，> 0）
 */
OneEuroFilter::OneEuroFilter(float min_cutoff_hz, float beta, float d_cutoff_hz, float d_t)
{
    (void)init(min_cutoff_hz, beta, d_cutoff_hz, d_t);
}

/**
 * @brief 初始化 One Euro 滤波器参数并预计算导数通道的平滑系数
 * @return 参数合法且数值有效返回 true
 */
bool OneEuroFilter::init(float min_cutoff_hz, float beta, float d_cutoff_hz, float d_t)
{
    /* 参数合法性检查 */
    if (isInvalidFloat(min_cutoff_hz) ||
        isInvalidFloat(beta) ||
        isInvalidFloat(d_cutoff_hz) ||
        isInvalidFloat(d_t) ||
        min_cutoff_hz <= 0.0f || beta < 0.0f ||
        d_cutoff_hz <= 0.0f || d_t <= 0.0f)
    {
        return false;
    }

    /* 按一阶后向欧拉低通公式 alpha = 1 / (1 + fs / (2*pi*fc)) 计算平滑系数 */
    const float sampling_hz = 1.0f / d_t;
    const float derivative_alpha =
        1.0f / (1.0f + sampling_hz / (2.0f * kPi * d_cutoff_hz));
    const float min_alpha =
        1.0f / (1.0f + sampling_hz / (2.0f * kPi * min_cutoff_hz));

    if (isInvalidFloat(sampling_hz) ||
        isInvalidFloat(derivative_alpha) || derivative_alpha <= 0.0f ||
        isInvalidFloat(min_alpha) || min_alpha <= 0.0f)
    {
        return false;
    }

    min_cutoff_hz_ = min_cutoff_hz;
    beta_ = beta;
    sampling_hz_ = sampling_hz;
    derivative_alpha_ = derivative_alpha;
    now_ = 0.0f;
    derivative_out_ = 0.0f;
    out_ = 0.0f;
    initialized_ = false;
    return true;
}

/**
 * @brief 将滤波器状态复位至指定初值（导数估计清零）
 */
void OneEuroFilter::reset(float value)
{
    if (isInvalidFloat(value))
    {
        return;
    }

    now_ = value;
    out_ = value;
    derivative_out_ = 0.0f;
    initialized_ = true;
}

/**
 * @brief 写入当前测量值（忽略 NaN/Inf，首拍自动对齐输出）
 */
void OneEuroFilter::setNow(float now)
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
 * @brief 执行一拍自适应截止频率滤波计算
 *
 * 1. 计算当前变化率并用固定截止频率 d_cutoff_hz 平滑；
 * 2. 按 fc = min_cutoff + beta * |dx/dt| 动态抬升截止频率，兼顾低速去抖与高速低延迟；
 * 3. 在局部变量完成更新并通过有限性检查后再原子写回。
 */
void OneEuroFilter::calculate()
{
    if (!initialized_)
    {
        return;
    }

    const float derivative = (now_ - out_) * sampling_hz_;
    const float next_d_out = derivative_out_ + derivative_alpha_ * (derivative - derivative_out_);
    const float cutoff = min_cutoff_hz_ + beta_ * std::fabs(next_d_out);
    const float alpha = 1.0f / (1.0f + sampling_hz_ / (2.0f * kPi * cutoff));
    const float next_out = out_ + alpha * (now_ - out_);

    if (isInvalidFloat(next_d_out) || isInvalidFloat(next_out))
    {
        return;
    }

    derivative_out_ = next_d_out;
    out_ = next_out;
}

/**
 * @brief 写入样本并立即执行一次 One Euro 滤波，返回滤波后输出
 */
float OneEuroFilter::update(float now)
{
    setNow(now);
    calculate();
    return out_;
}

} // namespace alg
