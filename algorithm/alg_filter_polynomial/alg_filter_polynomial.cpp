/**
 * @file alg_filter_polynomial.cpp
 * @brief 固定周期标量滑动多项式滤波与微分器实现（纯 C++20）
 */

#include "alg_filter_polynomial.hpp"
#include "alg_common.hpp"

#include <cmath>
#include <limits>

namespace alg {

/**
 * @brief 构造滑动窗口多项式滤波器（Savitzky-Golay 末端因果估计）并预计算卷积系数
 * @param window_size      滑动窗口样本数（须大于 polynomial_order 且 <= kMaxWindowSize）
 * @param d_t              固定采样周期（s，> 0）
 * @param polynomial_order 拟合多项式阶数（0~3 阶）
 */
PolynomialFilter::PolynomialFilter(uint32_t window_size, float d_t, uint32_t polynomial_order)
{
    (void)init(window_size, d_t, polynomial_order);
}

/**
 * @brief 使用双精度离散正交多项式（Gram 多项式）预计算 0~3 阶导数的 FIR 卷积核
 * @return 参数合法且全部系数未发生溢出/下溢返回 true
 */
bool PolynomialFilter::init(uint32_t window_size, float d_t, uint32_t polynomial_order)
{
    /* 窗口长度、多项式阶数及采样周期合法性校验 */
    if (polynomial_order > kMaxOrder ||
        window_size <= polynomial_order ||
        window_size > kMaxWindowSize ||
        isInvalidFloat(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    std::array<std::array<float, kMaxWindowSize>, kOrderCount> coefficient{};
    std::array<float, kOrderCount> coefficient_max{};

    /* 预先在 double 下计算 1~3 阶离散正交多项式的归一化分母与正交化系数 */
    const double n = static_cast<double>(window_size);
    const double half = (n - 1.0) / 2.0;
    const double n_squared = n * n;
    const double norm_1 = n * (n_squared - 1.0) / 12.0;
    const double mean_2 = (n_squared - 1.0) / 12.0;
    const double norm_2 = n * (n_squared - 1.0) * (n_squared - 4.0) / 180.0;
    const double projection_3 = (3.0 * n_squared - 7.0) / 20.0;
    const double norm_3 = n * (n_squared - 1.0) * (n_squared - 4.0) *
                          (n_squared - 9.0) / 2800.0;
    const double sampling_frequency = 1.0 / static_cast<double>(d_t);
    const double flt_max = static_cast<double>(std::numeric_limits<float>::max());

    for (uint32_t i = 0U; i < window_size; ++i)
    {
        /* 对称采样坐标上的离散正交基，在窗口末端 half 处求值及 1~3 阶导数 */
        const double u = static_cast<double>(i) - half;
        std::array<double, kOrderCount> value{1.0 / n, 0.0, 0.0, 0.0};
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

        /* 将各阶导数系数乘以 fs^k 转换为物理时间量纲，并校验 float32 范围 */
        double scale = 1.0;
        for (uint32_t derivative = 0U; derivative <= polynomial_order; ++derivative)
        {
            const double scaled = value[derivative] * scale;
            if (std::fabs(scaled) > flt_max)
            {
                return false;
            }
            const float result = static_cast<float>(scaled);
            if (isInvalidFloat(result))
            {
                return false;
            }
            coefficient[derivative][i] = result;
            const float abs_result = std::fabs(result);
            if (abs_result > coefficient_max[derivative])
            {
                coefficient_max[derivative] = abs_result;
            }
            scale *= sampling_frequency;
        }
    }

    /* 确认各阶卷积核均未下溢为全零 */
    for (uint32_t derivative = 0U; derivative <= polynomial_order; ++derivative)
    {
        if (coefficient_max[derivative] == 0.0f)
        {
            return false;
        }
    }

    coefficient_ = coefficient;
    window_size_ = window_size;
    polynomial_order_ = polynomial_order;
    reset(0.0f);
    return true;
}

/**
 * @brief 复位环形缓冲区计数与各阶导数输出
 */
void PolynomialFilter::reset(float value)
{
    if (isInvalidFloat(value))
    {
        return;
    }

    now_ = value;
    out_[0] = value;
    out_[1] = 0.0f;
    out_[2] = 0.0f;
    out_[3] = 0.0f;
    signal_flag_ = 0U;
    sample_count_ = 0U;
}

/**
 * @brief 缓存当前有效样本（忽略 NaN/Inf）
 */
void PolynomialFilter::setNow(float now)
{
    if (isInvalidFloat(now))
    {
        return;
    }
    now_ = now;
}

/**
 * @brief 将当前样本写入环形缓冲区并计算 0~polynomial_order_ 阶拟合输出
 *
 * 窗口未填满前直接输出当前值且各阶导数为 0；填满后以当前值 now_ 为基准做差分卷积
 * (input[i] - now_)，利用零阶权和为 1、高阶权和为 0 的性质消除大直流偏置下的舍入误差。
 */
void PolynomialFilter::calculate()
{
    if (window_size_ == 0U || isInvalidFloat(now_))
    {
        return;
    }

    /* 写入环形缓冲区并推进写指针（同时也是最老样本位置） */
    input_signal_[signal_flag_] = now_;
    ++signal_flag_;
    if (signal_flag_ == window_size_)
    {
        signal_flag_ = 0U;
    }
    if (sample_count_ < window_size_)
    {
        ++sample_count_;
    }

    out_[0] = now_;
    out_[1] = 0.0f;
    out_[2] = 0.0f;
    out_[3] = 0.0f;
    if (sample_count_ < window_size_)
    {
        return;
    }

    /* 按时间从旧到新分两段遍历环形缓冲区完成 FIR 卷积 */
    uint32_t coeff_idx = 0U;
    for (uint32_t i = signal_flag_; i < window_size_; ++i)
    {
        const float diff = input_signal_[i] - now_;
        for (uint32_t derivative = 0U; derivative <= polynomial_order_; ++derivative)
        {
            out_[derivative] += coefficient_[derivative][coeff_idx] * diff;
        }
        ++coeff_idx;
    }
    for (uint32_t i = 0U; i < signal_flag_; ++i)
    {
        const float diff = input_signal_[i] - now_;
        for (uint32_t derivative = 0U; derivative <= polynomial_order_; ++derivative)
        {
            out_[derivative] += coefficient_[derivative][coeff_idx] * diff;
        }
        ++coeff_idx;
    }
}

/**
 * @brief 写入样本并立即执行多项式滤波，返回 0 阶平滑值
 */
float PolynomialFilter::update(float now)
{
    setNow(now);
    calculate();
    return out_[0];
}

} // namespace alg
