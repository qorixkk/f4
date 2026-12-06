/**
 * @file alg_filter_polynomial.cpp
 * @brief 固定周期标量滑动多项式滤波与微分器实现（纯 C++20）
 */

#include "alg_filter_polynomial.hpp"
#include "alg_common.hpp"

#include <cmath>
#include <limits>

namespace alg {

PolynomialFilter::PolynomialFilter(uint32_t window_size, float d_t, uint32_t polynomial_order)
{
    (void)init(window_size, d_t, polynomial_order);
}

bool PolynomialFilter::init(uint32_t window_size, float d_t, uint32_t polynomial_order)
{
    if (polynomial_order > kMaxOrder ||
        window_size <= polynomial_order ||
        window_size > kMaxWindowSize ||
        isInvalidFloat(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    std::array<std::array<float, kMaxWindowSize>, kOrderCount> coefficient{};
    std::array<float, kOrderCount> coefficient_max{};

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

void PolynomialFilter::setNow(float now)
{
    if (isInvalidFloat(now))
    {
        return;
    }
    now_ = now;
}

void PolynomialFilter::calculate()
{
    if (window_size_ == 0U || isInvalidFloat(now_))
    {
        return;
    }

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

float PolynomialFilter::update(float now)
{
    setNow(now);
    calculate();
    return out_[0];
}

} // namespace alg
