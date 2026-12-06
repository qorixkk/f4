/**
 * @file alg_filter_one_euro.cpp
 * @brief One Euro 自适应低通滤波器实现（纯 C++20）
 */

#include "alg_filter_one_euro.hpp"
#include "alg_common.hpp"

#include <cmath>

namespace alg {

OneEuroFilter::OneEuroFilter(float min_cutoff_hz, float beta, float d_cutoff_hz, float d_t)
{
    (void)init(min_cutoff_hz, beta, d_cutoff_hz, d_t);
}

bool OneEuroFilter::init(float min_cutoff_hz, float beta, float d_cutoff_hz, float d_t)
{
    if (isInvalidFloat(min_cutoff_hz) ||
        isInvalidFloat(beta) ||
        isInvalidFloat(d_cutoff_hz) ||
        isInvalidFloat(d_t) ||
        min_cutoff_hz <= 0.0f || beta < 0.0f ||
        d_cutoff_hz <= 0.0f || d_t <= 0.0f)
    {
        return false;
    }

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

float OneEuroFilter::update(float now)
{
    setNow(now);
    calculate();
    return out_;
}

} // namespace alg
