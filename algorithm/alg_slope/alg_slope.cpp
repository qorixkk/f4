/**
 * @file alg_slope.cpp
 * @brief 斜坡速度/位置规划器实现（纯 C++20）
 */

#include "alg_slope.hpp"

#include <cmath>

namespace alg {

float Slope::sanitizeStep(float step)
{
    return (!std::isfinite(step) || step < 0.0f) ? 0.0f : step;
}

Slope::Slope(float increase_value, float decrease_value, FirstMode first_mode)
{
    init(increase_value, decrease_value, first_mode);
}

void Slope::init(float increase_value, float decrease_value, FirstMode first_mode)
{
    out_ = 0.0f;
    now_planning_ = 0.0f;
    now_real_ = 0.0f;
    target_ = 0.0f;
    increase_value_ = sanitizeStep(increase_value);
    decrease_value_ = sanitizeStep(decrease_value);
    first_mode_ = first_mode;
}

void Slope::reset(float value)
{
    if (!std::isfinite(value))
    {
        return;
    }
    out_ = value;
    now_planning_ = value;
    now_real_ = value;
    target_ = value;
}

void Slope::setTarget(float target)
{
    if (!std::isfinite(target))
    {
        return;
    }
    target_ = target;
}

void Slope::setNowReal(float now_real)
{
    if (!std::isfinite(now_real))
    {
        return;
    }
    now_real_ = now_real;
}

void Slope::setStep(float increase_value, float decrease_value)
{
    increase_value_ = sanitizeStep(increase_value);
    decrease_value_ = sanitizeStep(decrease_value);
}

void Slope::calculate()
{
    if (!std::isfinite(target_) || !std::isfinite(now_real_))
    {
        return;
    }

    float start = now_planning_;
    if (first_mode_ == FirstMode::Real &&
        ((target_ >= now_real_ && now_real_ >= start) ||
         (target_ <= now_real_ && now_real_ <= start)))
    {
        start = now_real_;
    }

    const float remaining = target_ - start;
    float next_out = target_;
    if (remaining > 0.0f)
    {
        const float step = (start < 0.0f) ? decrease_value_ : increase_value_;
        if (remaining > step)
        {
            next_out = start + step;
        }
    }
    else if (remaining < 0.0f)
    {
        const float step = (start > 0.0f) ? decrease_value_ : increase_value_;
        if (-remaining > step)
        {
            next_out = start - step;
        }
    }

    if (std::isfinite(next_out))
    {
        out_ = next_out;
        now_planning_ = next_out;
    }
}

float Slope::update(float target, float now_real)
{
    setTarget(target);
    setNowReal(now_real);
    calculate();
    return out_;
}

} // namespace alg
