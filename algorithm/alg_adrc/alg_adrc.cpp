/**
 * @file alg_adrc.cpp
 * @brief 临界阻尼线性跟踪微分器 (TD) 与二阶线性自抗扰控制器 (LADRC) 实现（纯 C++20）
 */

#include "alg_adrc.hpp"
#include "alg_common.hpp"

#include <cmath>

namespace alg {

/* ============================================================================
 * TrackingDifferentiator
 * ============================================================================ */

TrackingDifferentiator::TrackingDifferentiator(float omega, float d_t)
{
    init(omega, d_t);
}

bool TrackingDifferentiator::init(float omega, float d_t)
{
    if (!std::isfinite(omega) || omega <= 0.0f || !std::isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega * d_t;
    if (!std::isfinite(bandwidth_step) || bandwidth_step <= 0.0f)
    {
        return false;
    }

    const float pole = std::exp(-bandwidth_step);
    const float scaled_pole = bandwidth_step * pole;
    /*
     * 计算 position_gain = 1 - exp(-h) - h * exp(-h)：
     * 当 h < 0.01 时，直接相减在 float32 下会丢失大量有效位，
     * 改用四阶泰勒展开 h^2 * (1/2 - h/3 + h^2/8) 保证高精度。
     */
    const float position_gain = (bandwidth_step < 0.01f)
                                    ? bandwidth_step * bandwidth_step *
                                          (0.5f - bandwidth_step * (1.0f / 3.0f - bandwidth_step * 0.125f))
                                    : (-std::expm1(-bandwidth_step) - scaled_pole);
    const float velocity_gain = omega * scaled_pole;
    if (position_gain <= 0.0f || !std::isfinite(velocity_gain))
    {
        return false;
    }

    position_gain_ = position_gain;
    position_from_velocity_ = d_t * pole;
    velocity_gain_ = velocity_gain;
    velocity_retention_ = pole - scaled_pole;
    return reset(0.0f);
}

bool TrackingDifferentiator::reset(float position)
{
    if (!std::isfinite(position))
    {
        return false;
    }
    position_ = position;
    velocity_ = 0.0f;
    return true;
}

bool TrackingDifferentiator::update(float target)
{
    const float error = target - position_;
    const float position = position_ + (position_gain_ * error + position_from_velocity_ * velocity_);
    const float velocity = velocity_retention_ * velocity_ + velocity_gain_ * error;
    if (!std::isfinite(position) || !std::isfinite(velocity))
    {
        return false;
    }
    position_ = position;
    velocity_ = velocity;
    return true;
}

/* ============================================================================
 * LadrcSecondOrder
 * ============================================================================ */

LadrcSecondOrder::LadrcSecondOrder(float b0, float omega_o, float omega_c, float out_max, float d_t)
{
    init(b0, omega_o, omega_c, out_max, d_t);
}

bool LadrcSecondOrder::init(float b0, float omega_o, float omega_c, float out_max, float d_t)
{
    if (!std::isfinite(b0) || b0 == 0.0f || !std::isfinite(omega_c) || omega_c <= 0.0f ||
        !std::isfinite(out_max) || out_max <= 0.0f || !std::isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    const float bandwidth_step = omega_c * d_t;
    const float pole_distance = -std::expm1(-bandwidth_step);
    const float rate = pole_distance / d_t;
    const float k_position = (rate / b0) * rate;
    const float k_velocity = (rate / b0) * (2.0f - 0.5f * pole_distance);

    EsoSecondOrder temp_observer{};
    if (!std::isfinite(bandwidth_step) || !std::isfinite(k_position) || k_position == 0.0f ||
        !std::isfinite(k_velocity) || k_velocity == 0.0f ||
        !temp_observer.init(b0, omega_o, d_t))
    {
        return false;
    }

    observer_ = temp_observer;
    k_position_ = k_position;
    k_velocity_ = k_velocity;
    out_max_ = out_max;
    ref_position_ = 0.0f;
    ref_velocity_ = 0.0f;
    out_ = 0.0f;
    return true;
}

bool LadrcSecondOrder::reset(float position, float velocity)
{
    if (!observer_.reset(position, velocity))
    {
        return false;
    }
    ref_position_ = position;
    ref_velocity_ = 0.0f;
    out_ = 0.0f;
    return true;
}

void LadrcSecondOrder::setRef(float position, float velocity)
{
    ref_position_ = position;
    ref_velocity_ = velocity;
}

bool LadrcSecondOrder::calculate(float measurement)
{
    return calculateWithInput(measurement, out_);
}

bool LadrcSecondOrder::calculateWithInput(float measurement, float applied_input)
{
    if (!observer_.update(measurement, applied_input))
    {
        out_ = 0.0f;
        return false;
    }

    const float command = k_position_ * (ref_position_ - observer_.z1()) +
                          k_velocity_ * (ref_velocity_ - observer_.z2()) -
                          observer_.compensation();
    if (!std::isfinite(command))
    {
        out_ = 0.0f;
        return false;
    }

    out_ = constrain(command, -out_max_, out_max_);
    return true;
}

} // namespace alg
