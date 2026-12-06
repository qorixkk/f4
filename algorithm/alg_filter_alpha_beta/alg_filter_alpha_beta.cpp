/**
 * @file alg_filter_alpha_beta.cpp
 * @brief 固定周期与变步长标量 Alpha-Beta 滤波器实现（纯 C++20）
 */

#include "alg_filter_alpha_beta.hpp"
#include "alg_common.hpp"

#include <cmath>
#include <limits>

namespace alg {

void AlphaBetaFilter::calcGains(float tau, float d_t, float &alpha, float &beta)
{
    const float step = d_t / tau;
    /* 计算 1 - exp(-step)：小步长改用 4 阶泰勒展开，避免相近数相减丢失有效精度 */
    const float pole_dist = (step < 0.01f)
                                ? step * (1.0f - step * (0.5f - step * (1.0f / 6.0f - step / 24.0f)))
                                : (1.0f - std::exp(-step));
    alpha = pole_dist * (2.0f - pole_dist);
    beta = pole_dist * pole_dist;
}

bool AlphaBetaFilter::updateState(float measurement, float d_t, float alpha, float velocity_gain)
{
    if (!initialized_)
    {
        position_ = measurement;
        velocity_ = 0.0f;
        initialized_ = true;
        return true;
    }

    const float predicted = position_ + velocity_ * d_t;
    const float residual = measurement - predicted;
    const float next_pos = predicted + alpha * residual;
    const float next_vel = velocity_ + velocity_gain * residual;
    if (isInvalidFloat(next_pos) || isInvalidFloat(next_vel))
    {
        return false;
    }

    position_ = next_pos;
    velocity_ = next_vel;
    return true;
}

AlphaBetaFilter::AlphaBetaFilter(float tau, float d_t)
{
    (void)init(tau, d_t);
}

bool AlphaBetaFilter::init(float tau, float d_t)
{
    if (isInvalidFloat(tau) || isInvalidFloat(d_t) || tau <= 0.0f || d_t <= 0.0f)
    {
        return false;
    }

    float alpha = 0.0f;
    float beta = 0.0f;
    calcGains(tau, d_t, alpha, beta);
    const float vel_gain = beta / d_t;
    if (isInvalidFloat(alpha) || isInvalidFloat(beta) || isInvalidFloat(vel_gain))
    {
        return false;
    }

    tau_ = tau;
    d_t_ = d_t;
    alpha_ = alpha;
    beta_ = beta;
    velocity_gain_ = vel_gain;
    reset();
    return true;
}

bool AlphaBetaFilter::initGain(float alpha, float beta, float d_t)
{
    if (isInvalidFloat(alpha) || isInvalidFloat(beta) || isInvalidFloat(d_t) ||
        alpha <= 0.0f || alpha > 1.0f ||
        beta < 0.0f || beta > 2.0f || d_t <= 0.0f)
    {
        return false;
    }

    const float vel_gain = beta / d_t;
    if (isInvalidFloat(vel_gain))
    {
        return false;
    }

    tau_ = 0.0f;
    d_t_ = d_t;
    alpha_ = alpha;
    beta_ = beta;
    velocity_gain_ = vel_gain;
    reset();
    return true;
}

void AlphaBetaFilter::reset()
{
    now_ = std::numeric_limits<float>::quiet_NaN();
    position_ = 0.0f;
    velocity_ = 0.0f;
    initialized_ = false;
}

void AlphaBetaFilter::resetState(float position, float velocity)
{
    if (isInvalidFloat(position) || isInvalidFloat(velocity))
    {
        return;
    }
    now_ = std::numeric_limits<float>::quiet_NaN();
    position_ = position;
    velocity_ = velocity;
    initialized_ = true;
}

void AlphaBetaFilter::setNow(float now)
{
    now_ = now;
}

void AlphaBetaFilter::calculate()
{
    if (d_t_ <= 0.0f || isInvalidFloat(now_))
    {
        return;
    }
    (void)updateState(now_, d_t_, alpha_, velocity_gain_);
}

bool AlphaBetaFilter::update(float measurement, float d_t)
{
    if (d_t_ <= 0.0f || isInvalidFloat(measurement) || isInvalidFloat(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    float alpha = alpha_;
    float beta = beta_;
    if (tau_ > 0.0f)
    {
        calcGains(tau_, d_t, alpha, beta);
    }
    return updateState(measurement, d_t, alpha, beta / d_t);
}

float AlphaBetaFilter::predictPosition(float delta_t) const
{
    if (!initialized_ || isInvalidFloat(delta_t) || delta_t < 0.0f)
    {
        return position_;
    }

    const float predicted = position_ + velocity_ * delta_t;
    return std::isfinite(predicted) ? predicted : position_;
}

} // namespace alg
