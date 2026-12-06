/**
 * @file alg_filter_alpha_beta.cpp
 * @brief 固定周期与变步长标量 Alpha-Beta 滤波器实现（纯 C++20）
 */

#include "alg_filter_alpha_beta.hpp"
#include "alg_common.hpp"

#include <cmath>
#include <limits>

namespace alg {

/**
 * @brief 按临界阻尼离散极点配置计算 Alpha-Beta 滤波增益
 * @param tau   滤波器时间常数（s）
 * @param d_t   当前采样步长（s）
 * @param alpha 输出位置校正增益 alpha = 1 - p^2
 * @param beta  输出速度校正增益 beta = (1 - p)^2
 */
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

/**
 * @brief 执行一拍匀速预测与测量残差校正，并在数值合法时提交状态
 * @param measurement   当前位置测量值
 * @param d_t           步长（s）
 * @param alpha         位置校正增益
 * @param velocity_gain 速度校正增益（即 beta / d_t）
 * @return 更新成功返回 true，出现 NaN/Inf 返回 false
 */
bool AlphaBetaFilter::updateState(float measurement, float d_t, float alpha, float velocity_gain)
{
    /* 首拍直接对齐测量位置并置零初速度，避免上电阶跃瞬态 */
    if (!initialized_)
    {
        position_ = measurement;
        velocity_ = 0.0f;
        initialized_ = true;
        return true;
    }

    /* 1. 匀速模型一步预测；2. 计算测量新息；3. 校正位置与速度 */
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

/**
 * @brief 构造 Alpha-Beta 滤波器并按时间常数 tau 与采样周期 d_t 初始化
 */
AlphaBetaFilter::AlphaBetaFilter(float tau, float d_t)
{
    (void)init(tau, d_t);
}

/**
 * @brief 通过时间常数 tau 和名义周期 d_t 初始化（支持后续变步长自适应增益）
 * @return 参数合法返回 true
 */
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

/**
 * @brief 直接指定固定增益 (alpha, beta) 与采样周期 d_t 初始化
 * @return 满足稳定域 0 < alpha <= 1、0 <= beta <= 2 且 d_t > 0 返回 true
 */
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

    /* tau_ 置 0 表示采用固定增益模式，变步长更新时不重新按 tau 计算 */
    tau_ = 0.0f;
    d_t_ = d_t;
    alpha_ = alpha;
    beta_ = beta;
    velocity_gain_ = vel_gain;
    reset();
    return true;
}

/**
 * @brief 复位滤波器内部状态，恢复至等待首拍测量对齐的未初始化态
 */
void AlphaBetaFilter::reset()
{
    now_ = std::numeric_limits<float>::quiet_NaN();
    position_ = 0.0f;
    velocity_ = 0.0f;
    initialized_ = false;
}

/**
 * @brief 显式设定初始位置与速度并标记为已初始化
 */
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

/**
 * @brief 缓存当前测量值（配合 calculate() 固定周期调用）
 */
void AlphaBetaFilter::setNow(float now)
{
    now_ = now;
}

/**
 * @brief 使用预设固定周期 d_t_ 对最近一次 setNow() 输入执行滤波更新
 */
void AlphaBetaFilter::calculate()
{
    if (d_t_ <= 0.0f || isInvalidFloat(now_))
    {
        return;
    }
    (void)updateState(now_, d_t_, alpha_, velocity_gain_);
}

/**
 * @brief 变步长滤波更新接口（若以 tau 模式初始化，则按实际 d_t 动态重算增益）
 * @param measurement 当前位置测量值
 * @param d_t         本次实际采样间隔（s，> 0）
 * @return 更新成功返回 true
 */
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

/**
 * @brief 基于当前估计位置与速度，外推未来 delta_t 秒后的预测位置
 * @param delta_t 前向预测时间（s，>= 0）
 * @return 外推位置；未初始化或参数异常时返回当前位置
 */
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
