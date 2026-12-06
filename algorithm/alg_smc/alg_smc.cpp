/**
 * @file alg_smc.cpp
 * @brief 单轴二阶对象线性滑模面 + 饱和边界层滑模控制器 (SMC) 实现（纯 C++20）
 */

#include "alg_smc.hpp"
#include "alg_common.hpp"

namespace alg {

Smc::Smc(float lambda, float k, float eta, float boundary, float gain, float out_max)
{
    init(lambda, k, eta, boundary, gain, out_max);
}

bool Smc::init(float lambda, float k, float eta, float boundary, float gain, float out_max)
{
    if (isInvalidFloat(lambda) ||
        isInvalidFloat(k) ||
        isInvalidFloat(eta) ||
        isInvalidFloat(boundary) ||
        isInvalidFloat(gain) ||
        isInvalidFloat(out_max) ||
        lambda <= 0.0f || k < 0.0f || eta <= 0.0f ||
        boundary <= 0.0f || gain == 0.0f || out_max < 0.0f)
    {
        return false;
    }

    const float gain_inv = 1.0f / gain;
    if (isInvalidFloat(gain_inv))
    {
        return false;
    }

    lambda_ = lambda;
    k_ = k;
    eta_ = eta;
    boundary_ = boundary;
    gain_ = gain;
    gain_inv_ = gain_inv;
    out_max_ = out_max;

    target_ = 0.0f;
    target_dot_ = 0.0f;
    target_ddot_ = 0.0f;
    now_ = 0.0f;
    now_dot_ = 0.0f;
    model_ = 0.0f;
    surface_ = 0.0f;
    out_ = 0.0f;
    return true;
}

void Smc::setGain(float gain)
{
    if (gain == 0.0f || isInvalidFloat(gain))
    {
        return;
    }
    const float gain_inv = 1.0f / gain;
    if (isInvalidFloat(gain_inv))
    {
        return;
    }
    gain_ = gain;
    gain_inv_ = gain_inv;
}

void Smc::setTarget(float target, float target_dot, float target_ddot)
{
    target_ = target;
    target_dot_ = target_dot;
    target_ddot_ = target_ddot;
}

void Smc::setNow(float now, float now_dot)
{
    now_ = now;
    now_dot_ = now_dot;
}

void Smc::setModel(float model)
{
    model_ = model;
}

float Smc::calculate()
{
    /* 1. 计算跟踪误差与线性滑模面 s = e' + lambda * e */
    const float error = target_ - now_;
    const float error_dot = target_dot_ - now_dot_;
    surface_ = error_dot + lambda_ * error;

    /* 2. 饱和边界层切换函数 sat(s / boundary) ∈ [-1, 1] */
    const float switching = constrain(surface_ / boundary_, -1.0f, 1.0f);

    /* 3. 指数趋近项 k * s（k == 0 时退化为纯等速趋近律） */
    const float reaching = (k_ == 0.0f) ? 0.0f : (k_ * surface_);

    /* 4. 等效控制 + 趋近控制，通过 gain_inv 折算到控制输入 u */
    out_ = (target_ddot_ - model_ + lambda_ * error_dot +
            reaching + eta_ * switching) *
           gain_inv_;

    /* 5. 对称输出限幅（out_max == 0 表示关闭限幅） */
    if (out_max_ > 0.0f)
    {
        out_ = constrain(out_, -out_max_, out_max_);
    }
    return out_;
}

} // namespace alg
