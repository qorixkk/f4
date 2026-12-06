/**
 * @file alg_smc.cpp
 * @brief 单轴二阶对象线性滑模面 + 饱和边界层滑模控制器 (SMC) 实现（纯 C++20）
 */

#include "alg_smc.hpp"
#include "alg_common.hpp"

namespace alg {

/**
 * @brief 构造滑模控制器并初始化滑模面、趋近律与控制增益参数
 * @param lambda   线性滑模面系数（> 0，决定误差指数收敛速率）
 * @param k        指数趋近律系数（>= 0，为 0 时退化为纯等速趋近）
 * @param eta      等速切换趋近增益（> 0，用于克服有界未知扰动）
 * @param boundary 饱和边界层厚度（> 0，越大抖振越小但稳态误差略增）
 * @param gain     对象控制输入增益 b（非零）
 * @param out_max  输出对称限幅（>= 0，0 表示不限幅）
 */
Smc::Smc(float lambda, float k, float eta, float boundary, float gain, float out_max)
{
    init(lambda, k, eta, boundary, gain, out_max);
}

/**
 * @brief 初始化滑模控制器参数并清零内部状态
 * @return 全部参数合法且 1/gain 有限返回 true
 */
bool Smc::init(float lambda, float k, float eta, float boundary, float gain, float out_max)
{
    /* 参数合法性与范围校验 */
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

/**
 * @brief 运行时更新对象控制增益 b 及其倒数 1/b（忽略零或非法浮点）
 */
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

/**
 * @brief 设置期望轨迹位置、速度与加速度前馈
 */
void Smc::setTarget(float target, float target_dot, float target_ddot)
{
    target_ = target;
    target_dot_ = target_dot;
    target_ddot_ = target_ddot;
}

/**
 * @brief 设置当前系统位置与速度反馈
 */
void Smc::setNow(float now, float now_dot)
{
    now_ = now;
    now_dot_ = now_dot;
}

/**
 * @brief 设置已知动力学漂移项 f(x)（用于等效控制补偿）
 */
void Smc::setModel(float model)
{
    model_ = model;
}

/**
 * @brief 执行一拍滑模控制律计算并返回限幅后的控制输入
 */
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
