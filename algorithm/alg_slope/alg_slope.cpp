/**
 * @file alg_slope.cpp
 * @brief 斜坡速度/位置规划器实现（纯 C++20）
 */

#include "alg_slope.hpp"

#include <cmath>

namespace alg {

/**
 * @brief 清洗斜坡步长参数：非有限值或负值统一钳位为 0
 */
float Slope::sanitizeStep(float step)
{
    return (!std::isfinite(step) || step < 0.0f) ? 0.0f : step;
}

/**
 * @brief 构造斜坡规划器并初始化加减速步长与优先模式
 * @param increase_value 加速（远离零点）单周期最大步长
 * @param decrease_value 减速（趋近零点）单周期最大步长
 * @param first_mode     规划起点优先模式（Planning 或 Real）
 */
Slope::Slope(float increase_value, float decrease_value, FirstMode first_mode)
{
    init(increase_value, decrease_value, first_mode);
}

/**
 * @brief 初始化斜坡规划器状态与加减速步长
 */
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

/**
 * @brief 将斜坡输出、内部规划值、真实值与目标值统一复位至指定初值
 */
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

/**
 * @brief 设置目标值（自动忽略 NaN/Inf）
 */
void Slope::setTarget(float target)
{
    if (!std::isfinite(target))
    {
        return;
    }
    target_ = target;
}

/**
 * @brief 设置当前真实反馈值（仅在 FirstMode::Real 模式下参与起点选择）
 */
void Slope::setNowReal(float now_real)
{
    if (!std::isfinite(now_real))
    {
        return;
    }
    now_real_ = now_real;
}

/**
 * @brief 动态更新加速与减速单步限幅
 */
void Slope::setStep(float increase_value, float decrease_value)
{
    increase_value_ = sanitizeStep(increase_value);
    decrease_value_ = sanitizeStep(decrease_value);
}

/**
 * @brief 执行一拍斜坡步进规划，按当前象限自动区分加速/减速步长
 */
void Slope::calculate()
{
    if (!std::isfinite(target_) || !std::isfinite(now_real_))
    {
        return;
    }

    /* 若启用真实值优先且真实值已位于规划值与目标值之间，则从真实值出发减少滞后 */
    float start = now_planning_;
    if (first_mode_ == FirstMode::Real &&
        ((target_ >= now_real_ && now_real_ >= start) ||
         (target_ <= now_real_ && now_real_ <= start)))
    {
        start = now_real_;
    }

    /* 依据运动方向与当前符号判断处于加速（远离 0）还是减速（靠近 0）阶段 */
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

    /* 数值有限性保护后提交输出 */
    if (std::isfinite(next_out))
    {
        out_ = next_out;
        now_planning_ = next_out;
    }
}

/**
 * @brief 一次性更新目标值与真实值并计算返回本拍斜坡输出
 */
float Slope::update(float target, float now_real)
{
    setTarget(target);
    setNowReal(now_real);
    calculate();
    return out_;
}

} // namespace alg
