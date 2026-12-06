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

/**
 * @brief 构造跟踪微分器并完成参数初始化
 * @param omega 跟踪带宽（rad/s，需 > 0）
 * @param d_t   采样周期（s，需 > 0）
 */
TrackingDifferentiator::TrackingDifferentiator(float omega, float d_t)
{
    init(omega, d_t);
}

/**
 * @brief 初始化临界阻尼二阶线性跟踪微分器（TD）的离散状态转移系数
 * @param omega 跟踪带宽（rad/s，需 > 0）
 * @param d_t   采样周期（s，需 > 0）
 * @return 参数合法且数值有效返回 true，否则返回 false
 */
bool TrackingDifferentiator::init(float omega, float d_t)
{
    /* 参数合法性与有限性检查 */
    if (!std::isfinite(omega) || omega <= 0.0f || !std::isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega * d_t;
    if (!std::isfinite(bandwidth_step) || bandwidth_step <= 0.0f)
    {
        return false;
    }

    /* ZOH 离散化：极点 p = exp(-omega * dt)，临界阻尼重极点状态转移矩阵系数 */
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
    /* 校验离散增益有效性，避免极小/极大步长导致浮点下溢或溢出 */
    if (position_gain <= 0.0f || !std::isfinite(velocity_gain))
    {
        return false;
    }

    /* 保存离散状态方程系数：x[k+1] = x[k] + g_p*e + (dt*p)*v[k]，v[k+1] = (p - h*p)*v[k] + g_v*e */
    position_gain_ = position_gain;
    position_from_velocity_ = d_t * pole;
    velocity_gain_ = velocity_gain;
    velocity_retention_ = pole - scaled_pole;
    return reset(0.0f);
}

/**
 * @brief 将跟踪微分器复位至指定初始位置（速度归零）
 * @param position 初始位置
 * @return 输入有效返回 true，NaN/Inf 返回 false
 */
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

/**
 * @brief 执行一拍跟踪微分更新，输出平滑过渡的位置与速度估计
 * @param target 本拍目标参考值
 * @return 更新成功返回 true；若发生 NaN/Inf 则保护原状态并返回 false
 */
bool TrackingDifferentiator::update(float target)
{
    /* 先在局部变量完成状态递推，确认有限后再写回成员变量 */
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

/**
 * @brief 构造二阶线性自抗扰控制器 (LADRC) 并初始化内部 ESO 与反馈增益
 * @param b0      控制增益估计值（非零）
 * @param omega_o 观测器带宽（rad/s，通常取 3~10 倍 omega_c）
 * @param omega_c 控制器闭环带宽（rad/s）
 * @param out_max 控制输出幅值上限（> 0）
 * @param d_t     控制周期（s）
 */
LadrcSecondOrder::LadrcSecondOrder(float b0, float omega_o, float omega_c, float out_max, float d_t)
{
    init(b0, omega_o, omega_c, out_max, d_t);
}

/**
 * @brief 初始化二阶 LADRC 控制器参数与内置二阶 LESO
 * @param b0      控制增益估计值（非零）
 * @param omega_o 观测器带宽（rad/s）
 * @param omega_c 控制器带宽（rad/s）
 * @param out_max 输出限幅（> 0）
 * @param d_t     控制周期（s）
 * @return 初始化成功返回 true，参数非法或数值异常返回 false
 */
bool LadrcSecondOrder::init(float b0, float omega_o, float omega_c, float out_max, float d_t)
{
    /* 参数范围与有限性检查 */
    if (!std::isfinite(b0) || b0 == 0.0f || !std::isfinite(omega_c) || omega_c <= 0.0f ||
        !std::isfinite(out_max) || out_max <= 0.0f || !std::isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    /* 离散 PD 极点配置：将双积分器闭环极点映射到 z = exp(-omega_c * dt) 处的重极点 */
    const float bandwidth_step = omega_c * d_t;
    const float pole_distance = -std::expm1(-bandwidth_step);
    const float rate = pole_distance / d_t;
    const float k_position = (rate / b0) * rate;
    const float k_velocity = (rate / b0) * (2.0f - 0.5f * pole_distance);

    /* 先在临时 ESO 对象上初始化，全部合法后再原子提交，避免半初始化状态 */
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

/**
 * @brief 复位控制器与内部观测器状态
 * @param position 初始位置
 * @param velocity 初始速度
 * @return 复位成功返回 true，输入非有限数返回 false
 */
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

/**
 * @brief 设置当前期望参考位置与参考速度
 * @param position 目标位置
 * @param velocity 目标速度前馈
 */
void LadrcSecondOrder::setRef(float position, float velocity)
{
    ref_position_ = position;
    ref_velocity_ = velocity;
}

/**
 * @brief 使用上一拍自身输出作为实际施控量执行一拍 LADRC 计算
 * @param measurement 当前位置测量值
 * @return 计算有效返回 true，否则输出清零并返回 false
 */
bool LadrcSecondOrder::calculate(float measurement)
{
    return calculateWithInput(measurement, out_);
}

/**
 * @brief 使用外部实际施控量（含限幅/防饱和后的真实输入）执行一拍 LADRC 计算
 * @param measurement   当前位置测量值
 * @param applied_input 上一拍实际施加给执行器的控制量
 * @return 计算有效返回 true，异常时安全输出 0 并返回 false
 */
bool LadrcSecondOrder::calculateWithInput(float measurement, float applied_input)
{
    /* 1. 更新二阶扩张状态观测器，得到位置 z1、速度 z2 与折算扰动补偿 z3/b0 */
    if (!observer_.update(measurement, applied_input))
    {
        out_ = 0.0f;
        return false;
    }

    /* 2. 线性误差反馈控制律 (LSEF) 减去总扰动前馈补偿 */
    const float command = k_position_ * (ref_position_ - observer_.z1()) +
                          k_velocity_ * (ref_velocity_ - observer_.z2()) -
                          observer_.compensation();
    if (!std::isfinite(command))
    {
        out_ = 0.0f;
        return false;
    }

    /* 3. 控制输出对称限幅 */
    out_ = constrain(command, -out_max_, out_max_);
    return true;
}

} // namespace alg
