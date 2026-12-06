/**
 * @file alg_eso.cpp
 * @brief 一阶与二阶线性扩张状态观测器 (LESO) 实现（纯 C++20）
 *
 * 实现要点：
 *   1. 采用离散现行观测器（Current Observer）：先利用上一拍实际控制量 u[k-1] 做一步预测，
 *      再用当前测量值 y[k] 与预测值的残差（新息）校正本拍状态与总扰动估计；
 *   2. 极点配置采用零阶保持（ZOH）精确映射 p = exp(-omega_o * d_t)，将离散观测误差
 *      极点全部配置在 z = p 处，相比前向欧拉法在较高带宽下仍能保持数值稳定；
 *   3. 全部中间计算先在局部变量完成，通过 std::isfinite() 校验后再原子写回成员变量，
 *      防止单次异常测量（NaN/Inf）污染观测器历史状态。
 */

#include "alg_eso.hpp"

#include <cmath>

namespace alg {

namespace {

/**
 * @brief 校验基础参数并计算 1/b0 与离散极点距 1 的距离 (1 - exp(-omega_o * d_t))
 */
bool getPoleDistance(float b0, float omega_o, float d_t, float &inverse, float &pole_distance)
{
    if (!std::isfinite(b0) || b0 == 0.0f || !std::isfinite(omega_o) || omega_o <= 0.0f ||
        !std::isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega_o * d_t;
    if (!std::isfinite(bandwidth_step) || bandwidth_step <= 0.0f)
    {
        return false;
    }

    inverse = 1.0f / b0;
    /* 使用 -std::expm1(-x) 计算 1 - exp(-x)，避免 x 很小时发生相近数相减的浮点精度损失 */
    pole_distance = -std::expm1(-bandwidth_step);
    return std::isfinite(inverse) && pole_distance > 0.0f && pole_distance <= 1.0f;
}

} // namespace

/* ============================================================================
 * EsoFirstOrder
 * ============================================================================ */

/**
 * @brief 构造一阶线性扩张状态观测器 (LESO) 并初始化极点配置增益
 * @param b0      控制增益估计值（非零）
 * @param omega_o 观测器带宽（rad/s，> 0）
 * @param d_t     采样周期（s，> 0）
 */
EsoFirstOrder::EsoFirstOrder(float b0, float omega_o, float d_t)
{
    init(b0, omega_o, d_t);
}

/**
 * @brief 初始化一阶 LESO 的离散观测器增益并复位状态
 * @return 参数合法返回 true
 */
bool EsoFirstOrder::init(float b0, float omega_o, float d_t)
{
    float inverse = 0.0f;
    float pole_distance = 0.0f;
    if (!getPoleDistance(b0, omega_o, d_t, inverse, pole_distance))
    {
        return false;
    }

    /* 按二阶误差矩阵（一阶对象 + 1 个扩张扰动状态）的精确极点配置公式计算增益 */
    const float l1 = pole_distance * (2.0f - pole_distance);
    const float l2 = pole_distance * (pole_distance / d_t);
    if (!std::isfinite(l2) || l2 <= 0.0f)
    {
        return false;
    }

    b0_ = b0;
    b0_inv_ = inverse;
    d_t_ = d_t;
    l1_ = l1;
    l2_ = l2;
    return reset(0.0f);
}

/**
 * @brief 将一阶 LESO 复位到指定初始观测输出（扰动估计归零）
 * @param initial_y 初始输出值
 * @return 输入有效返回 true，NaN/Inf 返回 false
 */
bool EsoFirstOrder::reset(float initial_y)
{
    if (!std::isfinite(initial_y))
    {
        return false;
    }
    z1_ = initial_y;
    z2_ = 0.0f;
    compensation_ = 0.0f;
    return true;
}

/**
 * @brief 执行一拍一阶 LESO 预测与新息校正更新
 * @param measurement   当前输出测量值 y[k]
 * @param applied_input 上一拍实际控制输入 u[k-1]
 * @return 更新有效返回 true；若产生非有限值则保留旧状态并返回 false
 */
bool EsoFirstOrder::update(float measurement, float applied_input)
{
    /* 1. 基于上一拍状态与实际输入进行一步前向预测 */
    const float predicted = z1_ + (z2_ + b0_ * applied_input) * d_t_;
    /* 2. 计算当前测量值与预测值的残差（新息） */
    const float error = measurement - predicted;
    /* 3. 用新息校正状态估计与总扰动估计 */
    const float z1 = predicted + l1_ * error;
    const float z2 = z2_ + l2_ * error;
    /* 4. 将加速度/变化率量纲的总扰动折算为控制输入量纲的补偿量 */
    const float compensation = z2 * b0_inv_;
    /* 5. 数值合法性检查，异常时放弃本拍更新以保护内部状态 */
    if (!std::isfinite(z1) || !std::isfinite(z2) || !std::isfinite(compensation))
    {
        return false;
    }
    /* 6. 原子提交本拍估计结果 */
    z1_ = z1;
    z2_ = z2;
    compensation_ = compensation;
    return true;
}

/* ============================================================================
 * EsoSecondOrder
 * ============================================================================ */

/**
 * @brief 构造二阶线性扩张状态观测器 (LESO) 并初始化极点配置增益
 * @param b0      控制增益估计值（非零）
 * @param omega_o 观测器带宽（rad/s，> 0）
 * @param d_t     采样周期（s，> 0）
 */
EsoSecondOrder::EsoSecondOrder(float b0, float omega_o, float d_t)
{
    init(b0, omega_o, d_t);
}

/**
 * @brief 初始化二阶 LESO 的离散观测器增益并复位状态
 * @return 参数合法返回 true
 */
bool EsoSecondOrder::init(float b0, float omega_o, float d_t)
{
    float inverse = 0.0f;
    float pole_distance = 0.0f;
    if (!getPoleDistance(b0, omega_o, d_t, inverse, pole_distance))
    {
        return false;
    }

    /* 按三阶误差矩阵（二阶对象位置/速度 + 1 个扩张扰动状态）的精确极点配置公式计算增益 */
    const float pole = 1.0f - pole_distance;
    const float rate = pole_distance / d_t;
    const float l1 = pole_distance * (1.0f + pole + pole * pole);
    const float l2 = (1.5f * rate) * (pole_distance * (1.0f + pole));
    const float l3 = (rate * pole_distance) * rate;
    if (!std::isfinite(l2) || l2 <= 0.0f || !std::isfinite(l3) || l3 <= 0.0f)
    {
        return false;
    }

    b0_ = b0;
    b0_inv_ = inverse;
    d_t_ = d_t;
    l1_ = l1;
    l2_ = l2;
    l3_ = l3;
    return reset(0.0f, 0.0f);
}

/**
 * @brief 将二阶 LESO 复位到指定初始位置与速度（扰动估计归零）
 * @param initial_y  初始位置
 * @param initial_dy 初始速度
 * @return 输入有效返回 true，NaN/Inf 返回 false
 */
bool EsoSecondOrder::reset(float initial_y, float initial_dy)
{
    if (!std::isfinite(initial_y) || !std::isfinite(initial_dy))
    {
        return false;
    }
    z1_ = initial_y;
    z2_ = initial_dy;
    z3_ = 0.0f;
    compensation_ = 0.0f;
    return true;
}

/**
 * @brief 执行一拍二阶 LESO 匀加速预测与新息校正更新
 * @param measurement   当前位置测量值 y[k]
 * @param applied_input 上一拍实际控制输入 u[k-1]
 * @return 更新有效返回 true；若产生非有限值则保留旧状态并返回 false
 */
bool EsoSecondOrder::update(float measurement, float applied_input)
{
    /* 1. ZOH 匀加速一步预测（包含 0.5 * a * dt^2 项） */
    const float delta_velocity = (z3_ + b0_ * applied_input) * d_t_;
    const float predicted_position = z1_ + d_t_ * (z2_ + 0.5f * delta_velocity);
    /* 2. 计算当前位置测量值与预测位置的新息 */
    const float error = measurement - predicted_position;
    /* 3. 用新息同时校正位置、速度与总扰动估计 */
    const float z1 = predicted_position + l1_ * error;
    const float z2 = z2_ + delta_velocity + l2_ * error;
    const float z3 = z3_ + l3_ * error;
    /* 4. 将总扰动折算为控制输入量纲的补偿量 */
    const float compensation = z3 * b0_inv_;
    /* 5. 数值合法性检查，异常时保持旧状态不变 */
    if (!std::isfinite(z1) || !std::isfinite(z2) || !std::isfinite(z3) || !std::isfinite(compensation))
    {
        return false;
    }
    /* 6. 原子提交本拍估计结果 */
    z1_ = z1;
    z2_ = z2;
    z3_ = z3;
    compensation_ = compensation;
    return true;
}

} // namespace alg
