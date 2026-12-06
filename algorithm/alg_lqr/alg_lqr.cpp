/**
 * @file alg_lqr.cpp
 * @brief 定长全状态反馈 LQR 控制器实现（纯 C++20）
 */

#include "alg_lqr.hpp"
#include "alg_common.hpp"

#include <cmath>

namespace alg {

/**
 * @brief 将控制输出安全置零并投影到 [u_min_, u_max_] 范围内
 */
void Lqr::setZeroOut()
{
    for (int i = 0; i < control_dim_; ++i)
    {
        const auto idx = static_cast<size_t>(i);
        out_[idx] = constrain(0.0f, u_min_[idx], u_max_[idx]);
    }
}

/**
 * @brief 构造定长全状态反馈 LQR 控制器并初始化反馈矩阵与输出限幅
 */
Lqr::Lqr(int state_dim, int control_dim,
         const float *gain_k, const float *u_min, const float *u_max)
{
    init(state_dim, control_dim, gain_k, u_min, u_max);
}

/**
 * @brief 初始化 LQR 状态/控制维度、行主序反馈增益矩阵 K（control_dim × state_dim）及输出上下限
 * @return 参数全部合法返回 true
 */
bool Lqr::init(int state_dim, int control_dim,
               const float *gain_k, const float *u_min, const float *u_max)
{
    /* 维度、空指针与数值有限性校验 */
    if (gain_k == nullptr || u_min == nullptr || u_max == nullptr ||
        state_dim <= 0 || state_dim > kMaxStateDim ||
        control_dim <= 0 || control_dim > kMaxCtrlDim)
    {
        return false;
    }

    if (!vecIsFinite(u_min, control_dim) || !vecIsFinite(u_max, control_dim))
    {
        return false;
    }
    for (int i = 0; i < control_dim; ++i)
    {
        if (u_min[i] > u_max[i])
        {
            return false;
        }
    }

    const int gain_len = control_dim * state_dim;
    if (!vecIsFinite(gain_k, gain_len))
    {
        return false;
    }

    /* 清空内部缓冲并写入新配置 */
    k_.fill(0.0f);
    x_ref_.fill(0.0f);
    x_now_.fill(0.0f);
    u_min_.fill(0.0f);
    u_max_.fill(0.0f);
    out_.fill(0.0f);

    state_dim_ = state_dim;
    control_dim_ = control_dim;

    for (int i = 0; i < gain_len; ++i)
    {
        k_[static_cast<size_t>(i)] = gain_k[i];
    }
    for (int i = 0; i < control_dim; ++i)
    {
        const auto idx = static_cast<size_t>(i);
        u_min_[idx] = u_min[i];
        u_max_[idx] = u_max[i];
    }

    setZeroOut();
    initialized_ = true;
    return true;
}

/**
 * @brief 运行时热更新反馈增益矩阵 K（常用于增益调度/变工况 LQR）
 */
bool Lqr::setGain(const float *gain_k)
{
    if (!initialized_ || gain_k == nullptr)
    {
        return false;
    }
    const int gain_len = control_dim_ * state_dim_;
    if (!vecIsFinite(gain_k, gain_len))
    {
        return false;
    }
    for (int i = 0; i < gain_len; ++i)
    {
        k_[static_cast<size_t>(i)] = gain_k[i];
    }
    return true;
}

/**
 * @brief 设置期望状态参考向量 x_ref
 */
void Lqr::setRef(const float *x_ref)
{
    if (!initialized_ || x_ref == nullptr)
    {
        return;
    }
    for (int i = 0; i < state_dim_; ++i)
    {
        x_ref_[static_cast<size_t>(i)] = x_ref[i];
    }
}

/**
 * @brief 设置当前测量状态向量 x_now
 */
void Lqr::setNow(const float *x_now)
{
    if (!initialized_ || x_now == nullptr)
    {
        return;
    }
    for (int i = 0; i < state_dim_; ++i)
    {
        x_now_[static_cast<size_t>(i)] = x_now[i];
    }
}

/**
 * @brief 计算全状态反馈控制量 u = clamp(K * (x_ref - x_now), u_min, u_max)
 * @return 计算有效返回 true；若状态误差或乘积出现 NaN/Inf 则安全置零并返回 false
 */
bool Lqr::calculate()
{
    if (!initialized_)
    {
        return false;
    }

    /* 1. 计算状态误差向量并做有限性保护 */
    std::array<float, kMaxStateDim> err{};
    for (int j = 0; j < state_dim_; ++j)
    {
        const auto j_idx = static_cast<size_t>(j);
        err[j_idx] = x_ref_[j_idx] - x_now_[j_idx];
        if (!std::isfinite(err[j_idx]))
        {
            setZeroOut();
            return false;
        }
    }

    /* 2. 矩阵向量乘 u = K * err 并逐通道饱和限幅 */
    for (int i = 0; i < control_dim_; ++i)
    {
        float sum = 0.0f;
        const size_t row_offset = static_cast<size_t>(i * state_dim_);
        for (int j = 0; j < state_dim_; ++j)
        {
            sum += k_[row_offset + static_cast<size_t>(j)] * err[static_cast<size_t>(j)];
        }
        if (!std::isfinite(sum))
        {
            setZeroOut();
            return false;
        }
        const auto i_idx = static_cast<size_t>(i);
        out_[i_idx] = constrain(sum, u_min_[i_idx], u_max_[i_idx]);
    }
    return true;
}

} // namespace alg
