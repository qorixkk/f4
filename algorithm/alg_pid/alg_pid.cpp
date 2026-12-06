/**
 * @file alg_pid.cpp
 * @brief 带一阶 IIR 微分滤波的增强版 PID 控制器实现（纯 C++20）
 *
 * 整体计算顺序：
 *   1. 输入合法性检查（防止 NaN / Inf 污染内部状态）
 *   2. 计算误差并做连续死区处理
 *   3. 比例项 P
 *   4. 积分项 I（变速积分 + 积分分离 + 积分限幅）
 *   5. 微分项 D（可选微分先行 + 可选一阶 IIR 速率低通）
 *   6. 前馈项 F（目标增量前馈）
 *   7. 汇总输出限幅，全部有效后再一次性“原子提交”历史状态
 */

#include "alg_pid.hpp"

#include <cmath>

namespace alg {

/**
 * @brief 按配置结构初始化 PID 参数与微分支路低通滤波器（支持在线平滑重配）
 * @param cfg PID 配置结构体（增益、限幅、周期、死区、变速积分、积分分离、微分滤波）
 */
void Pid::init(const Config &cfg)
{
    /* 控制周期 d_t 必须是有限正数，否则积分/微分计算会除零或发散，直接跳过 */
    if (isInvalidFloat(cfg.d_t) || cfg.d_t <= 0.0f)
    {
        return;
    }

    /*
     * 决定微分滤波器的初值：
     * - 如果之前已经开启了微分滤波，且本次没有切换微分来源（d_first 不变），
     *   就保留上一次的滤波输出，避免在线调参时微分项突然归零产生跳变；
     * - 否则（首次开启或切换了微分来源），从 0 开始重新滤波。
     */
    const float prev_d_filter_out = (d_filter_cutoff_ > 0.0f && d_first_ == cfg.d_first)
                                        ? d_filter_.out()
                                        : 0.0f;

    k_p_ = cfg.k_p;
    k_i_ = cfg.k_i;
    k_d_ = cfg.k_d;
    k_f_ = cfg.k_f;
    i_out_max_ = cfg.i_out_max;
    out_max_ = cfg.out_max;
    d_t_ = cfg.d_t;
    dead_zone_ = cfg.dead_zone;
    i_variable_speed_a_ = cfg.i_variable_speed_a;
    i_variable_speed_b_ = cfg.i_variable_speed_b;
    i_separate_threshold_ = cfg.i_separate_threshold;
    d_first_ = cfg.d_first;

    /* 截止频率非法或 <= 0 时统一按关闭处理（0.0f） */
    d_filter_cutoff_ = (!isInvalidFloat(cfg.d_filter_cutoff) && cfg.d_filter_cutoff > 0.0f)
                           ? cfg.d_filter_cutoff
                           : 0.0f;

    /* 配置微分支路的一阶 IIR 低通滤波器（采样频率 = 1 / d_t） */
    if (d_filter_cutoff_ > 0.0f)
    {
        d_filter_.init(d_filter_cutoff_, 1.0f / d_t_);
        /* 显式设定初值，避免 IIR 默认的首帧直通把第一次差分尖峰直接放出去 */
        d_filter_.reset(prev_d_filter_out);
    }
    else
    {
        d_filter_.reset(0.0f);
    }
}

/**
 * @brief 清零 PID 全部历史误差、积分累加量、输出与微分滤波器状态
 */
void Pid::reset()
{
    target_ = 0.0f;
    now_ = 0.0f;
    pre_now_ = 0.0f;
    pre_target_ = 0.0f;
    pre_out_ = 0.0f;
    pre_error_ = 0.0f;
    integral_error_ = 0.0f;
    out_ = 0.0f;
    d_filter_.reset(0.0f);
}

/**
 * @brief 执行一拍 PID 控制律计算并返回限幅后的控制输出
 * @param target 本拍目标参考值
 * @param now    本拍实际测量反馈值
 * @return 限幅后的控制量；若输入或中间结果非法则保持上一拍输出不变
 */
float Pid::calculate(float target, float now)
{
    /* 1. 入口安全检查：任一输入为 NaN/Inf 或 d_t 未正确初始化时，直接保持上一拍输出 */
    if (isInvalidFloat(target) || isInvalidFloat(now) ||
        isInvalidFloat(d_t_) || d_t_ <= 0.0f)
    {
        return out_;
    }

    target_ = target;
    now_ = now;

    /* 2. 计算原始误差，并防止极大数相减溢出 */
    float error = target - now;
    if (isInvalidFloat(error))
    {
        return out_;
    }

    /* abs_error 在死区外保留扣除死区前的原始误差幅值，使变速积分/积分分离阈值语义更直观 */
    float abs_error = abs(error);

    /* 3. 连续死区处理 */
    if (abs_error <= dead_zone_)
    {
        error = 0.0f;
        abs_error = 0.0f;
    }
    else if (error > 0.0f)
    {
        error -= dead_zone_;
    }
    else
    {
        error += dead_zone_;
    }

    /* 4. 比例项 P */
    const float p_out = k_p_ * error;

    /* 5. 变速积分系数 speed_ratio ∈ [0, 1] */
    float speed_ratio = 0.0f;
    if (i_variable_speed_a_ == 0.0f && i_variable_speed_b_ == 0.0f)
    {
        speed_ratio = 1.0f;
    }
    else if (abs_error <= i_variable_speed_a_)
    {
        speed_ratio = 1.0f;
    }
    else if (abs_error < i_variable_speed_b_)
    {
        speed_ratio = (i_variable_speed_b_ - abs_error) /
                      (i_variable_speed_b_ - i_variable_speed_a_);
    }
    else
    {
        speed_ratio = 0.0f;
    }

    /* 6. 积分项 I（积分分离 + 累加 + 限幅） */
    float next_integral = 0.0f;
    float i_out = 0.0f;
    const bool separate = (i_separate_threshold_ != 0.0f) &&
                          (abs_error >= i_separate_threshold_);
    if (k_i_ != 0.0f && !separate)
    {
        next_integral = integral_error_ + speed_ratio * d_t_ * error;
        if (!std::isfinite(next_integral))
        {
            return out_;
        }
        if (i_out_max_ != 0.0f)
        {
            const float integral_max = abs(i_out_max_ / k_i_);
            next_integral = constrain(next_integral, -integral_max, integral_max);
        }
        i_out = k_i_ * next_integral;
    }

    /* 7. 微分项 D（支持微分先行 + 一阶 IIR 低通滤波） */
    const float d_delta = (d_first_ == DFirst::Disable)
                              ? (error - pre_error_)
                              : (pre_now_ - now);
    const bool filter_d = (d_filter_cutoff_ > 0.0f);

    /* 在临时副本 next_filter 上推进滤波，保证异常返回时不会污染原滤波器状态 */
    IirFirstOrder next_filter = d_filter_;
    float d_out = 0.0f;
    if (filter_d)
    {
        const float rate = d_delta / d_t_;
        if (!std::isfinite(rate))
        {
            return out_;
        }
        next_filter.setNow(rate);
        next_filter.calculate();
        d_out = k_d_ * next_filter.out();
    }
    else
    {
        d_out = k_d_ * d_delta / d_t_;
    }

    /* 8. 前馈项 F */
    const float f_out = k_f_ * (target - pre_target_);

    /* 9. 四项求和与最终合法性检查 */
    float next_out = p_out + i_out + d_out + f_out;
    if (!std::isfinite(error) || !std::isfinite(next_out))
    {
        return out_;
    }

    /* 10. 总输出限幅（out_max_ == 0 表示不限制） */
    if (out_max_ != 0.0f)
    {
        next_out = constrain(next_out, -out_max_, out_max_);
    }

    /* 11. 原子提交 */
    if (filter_d)
    {
        d_filter_ = next_filter;
    }
    integral_error_ = next_integral;
    out_ = next_out;
    pre_now_ = now;
    pre_target_ = target;
    pre_out_ = next_out;
    pre_error_ = error;

    return out_;
}

} // namespace alg
