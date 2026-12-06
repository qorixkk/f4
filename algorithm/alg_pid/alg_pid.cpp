/**
 * @file alg_pid.cpp
 * @brief 带一阶 IIR 微分滤波的增强版 PID 算法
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

#include "alg_pid.h"

#include <cmath>

/**
 * @brief 初始化或在线更新 PID 参数
 * @note  本函数只更新配置参数，不清空已有的积分与历史状态，便于运行时在线调参；
 *        如需清空历史状态（如电机急停后重新使能），请调用 ALG_PID_Reset()。
 */
void ALG_PID_Init(ALG_PID_t *pid, const ALG_PID_Config_t *cfg)
{
    /* 空指针保护 */
    if (pid == nullptr || cfg == nullptr)
    {
        return;
    }

    /* 控制周期 d_t 必须是有限正数，否则积分/微分计算会除零或发散，直接跳过 */
    if (alg_is_invalid_float(cfg->d_t) || cfg->d_t <= 0.0f)
    {
        return;
    }

    /*
     * 决定微分滤波器的初值：
     * - 如果之前已经开启了微分滤波，且本次没有切换微分来源（d_first 不变），
     *   就保留上一次的滤波输出，避免在线调参时微分项突然归零产生跳变；
     * - 否则（首次开启或切换了微分来源），从 0 开始重新滤波。
     */
    const float prev_d_filter_out = (pid->d_filter_cutoff > 0.0f && pid->d_first == cfg->d_first)
                                        ? pid->d_filter.out
                                        : 0.0f;

    /* 拷贝各项控制参数 */
    pid->k_p = cfg->k_p;
    pid->k_i = cfg->k_i;
    pid->k_d = cfg->k_d;
    pid->k_f = cfg->k_f;
    pid->i_out_max = cfg->i_out_max;
    pid->out_max = cfg->out_max;
    pid->d_t = cfg->d_t;
    pid->dead_zone = cfg->dead_zone;
    pid->i_variable_speed_a = cfg->i_variable_speed_a;
    pid->i_variable_speed_b = cfg->i_variable_speed_b;
    pid->i_separate_threshold = cfg->i_separate_threshold;
    pid->d_first = cfg->d_first;

    /* 截止频率非法或 <= 0 时统一按关闭处理（0.0f） */
    pid->d_filter_cutoff = (!alg_is_invalid_float(cfg->d_filter_cutoff) && cfg->d_filter_cutoff > 0.0f)
                               ? cfg->d_filter_cutoff
                               : 0.0f;

    /* 配置微分支路的一阶 IIR 低通滤波器（采样频率 = 1 / d_t） */
    if (pid->d_filter_cutoff > 0.0f)
    {
        ALG_IIR_FirstOrder_Init(&pid->d_filter, pid->d_filter_cutoff, 1.0f / pid->d_t);
        /* 显式设定初值，避免 IIR 默认的首帧直通把第一次差分尖峰直接放出去 */
        ALG_IIR_FirstOrder_Reset(&pid->d_filter, prev_d_filter_out);
    }
    else
    {
        ALG_IIR_FirstOrder_Reset(&pid->d_filter, 0.0f);
    }
}

/**
 * @brief 清空 PID 内部所有历史状态（不改变配置参数）
 * @note  常用于电机失能/急停、模式切换或重新上电前，防止旧积分造成瞬间猛冲。
 */
void ALG_PID_Reset(ALG_PID_t *pid)
{
    if (pid == nullptr)
    {
        return;
    }
    pid->target = 0.0f;
    pid->now = 0.0f;
    pid->pre_now = 0.0f;
    pid->pre_target = 0.0f;
    pid->pre_out = 0.0f;
    pid->pre_error = 0.0f;
    pid->integral_error = 0.0f;
    pid->out = 0.0f;
    ALG_IIR_FirstOrder_Reset(&pid->d_filter, 0.0f);
}

/**
 * @brief 执行一次定周期 PID 计算
 * @param pid    PID 实例指针
 * @param target 期望目标值（注意：第 2 个参数是目标，不是测量！）
 * @param now    当前实际测量值
 * @return       限幅后的控制输出；若输入或计算出现异常，返回上一拍有效输出
 */
float ALG_PID_Calculate(ALG_PID_t *pid, float target, float now)
{
    /* 1. 入口安全检查：任一输入为 NaN/Inf 或 d_t 未正确初始化时，直接保持上一拍输出 */
    if (pid == nullptr || alg_is_invalid_float(target) || alg_is_invalid_float(now) ||
        alg_is_invalid_float(pid->d_t) || pid->d_t <= 0.0f)
    {
        return (pid != nullptr) ? pid->out : 0.0f;
    }

    pid->target = target;
    pid->now = now;

    /* 2. 计算原始误差，并防止极大数相减溢出 */
    float error = target - now;
    if (alg_is_invalid_float(error))
    {
        return pid->out;
    }

    /*
     * abs_error 用于后续死区判断、变速积分和积分分离。
     * 注意：在死区外时，abs_error 保留的是“扣除死区前的原始误差幅值”，
     * 这样变速积分和积分分离的阈值调参语义更直观。
     */
    float abs_error = alg_abs_f32(error);

    /*
     * 3. 连续死区处理：
     * - |error| <= dead_zone：误差归零，抑制微小噪声引起的抖动；
     * - |error| >  dead_zone：扣除 dead_zone 宽度，使误差在 ±dead_zone 边界处连续，
     *                         不会像“一进死区直接突变到 0”那样引起阶跃抖动。
     */
    if (abs_error <= pid->dead_zone)
    {
        error = 0.0f;
        abs_error = 0.0f;
    }
    else if (error > 0.0f)
    {
        error -= pid->dead_zone;
    }
    else
    {
        error += pid->dead_zone;
    }

    /* 4. 比例项 P */
    const float p_out = pid->k_p * error;

    /*
     * 5. 变速积分系数 speed_ratio ∈ [0, 1]：
     * - A == 0 && B == 0：关闭变速积分，恒为 1.0（常规积分）；
     * - |e| <= A：误差小，全速积分（1.0），快速消除静差；
     * - A < |e| < B：误差中等，积分速率从 1 线性降到 0；
     * - |e| >= B：误差大，停止继续累加（0.0），防止大阶跃积分饱和引起超调。
     */
    float speed_ratio = 0.0f;
    if (pid->i_variable_speed_a == 0.0f && pid->i_variable_speed_b == 0.0f)
    {
        speed_ratio = 1.0f;
    }
    else if (abs_error <= pid->i_variable_speed_a)
    {
        speed_ratio = 1.0f;
    }
    else if (abs_error < pid->i_variable_speed_b)
    {
        speed_ratio = (pid->i_variable_speed_b - abs_error) /
                      (pid->i_variable_speed_b - pid->i_variable_speed_a);
    }
    else
    {
        speed_ratio = 0.0f;
    }

    /*
     * 6. 积分项 I（积分分离 + 累加 + 限幅）：
     * - 当 k_i == 0 或触发积分分离（|e| >= i_separate_threshold）时，
     *   直接把 next_integral 置 0（清空积分而非冻结，避免之后带入陈旧累积量）。
     * - 使用临时变量 next_integral 计算，等最后确认全局无 NaN/Inf 再写回 pid->integral_error。
     */
    float next_integral = 0.0f;
    float i_out = 0.0f;
    const bool separate = (pid->i_separate_threshold != 0.0f) &&
                          (abs_error >= pid->i_separate_threshold);
    if (pid->k_i != 0.0f && !separate)
    {
        next_integral = pid->integral_error + speed_ratio * pid->d_t * error;
        if (!std::isfinite(next_integral))
        {
            return pid->out;
        }
        if (pid->i_out_max != 0.0f)
        {
            /* 将输出限幅折算为积分器状态上限，同时兼容 k_i 为负数的情况 */
            const float integral_max = alg_abs_f32(pid->i_out_max / pid->k_i);
            next_integral = alg_constrain_f32(next_integral, -integral_max, integral_max);
        }
        i_out = pid->k_i * next_integral;
    }

    /*
     * 7. 微分项 D（支持微分先行 + 一阶 IIR 低通滤波）：
     * - 常规微分：对误差求差分 (error - pre_error)；
     * - 微分先行：对测量值求负差分 (pre_now - now)，相当于目标不变时的误差变化率，
     *             可完全避免目标值阶跃跳变时造成的“微分冲击”。
     */
    const float d_delta = (pid->d_first == ALG_PID_D_FIRST_DISABLE)
                              ? (error - pid->pre_error)
                              : (pid->pre_now - now);
    const bool filter_d = (pid->d_filter_cutoff > 0.0f);

    /* 在临时副本 next_filter 上推进滤波，保证异常返回时不会污染原滤波器状态 */
    ALG_IIR_FirstOrder_t next_filter = pid->d_filter;
    float d_out;
    if (filter_d)
    {
        /* 先对变化率 (d_delta / d_t) 滤波，再乘 k_d：这样在线修改 k_d 不会混入旧滤波历史 */
        const float rate = d_delta / pid->d_t;
        if (!std::isfinite(rate))
        {
            return pid->out;
        }
        ALG_IIR_FirstOrder_SetNow(&next_filter, rate);
        ALG_IIR_FirstOrder_Calculate(&next_filter);
        d_out = pid->k_d * next_filter.out;
    }
    else
    {
        /* 关闭滤波时直接计算微分，不引入额外相位延迟 */
        d_out = pid->k_d * d_delta / pid->d_t;
    }

    /* 8. 前馈项 F：对目标单周期增量做前馈（不除以 d_t），用于提升动态跟踪响应 */
    const float f_out = pid->k_f * (target - pid->pre_target);

    /* 9. 四项求和与最终合法性检查 */
    float next_out = p_out + i_out + d_out + f_out;
    if (!std::isfinite(error) || !std::isfinite(next_out))
    {
        return pid->out;
    }

    /* 10. 总输出限幅（out_max == 0 表示不限制） */
    if (pid->out_max != 0.0f)
    {
        next_out = alg_constrain_f32(next_out, -pid->out_max, pid->out_max);
    }

    /* 11. 原子提交：确认所有候选结果均有效后，再统一更新内部历史状态 */
    if (filter_d)
    {
        pid->d_filter = next_filter;
    }
    pid->integral_error = next_integral;
    pid->out = next_out;
    pid->pre_now = now;
    pid->pre_target = target;
    pid->pre_out = next_out;
    pid->pre_error = error;

    return pid->out;
}

namespace alg {

void Pid::init(const Config &cfg)
{
    const ALG_PID_Config_t c_cfg = {
        .k_p = cfg.k_p,
        .k_i = cfg.k_i,
        .k_d = cfg.k_d,
        .k_f = cfg.k_f,
        .i_out_max = cfg.i_out_max,
        .out_max = cfg.out_max,
        .d_t = cfg.d_t,
        .dead_zone = cfg.dead_zone,
        .i_variable_speed_a = cfg.i_variable_speed_a,
        .i_variable_speed_b = cfg.i_variable_speed_b,
        .i_separate_threshold = cfg.i_separate_threshold,
        .d_first = cfg.d_first,
        .d_filter_cutoff = cfg.d_filter_cutoff,
    };
    ALG_PID_Init(&state_, &c_cfg);
}

void Pid::reset()
{
    ALG_PID_Reset(&state_);
}

float Pid::calculate(float target, float now)
{
    return ALG_PID_Calculate(&state_, target, now);
}

} // namespace alg
