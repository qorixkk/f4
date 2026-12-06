/**
 * @file alg_dob.cpp
 * @brief 一阶名义模型的 Q 滤波扰动观测器 (DOB) 实现（纯 C++20）
 */

#include "alg_dob.hpp"
#include "alg_common.hpp"

#include <cmath>

namespace alg {

/**
 * @brief 构造一阶扰动观测器 (DOB) 并初始化名义模型与 Q 滤波器参数
 * @param gain          名义一阶对象直流增益 K（非零）
 * @param time_constant 名义对象时间常数 T（s，> 0）
 * @param filter_hz     Q 滤波器截止频率（Hz，需满足 0 < filter_hz < 1/(2*d_t)）
 * @param d_t           采样周期（s，> 0）
 */
DobFirstOrder::DobFirstOrder(float gain, float time_constant, float filter_hz, float d_t)
{
    init(gain, time_constant, filter_hz, d_t);
}

/**
 * @brief 初始化一阶 DOB 的离散逆模型与二阶 Q 滤波器系数
 * @return 参数合法且数值有效返回 true
 */
bool DobFirstOrder::init(float gain, float time_constant, float filter_hz, float d_t)
{
    /* 参数合法性与奈奎斯特采样条件检查 */
    if (isInvalidFloat(gain) ||
        isInvalidFloat(time_constant) ||
        isInvalidFloat(filter_hz) ||
        isInvalidFloat(d_t) ||
        gain == 0.0f || time_constant <= 0.0f ||
        filter_hz <= 0.0f || d_t <= 0.0f ||
        filter_hz * d_t >= 0.5f)
    {
        return false;
    }

    /* ZOH 离散化一阶名义对象与 Q 滤波器单级极点：使用 -expm1(-x) 提高小步长精度 */
    const float model_step = -std::expm1(-d_t / time_constant);
    const float gain_inv = 1.0f / gain;
    const float filter_alpha = -std::expm1(-2.0f * kPi * filter_hz * d_t);
    const float difference_gain = filter_alpha / (gain * model_step);
    if (isInvalidFloat(gain_inv) ||
        isInvalidFloat(difference_gain) || filter_alpha <= 0.0f)
    {
        return false;
    }

    gain_inv_ = gain_inv;
    filter_alpha_ = filter_alpha;
    difference_gain_ = difference_gain;
    reset(0.0f);
    return true;
}

/**
 * @brief 复位 DOB 内部滤波器状态并对齐当前测量初值
 * @param initial_now 初始测量值（用于避免首拍差分尖峰）
 */
void DobFirstOrder::reset(float initial_now)
{
    pre_now_ = initial_now;
    filter_out_ = 0.0f;
    out_ = 0.0f;
}

/**
 * @brief 执行一拍扰动观测更新，返回折算到控制输入端的等效扰动估计值
 * @param now           当前被控量测量值
 * @param applied_input 上一拍实际施加的控制输入
 * @return 滤波后的输入端等效扰动估计
 */
float DobFirstOrder::update(float now, float applied_input)
{
    /* 第一级 Q 滤波：合并离散逆模型差分项与稳态残差项 */
    filter_out_ += difference_gain_ * (now - pre_now_) +
                   filter_alpha_ * (gain_inv_ * pre_now_ - applied_input - filter_out_);
    /* 第二级 Q 滤波：进一步滚降高频测量噪声，使等效 Q(s) 具备二阶低通特性 */
    out_ += filter_alpha_ * (filter_out_ - out_);
    /* 缓存本周期测量值供下一周期差分使用 */
    pre_now_ = now;
    return out_;
}

} // namespace alg
