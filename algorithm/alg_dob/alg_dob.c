/**
 * @file alg_dob.c
 * @brief 一阶名义模型的 Q 滤波扰动观测器 (DOB，纯 C 移植自 H7_BSP)
 *
 * 实现要点：
 *   1. 对一阶名义模型 tau * dy/dt + y = gain * (u + d) 做零阶保持（ZOH）精确离散化，
 *      反解等效输入端扰动：
 *        d_raw[k] = (y[k] - y[k-1]) / (gain * model_step) + y[k-1] / gain - u[k-1]
 *      其中 model_step = 1 - exp(-d_t / tau)；
 *   2. 将 d_raw[k] 送入两节串联的匹配极点一阶 IIR 低通 Q 滤波器（截止频率 filter_hz），
 *      并在第一级更新中将 difference_gain = filter_alpha / (gain * model_step) 预合并，
 *      减少每拍除法与中间放大误差。
 */

#include "alg_dob.h"

/**
 * @brief 初始化一阶名义模型 Q 滤波扰动观测器
 * @note  参数需满足：gain != 0，time_constant > 0，filter_hz > 0，d_t > 0，
 *        且 filter_hz * d_t < 0.5（严格低于奈奎斯特频率）。
 */
bool ALG_DOB_Init(ALG_DOB_FirstOrder_t *dob, float gain, float time_constant,
                  float filter_hz, float d_t)
{
    /* 参数合法性与奈奎斯特采样条件检查 */
    if (dob == NULL ||
        alg_is_invalid_float(gain) ||
        alg_is_invalid_float(time_constant) ||
        alg_is_invalid_float(filter_hz) ||
        alg_is_invalid_float(d_t) ||
        gain == 0.0f || time_constant <= 0.0f ||
        filter_hz <= 0.0f || d_t <= 0.0f ||
        filter_hz * d_t >= 0.5f)
    {
        return false;
    }

    /*
     * 预计算 ZOH 逆模型系数与匹配极点一阶低通系数：
     * - model_step   = 1 - exp(-d_t / tau)，使用 -expm1f() 保证 d_t << tau 时高精度
     * - filter_alpha = 1 - exp(-2 * pi * f_c * d_t)
     * - difference_gain = filter_alpha / (gain * model_step)，合并逆模型差分与第一级低通缩放
     */
    const float model_step = -expm1f(-d_t / time_constant);
    const float gain_inv = 1.0f / gain;
    const float filter_alpha = -expm1f(-2.0f * ALG_PI * filter_hz * d_t);
    const float difference_gain = filter_alpha / (gain * model_step);
    if (alg_is_invalid_float(gain_inv) ||
        alg_is_invalid_float(difference_gain) || filter_alpha <= 0.0f)
    {
        return false;
    }

    /* 写入预计算参数并清零滤波器状态 */
    dob->gain_inv = gain_inv;
    dob->filter_alpha = filter_alpha;
    dob->difference_gain = difference_gain;
    ALG_DOB_Reset(dob, 0.0f);
    return true;
}

/**
 * @brief 复位 DOB 内部历史状态（不改变模型与 Q 滤波器参数）
 * @note  建议在电机使能或模式切换前传入当前测量值 initial_now，
 *        避免首拍 (now - pre_now) 产生虚假微分尖峰。
 */
void ALG_DOB_Reset(ALG_DOB_FirstOrder_t *dob, float initial_now)
{
    if (dob == NULL)
    {
        return;
    }
    dob->pre_now = initial_now;
    dob->filter_out = 0.0f;
    dob->out = 0.0f;
}

/**
 * @brief 执行一拍扰动观测更新
 * @note  等价于：
 *          d_raw[k]      = (now - pre_now) / (gain * model_step) + gain_inv * pre_now - applied_input
 *          filter_out[k] = filter_out[k-1] + filter_alpha * (d_raw[k] - filter_out[k-1])
 *          out[k]        = out[k-1]        + filter_alpha * (filter_out[k] - out[k-1])
 *        输出的 dob->out 与控制输入 u 同单位，满足 y = P_n * (u + d)，
 *        因此上层控制器应使用 u_cmd = u_nominal - dob->out 进行扰动抵消。
 */
float ALG_DOB_Update(ALG_DOB_FirstOrder_t *dob, float now, float applied_input)
{
    if (dob == NULL)
    {
        return 0.0f;
    }
    /* 第一级 Q 滤波：合并离散逆模型差分项与稳态残差项 */
    dob->filter_out += dob->difference_gain * (now - dob->pre_now) +
                       dob->filter_alpha * (dob->gain_inv * dob->pre_now - applied_input - dob->filter_out);
    /* 第二级 Q 滤波：进一步滚降高频测量噪声，使等效 Q(s) 具备二阶低通特性 */
    dob->out += dob->filter_alpha * (dob->filter_out - dob->out);
    /* 缓存本周期测量值供下一周期差分使用 */
    dob->pre_now = now;
    return dob->out;
}
