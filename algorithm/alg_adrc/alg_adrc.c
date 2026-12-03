/**
 * @file alg_adrc.c
 * @brief 临界阻尼线性跟踪微分器 (TD) 与二阶线性自抗扰控制器 (LADRC) (纯 C 移植自 H7_BSP)
 *
 * 实现要点：
 *   1. 线性跟踪微分器 (TD)：对临界阻尼二阶系统 G(s) = w^2 / (s + w)^2 做零阶保持（ZOH）
 *      精确离散化；当 w*dt < 0.01 时使用泰勒级数展开计算位置增益，避免单精度浮点相近数抵消；
 *   2. 二阶 LADRC：内部通过二阶 LESO 估计 (z1, z2, z3) 并折算扰动补偿量 z3/b0；
 *      状态反馈增益 (k_position, k_velocity) 按 ZOH 离散闭环双极点 p_c = exp(-omega_c * d_t)
 *      精确配置，兼顾高采样率与中低采样率下的阻尼一致性。
 */

#include "alg_adrc.h"

/**
 * @brief 初始化临界阻尼线性跟踪微分器（ZOH 精确离散）
 * @note  令 h = omega * d_t，p = exp(-h)，则对常值目标 r 的精确一步状态转移为：
 *          v1[k] = v1[k-1] + (1 - p - h*p) * (r - v1[k-1]) + (d_t * p) * v2[k-1]
 *          v2[k] = (1 - h) * p * v2[k-1] + (omega * h * p) * (r - v1[k-1])
 */
bool ALG_TD_Init(ALG_TD_t *td, float omega, float d_t)
{
    /* 参数合法性检查：指针非空，带宽 omega 与周期 d_t 均为有限正数 */
    if (td == NULL || !isfinite(omega) || omega <= 0.0f || !isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega * d_t;
    if (!isfinite(bandwidth_step) || bandwidth_step <= 0.0f)
    {
        return false;
    }

    const float pole = expf(-bandwidth_step);
    const float scaled_pole = bandwidth_step * pole;
    /*
     * 计算 position_gain = 1 - exp(-h) - h * exp(-h)：
     * 当 h < 0.01 时，直接相减在 float32 下会丢失大量有效位，
     * 改用四阶泰勒展开 h^2 * (1/2 - h/3 + h^2/8) 保证高精度。
     */
    const float position_gain = (bandwidth_step < 0.01f)
                                    ? bandwidth_step * bandwidth_step *
                                          (0.5f - bandwidth_step * (1.0f / 3.0f - bandwidth_step * 0.125f))
                                    : (-expm1f(-bandwidth_step) - scaled_pole);
    const float velocity_gain = omega * scaled_pole;
    if (position_gain <= 0.0f || !isfinite(velocity_gain))
    {
        return false;
    }

    /* 保存离散状态转移矩阵系数并复位输出为 0 */
    td->position_gain = position_gain;
    td->position_from_velocity = d_t * pole;
    td->velocity_gain = velocity_gain;
    td->velocity_retention = pole - scaled_pole;
    return ALG_TD_Reset(td, 0.0f);
}

/**
 * @brief 复位跟踪微分器位置到指定初值，速度清零
 */
bool ALG_TD_Reset(ALG_TD_t *td, float position)
{
    if (td == NULL || !isfinite(position))
    {
        return false;
    }
    td->position = position;
    td->velocity = 0.0f;
    return true;
}

/**
 * @brief 执行一拍跟踪微分器更新
 * @note  先在局部变量计算新状态，通过 isfinite() 校验后再原子写回，防止 NaN/Inf 污染。
 */
bool ALG_TD_Update(ALG_TD_t *td, float target)
{
    if (td == NULL)
    {
        return false;
    }
    /* 当前平滑位置与目标值的跟踪误差 */
    const float error = target - td->position;
    /* ZOH 精确一步推进平滑位置与解析速度 */
    const float position = td->position + (td->position_gain * error + td->position_from_velocity * td->velocity);
    const float velocity = td->velocity_retention * td->velocity + td->velocity_gain * error;
    if (!isfinite(position) || !isfinite(velocity))
    {
        return false;
    }
    td->position = position;
    td->velocity = velocity;
    return true;
}

/**
 * @brief 初始化二阶线性自抗扰控制器（LADRC）
 * @note  状态反馈增益按 ZOH 离散闭环极点 p_c = exp(-omega_c * d_t) 精确配置，
 *        令 beta_c = 1 - p_c，rate = beta_c / d_t：
 *          k_position = (rate^2) / b0
 *          k_velocity = (rate / b0) * (2 - 0.5 * beta_c)
 *        当 d_t -> 0 时自然退化为连续域临界阻尼公式 k_p = omega_c^2 / b0, k_d = 2*omega_c / b0。
 */
bool ALG_LADRC_Init(ALG_LADRC_SecondOrder_t *adrc, float b0, float omega_o,
                    float omega_c, float out_max, float d_t)
{
    if (adrc == NULL)
    {
        return false;
    }
    /* 检查核心参数：b0 非零，omega_c / out_max / d_t 均为正有限数（omega_o 由 ESO Init 检查） */
    if (!isfinite(b0) || b0 == 0.0f || !isfinite(omega_c) || omega_c <= 0.0f ||
        !isfinite(out_max) || out_max <= 0.0f || !isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    /* 计算 ZOH 离散闭环反馈增益（已包含 1/b0 缩放，控制律中直接与误差相乘即可） */
    const float bandwidth_step = omega_c * d_t;
    const float pole_distance = -expm1f(-bandwidth_step);
    const float rate = pole_distance / d_t;
    const float k_position = (rate / b0) * rate;
    const float k_velocity = (rate / b0) * (2.0f - 0.5f * pole_distance);
    /* 同时初始化内置二阶 LESO，任一步骤失败均直接返回 false */
    if (!isfinite(bandwidth_step) || !isfinite(k_position) || k_position == 0.0f ||
        !isfinite(k_velocity) || k_velocity == 0.0f ||
        !ALG_ESO_SecondOrder_Init(&adrc->observer, b0, omega_o, d_t))
    {
        return false;
    }

    /* 写入控制器配置并清零参考值与输出 */
    adrc->k_position = k_position;
    adrc->k_velocity = k_velocity;
    adrc->out_max = out_max;
    adrc->ref_position = 0.0f;
    adrc->ref_velocity = 0.0f;
    adrc->out = 0.0f;
    return true;
}

/**
 * @brief 复位 LADRC 与内置二阶 ESO 状态
 * @note  将参考位置同步到当前 position、参考速度和输出清零，避免重新使能瞬间出现大幅阶跃输出。
 */
bool ALG_LADRC_Reset(ALG_LADRC_SecondOrder_t *adrc, float position, float velocity)
{
    if (adrc == NULL || !ALG_ESO_SecondOrder_Reset(&adrc->observer, position, velocity))
    {
        return false;
    }
    adrc->ref_position = position;
    adrc->ref_velocity = 0.0f;
    adrc->out = 0.0f;
    return true;
}

/**
 * @brief 设置目标参考位置与参考速度（不执行计算）
 */
void ALG_LADRC_SetRef(ALG_LADRC_SecondOrder_t *adrc, float position, float velocity)
{
    if (adrc == NULL)
    {
        return;
    }
    adrc->ref_position = position;
    adrc->ref_velocity = velocity;
}

/**
 * @brief 使用上一周期本控制器自身输出 adrc->out 作为观测输入，执行一次 LADRC 计算
 * @note  若外部没有对 adrc->out 做额外限幅或覆盖，调用本函数即可。
 */
bool ALG_LADRC_Calculate(ALG_LADRC_SecondOrder_t *adrc, float measurement)
{
    if (adrc == NULL)
    {
        return false;
    }
    return ALG_LADRC_CalculateWithInput(adrc, measurement, adrc->out);
}

/**
 * @brief 使用外部传入的上一周期实际施加控制量执行一次 LADRC 计算
 * @note  计算流程：
 *        1. 用 (measurement, applied_input) 更新内置二阶 ESO，获得 z1(位置)、z2(速度) 与 compensation(z3/b0)；
 *        2. 计算线性状态误差反馈 + 主动扰动抵消：
 *             command = k_position * (ref_pos - z1) + k_velocity * (ref_vel - z2) - compensation
 *        3. 校验有限性后执行 [-out_max, +out_max] 对称限幅，写入 adrc->out。
 */
bool ALG_LADRC_CalculateWithInput(ALG_LADRC_SecondOrder_t *adrc, float measurement, float applied_input)
{
    if (adrc == NULL)
    {
        return false;
    }
    /* 1. 更新内置二阶观测器；若更新失败，安全归零输出并返回 false */
    if (!ALG_ESO_SecondOrder_Update(&adrc->observer, measurement, applied_input))
    {
        adrc->out = 0.0f;
        return false;
    }

    /* 2. 离散 PD 状态反馈（已含 1/b0）减去观测器折算的总扰动补偿量 */
    const float command = adrc->k_position * (adrc->ref_position - adrc->observer.z1) +
                          adrc->k_velocity * (adrc->ref_velocity - adrc->observer.z2) -
                          adrc->observer.compensation;
    if (!isfinite(command))
    {
        adrc->out = 0.0f;
        return false;
    }

    /* 3. 对称输出限幅并保存为本周期控制量 */
    adrc->out = alg_constrain_f32(command, -adrc->out_max, adrc->out_max);
    return true;
}
