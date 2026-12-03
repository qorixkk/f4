/**
 * @file alg_dob.h
 * @brief 一阶名义模型的 Q 滤波扰动观测器 (DOB，纯 C 移植自 H7_BSP)
 *
 * 适用于可近似为一阶惯性环节 tau * dy/dt + y = K * (u + d) 的被控对象（如电机速度环、
 * 温控、气压/液位等）。通过 ZOH 离散逆模型与二阶串联低通 Q 滤波器在线估计折算到控制输入端的
 * 等效外部扰动 d_hat，上层控制器只需从输出控制量中减去 d_hat 即可实现快速扰动抑制。
 */

#ifndef ALG_DOB_H
#define ALG_DOB_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief 一阶名义模型 DOB: time_constant * dy/dt + y = gain * (u + d)
 *
 * 内部采用两节相同截止频率的一阶 IIR 低通滤波器串联构成二阶 Q(z)，
 * 以满足逆模型物理可实现性并充分抑制高频测量噪声。
 */
typedef struct
{
    /* 预计算的离散逆模型与 Q 滤波器参数（由 ALG_DOB_Init 写入） */
    float gain_inv;        /**< 名义模型静态增益倒数 1 / gain */
    float filter_alpha;    /**< Q 滤波器单节匹配极点更新系数 1 - exp(-2*pi*fc*dt) */
    float difference_gain; /**< 逆模型差分项与第一级低通合并后的增益 filter_alpha / (gain * (1 - exp(-dt/tau))) */

    /* 运行时内部状态（由 ALG_DOB_Update 更新） */
    float pre_now;    /**< 上一周期测量值 y[k-1]，用于计算本周期一阶差分 */
    float filter_out; /**< 第一级 Q 滤波输出（中间态，尚未经过第二级平滑） */
    float out;        /**< 第二级 Q 滤波输出（最终扰动估计 d_hat，与控制输入 u 同单位） */
} ALG_DOB_FirstOrder_t;

/**
 * @brief 初始化一阶名义模型 Q 滤波扰动观测器并复位内部状态
 * @param dob           DOB 实例指针
 * @param gain          一阶名义模型静态增益 K（必须为有限非零数，稳态时 K = y / u）
 * @param time_constant 一阶名义模型时间常数 tau（单位 s，必须 > 0）
 * @param filter_hz     Q 滤波器每节低通截止频率 f_c（单位 Hz，必须满足 0 < f_c < 0.5 / d_t）
 * @param d_t           固定采样/控制周期（单位 s，必须 > 0）
 * @return              参数合法且初始化成功返回 true，否则返回 false（不修改实例）
 */
bool ALG_DOB_Init(ALG_DOB_FirstOrder_t *dob, float gain, float time_constant,
                  float filter_hz, float d_t);

/**
 * @brief 复位 DOB 内部状态（保留已配置的模型与滤波器参数）
 * @param dob         DOB 实例指针
 * @param initial_now 当前初始测量值 y[0]（写入 pre_now，防止使能首拍因差分产生巨大毛刺）
 */
void ALG_DOB_Reset(ALG_DOB_FirstOrder_t *dob, float initial_now);

/**
 * @brief 执行一拍扰动估计并返回等效输入端扰动估计值 d_hat
 * @param dob           DOB 实例指针
 * @param now           当前周期传感器测量值 y[k]
 * @param applied_input 上一周期实际施加到被控对象的控制量 u[k-1]（须为限幅后的实际值）
 * @return              等效输入端扰动估计值 d_hat（与 u 同单位，上层控制量应减去该值）
 */
float ALG_DOB_Update(ALG_DOB_FirstOrder_t *dob, float now, float applied_input);

#ifdef __cplusplus
}
#endif

#endif /* ALG_DOB_H */
