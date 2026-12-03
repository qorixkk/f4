/**
 * @file alg_lqr.h
 * @brief 定长全状态反馈 LQR 控制器: u = K * (x_ref - x_now) (纯 C 移植自 H7_BSP)
 *
 * 适用于离线求解黎卡提方程得到反馈增益矩阵 K 后的嵌入式在线控制，支持多输入多输出（MIMO）、
 * 在线增益调度（如轮腿机器人随腿长插值更新 K）、逐通道不对称输出限幅及 NaN/Inf 安全回零保护。
 *
 * 符号约定：
 *   u = clip(K * (x_ref - x_now), u_min, u_max)
 *   与 MATLAB/Python `lqr(A, B, Q, R)` 求得的经典反馈律 u = -K*(x - x_ref) 完全等价，
 *   只要模型状态与输入正方向一致，可直接填入 K 矩阵，无需取反。
 */

#ifndef ALG_LQR_H
#define ALG_LQR_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief 支持的最大状态维度（可在编译选项中通过 -D 覆盖）。 */
#ifndef ALG_LQR_MAX_STATE_DIM
#define ALG_LQR_MAX_STATE_DIM 8
#endif

/** @brief 支持的最大控制输入维度（可在编译选项中通过 -D 覆盖）。 */
#ifndef ALG_LQR_MAX_CTRL_DIM
#define ALG_LQR_MAX_CTRL_DIM 4
#endif

/**
 * @brief 定长全状态反馈 LQR 控制器实例
 */
typedef struct
{
    int state_dim;    /**< 实际状态向量维度 n，须满足 1 <= state_dim <= ALG_LQR_MAX_STATE_DIM。 */
    int control_dim;  /**< 实际控制输出维度 m，须满足 1 <= control_dim <= ALG_LQR_MAX_CTRL_DIM。 */
    bool initialized; /**< 初始化成功标志；未初始化时所有更新与计算接口均安全拒绝。 */

    float k[ALG_LQR_MAX_CTRL_DIM * ALG_LQR_MAX_STATE_DIM]; /**< 状态反馈增益矩阵 K，行优先排布 [control_dim x state_dim]。 */
    float x_ref[ALG_LQR_MAX_STATE_DIM];                    /**< 期望参考状态向量 x_ref（长度 state_dim）。 */
    float x_now[ALG_LQR_MAX_STATE_DIM];                    /**< 当前实测/估计状态向量 x_now（长度 state_dim）。 */
    float u_min[ALG_LQR_MAX_CTRL_DIM];                     /**< 各控制通道输出下限（长度 control_dim，须 <= u_max）。 */
    float u_max[ALG_LQR_MAX_CTRL_DIM];                     /**< 各控制通道输出上限（长度 control_dim，须 >= u_min）。 */
    float out[ALG_LQR_MAX_CTRL_DIM];                       /**< 最近一次计算得到的限幅控制输出 u（长度 control_dim）。 */
} ALG_LQR_t;

/**
 * @brief 初始化 LQR 控制器实例、增益矩阵与输出上下限
 * @param lqr         控制器实例指针
 * @param state_dim   状态维度 n（1 ~ ALG_LQR_MAX_STATE_DIM）
 * @param control_dim 控制维度 m（1 ~ ALG_LQR_MAX_CTRL_DIM）
 * @param gain_k      行优先增益矩阵 K，长度 control_dim * state_dim，元素须全有限
 * @param u_min       各通道输出下限数组，长度 control_dim
 * @param u_max       各通道输出上限数组，长度 control_dim，须满足 u_min[i] <= u_max[i]
 * @return true       初始化成功；false 参数非法或含 NaN/Inf
 */
bool ALG_LQR_Init(ALG_LQR_t *lqr, int state_dim, int control_dim,
                  const float *gain_k, const float *u_min, const float *u_max);

/**
 * @brief 运行时在线更新增益矩阵 K（用于增益调度，例如随腿长/速度实时切换 K）
 * @param lqr    已初始化的控制器实例
 * @param gain_k 新的行优先增益矩阵，长度 control_dim * state_dim，须全有限
 * @return true  更新成功；false 未初始化、指针为空或含 NaN/Inf（保留旧矩阵）
 */
bool ALG_LQR_SetGain(ALG_LQR_t *lqr, const float *gain_k);

/**
 * @brief 更新期望参考状态向量 x_ref（长度须不少于 state_dim）
 */
void ALG_LQR_SetRef(ALG_LQR_t *lqr, const float *x_ref);

/**
 * @brief 更新当前实际状态向量 x_now（长度须不少于 state_dim）
 */
void ALG_LQR_SetNow(ALG_LQR_t *lqr, const float *x_now);

/**
 * @brief 执行一次 LQR 全状态反馈计算 u = clip(K * (x_ref - x_now), u_min, u_max)
 * @param lqr   已初始化的控制器实例
 * @return true 计算成功，结果保存在 lqr->out[0..control_dim-1]；
 *         false 未初始化或出现 NaN/Inf（此时会将全部输出安全置为限幅后的 0）
 */
bool ALG_LQR_Calculate(ALG_LQR_t *lqr);

#ifdef __cplusplus
}
#endif

#endif /* ALG_LQR_H */
