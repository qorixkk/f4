/**
 * @file alg_filter_polynomial.h
 * @brief 固定周期标量滑动多项式滤波与微分器（纯 C11 移植自 MermaidFAR/H7_BSP）
 *
 * 采用离散正交多项式在滑动窗口末端作等权最小二乘拟合（类似单边 Savitzky-Golay 滤波），
 * 同时输出平滑后的原量及 1~3 阶时间导数：
 *   - 系数在 Init 阶段一次性预计算，热路径仅需乘加，无矩阵求逆；
 *   - 卷积时采用 (x[i] - now) 差分形式，减少大偏置信号下的浮点舍入误差；
 *   - 窗口未填满前原量直通、导数为 0、IsReady() 返回 false。
 */

#ifndef ALG_FILTER_POLYNOMIAL_H
#define ALG_FILTER_POLYNOMIAL_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief 支持的最大滑动窗口长度 */
#define ALG_POLY_MAX_WINDOW_SIZE 33U

/**
 * @brief 0~3 阶等权滑动多项式滤波与微分器实例
 * @note  Init、Reset 与采样须在同一上下文串行调用；窗口末端求值存在固有相位延迟。
 *        角度信号须由调用方预先展开（unwrap）为连续量后再送入。
 */
typedef struct
{
    float coefficient[4][ALG_POLY_MAX_WINDOW_SIZE]; /**< 0~3 阶导数预计算卷积系数 */
    float input_signal[ALG_POLY_MAX_WINDOW_SIZE];   /**< 环形历史样本缓冲 */
    float out[4];                                   /**< 输出数组：out[0]=原量，out[1..3]=1~3阶导数 */
    float now;                                      /**< 当前周期输入样本 */

    uint32_t window_size;                           /**< 窗口样本数（polynomial_order < N <= 33） */
    uint32_t polynomial_order;                      /**< 拟合阶数（0~3） */
    uint32_t signal_flag;                           /**< 环形缓冲写指针 */
    uint32_t sample_count;                          /**< 已积累的有效样本数 */
} ALG_PolyFilter_t;

/**
 * @brief 生成窗口末端的等权最小二乘系数并清空历史
 * @param f                滤波器实例指针
 * @param window_size      滑动窗口样本数，须满足 polynomial_order < window_size <= 33
 * @param d_t              固定采样周期（s，> 0）
 * @param polynomial_order 多项式拟合阶数，范围 0~3（常用 2 阶求位置/速度/加速度）
 * @return 参数及所有导数系数均可由单精度浮点表示时返回 true；失败返回 false 且保留原状态
 */
bool ALG_PolyFilter_Init(ALG_PolyFilter_t *f, uint32_t window_size, float d_t,
                         uint32_t polynomial_order);

/**
 * @brief 清空窗口计数，将原量输出对齐到 value、导数清零（不伪造历史样本）
 */
void ALG_PolyFilter_Reset(ALG_PolyFilter_t *f, float value);

/**
 * @brief 写入本周期新采样值（忽略 NaN/Inf）
 */
void ALG_PolyFilter_SetNow(ALG_PolyFilter_t *f, float now);

/**
 * @brief 推入当前 now 并更新平滑值及 1~3 阶导数
 */
void ALG_PolyFilter_Calculate(ALG_PolyFilter_t *f);

/**
 * @brief 便捷单步更新接口：等价于 SetNow + Calculate 并返回平滑原量 out[0]
 */
float ALG_PolyFilter_Update(ALG_PolyFilter_t *f, float now);

/**
 * @brief 判断滑动窗口是否已填满（填满后导数输出有效）
 */
static inline bool ALG_PolyFilter_IsReady(const ALG_PolyFilter_t *f)
{
    return (f != NULL && f->window_size != 0U && f->sample_count == f->window_size);
}

#ifdef __cplusplus
}
#endif

#endif /* ALG_FILTER_POLYNOMIAL_H */
