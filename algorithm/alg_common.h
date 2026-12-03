/**
 * @file alg_common.h
 * @brief 算法库公共基础头文件（纯 C11 适配版，移植自 MermaidFAR/H7_BSP，适用于 STM32F4）
 *
 * 汇总各控制/滤波/辨识模块共用的标准库头文件、数学常量与轻量级内联安全工具函数，
 * 保证算法层零硬件依赖、零 RTOS 依赖，可直接用于裸机、FreeRTOS 或主机单元测试。
 */

#ifndef ALG_COMMON_H
#define ALG_COMMON_H

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief 单精度圆周率常量 π（若外部工程未预定义则采用此默认值） */
#ifndef ALG_PI
#define ALG_PI 3.14159265358979323846f
#endif

/**
 * @brief 判断单精度浮点数是否非法（NaN 或 ±Inf）
 * @param x 待检测的浮点值
 * @return true 表示非法（非有限数）；false 表示合法有限数
 * @note 各算法模块入口与中间状态更新前调用，防止异常传感器数据或除零污染内部状态。
 */
static inline bool alg_is_invalid_float(float x)
{
    return !isfinite(x);
}

/**
 * @brief 将单精度浮点数限幅到闭区间 [min_val, max_val]
 * @param x       待限幅的输入值
 * @param min_val 下限（调用方需保证 min_val <= max_val）
 * @param max_val 上限
 * @return 限幅后的结果；若 x 为 NaN，两次比较均为假，将原样返回 x
 */
static inline float alg_constrain_f32(float x, float min_val, float max_val)
{
    if (x < min_val)
    {
        return min_val;
    }
    if (x > max_val)
    {
        return max_val;
    }
    return x;
}

/**
 * @brief 计算单精度浮点数的绝对值
 * @param x 输入值
 * @return |x|（避免部分工具链下直接引入额外函数调用开销）
 */
static inline float alg_abs_f32(float x)
{
    return (x > 0.0f) ? x : -x;
}

/**
 * @brief 检查浮点数组中的所有元素是否均为有限数（非 NaN、非 ±Inf）
 * @param vec 指向待检测浮点数组的指针（len > 0 时不可为 NULL）
 * @param len 元素个数
 * @return 全部元素均有限时返回 true；任一元素非法时立即返回 false
 */
static inline bool alg_vec_is_finite(const float *vec, int len)
{
    for (int i = 0; i < len; ++i)
    {
        if (!isfinite(vec[i]))
        {
            return false;
        }
    }
    return true;
}

#ifdef __cplusplus
}
#endif

#endif /* ALG_COMMON_H */
