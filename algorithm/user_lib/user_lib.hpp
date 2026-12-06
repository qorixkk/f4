/**
 * @file user_lib.hpp
 * @brief 通用基础数学、限幅、向量运算、CMSIS-DSP 矩阵封装及内存分配工具库（纯 C++20）
 */

#pragma once

#include "alg_common.hpp"
#include "main.h"
#include "cmsis_os.h"
#include "stm32f407xx.h"
#include "arm_math.h"

#include <cstddef>
#include <cstdint>

namespace alg {

/** @brief CMSIS-DSP 单精度浮点矩阵类型别名 */
using Mat = arm_matrix_instance_f32;

/* ======================= CMSIS-DSP 快速三角函数与矩阵封装 ======================= */

/** @brief 基于 ARM CMSIS-DSP 查表+插值的快速单精度正弦函数（输入单位：弧度） */
inline float sin(float x) { return arm_sin_f32(x); }

/** @brief 基于 ARM CMSIS-DSP 查表+插值的快速单精度余弦函数（输入单位：弧度） */
inline float cos(float x) { return arm_cos_f32(x); }

/** @brief 矩阵加法：dst = a + b */
inline arm_status matAdd(const Mat *a, const Mat *b, Mat *dst)
{
    return arm_mat_add_f32(a, b, dst);
}

/** @brief 矩阵减法：dst = a - b */
inline arm_status matSubtract(const Mat *a, const Mat *b, Mat *dst)
{
    return arm_mat_sub_f32(a, b, dst);
}

/** @brief 矩阵乘法：dst = a * b */
inline arm_status matMultiply(const Mat *a, const Mat *b, Mat *dst)
{
    return arm_mat_mult_f32(a, b, dst);
}

/** @brief 矩阵转置：dst = src^T */
inline arm_status matTranspose(const Mat *src, Mat *dst)
{
    return arm_mat_trans_f32(src, dst);
}

/** @brief 矩阵求逆：dst = src^(-1) */
inline arm_status matInverse(const Mat *src, Mat *dst)
{
    return arm_mat_inverse_f32(src, dst);
}

/** @brief 使用外部数据缓冲区初始化 CMSIS-DSP 矩阵句柄 */
inline void matInit(Mat *m, uint16_t rows, uint16_t cols, float *data)
{
    arm_mat_init_f32(m, rows, cols, data);
}

/** @brief 初始化矩阵维度并动态分配清零后的浮点数据缓冲区 */
void matInit(Mat *m, uint8_t row, uint8_t col);

/* ======================= 内存分配工具 ======================= */

/** @brief 动态内存分配（启用 FreeRTOS/CMSIS-OS 时调用 pvPortMalloc，否则调用 std::malloc） */
void *userMalloc(size_t size);

/** @brief 分配并清零指定字节数的堆内存 */
void *zmalloc(size_t size);

/* ======================= 限幅与角度归一化模板/内联函数 ======================= */

/** @brief 原地区间限幅：将 val 限制在 [min_val, max_val] 范围内 */
template <typename T>
inline void limit(T &val, T min_val, T max_val)
{
    if (val <= min_val)
    {
        val = min_val;
    }
    else if (val >= max_val)
    {
        val = max_val;
    }
}

/** @brief 将角度（度）按 360° 取模并保留小数部分 */
inline float angleLimit360(float angle)
{
    const int integer_part = static_cast<int>(angle);
    return (angle - static_cast<float>(integer_part)) + static_cast<float>(integer_part % 360);
}

/** @brief 将 [0, 360] 范围内的角度原地映射到 (-180, 180] */
inline void angleLimit360To180(float &val)
{
    if (val > 180.0f)
    {
        val -= 360.0f;
    }
}

/** @brief 返回两数较小值 */
template <typename T>
inline T valMin(T a, T b)
{
    return (a < b) ? a : b;
}

/** @brief 返回两数较大值 */
template <typename T>
inline T valMax(T a, T b)
{
    return (a > b) ? a : b;
}

/* ======================= 基础数学与死区/限幅函数 ======================= */

/** @brief 快速牛顿迭代开方（相对误差约 0.1%，x <= 0 时返回 0） */
float sqrt(float x);

/** @brief 对称绝对值限幅：将 num 限制在 [-limit_val, +limit_val] 区间内 */
float absLimit(float num, float limit_val);

/** @brief 符号函数：value >= 0 返回 1.0f，value < 0 返回 -1.0f */
float sign(float value);

/** @brief 浮点死区处理：若 value 严格位于开区间 (min_value, max_value) 内则置 0，否则原样返回 */
float floatDeadband(float value, float min_value, float max_value);

/** @brief 16 位有符号整数死区处理：若 value 严格位于开区间 (min_value, max_value) 内则置 0，否则原样返回 */
int16_t int16Deadband(int16_t value, int16_t min_value, int16_t max_value);

/** @brief 单精度浮点区间限幅 [min_value, max_value] */
float floatConstrain(float value, float min_value, float max_value);

/** @brief 16 位有符号整数区间限幅 [min_value, max_value] */
int16_t int16Constrain(int16_t value, int16_t min_value, int16_t max_value);

/** @brief 循环区间归一化（周期折叠）：将 input 按周期 (max_value - min_value) 折叠到 [min_value, max_value] */
float loopFloatConstrain(float input, float min_value, float max_value);

/** @brief 角度归一化到 [-180°, 180°] */
float thetaFormat(float ang);

/** @brief 弧度归一化到 [-pi, pi] */
inline float radFormat(float ang)
{
    return loopFloatConstrain(ang, -kPi, kPi);
}

/** @brief 浮点取整（对非负数四舍五入，负数向零截断，线程安全） */
int floatRounding(float raw);

/* ======================= 三维向量代数与滑窗均值滤波 ======================= */

/** @brief 三维向量原地单位化 */
float *norm3d(float *v);

/** @brief 计算三维向量的欧几里得模长（2-范数） */
float normOf3d(const float *v);

/** @brief 三维向量叉乘：res = v1 × v2 */
void cross3d(const float *v1, const float *v2, float *res);

/** @brief 三维向量点乘：v1 · v2 */
float dot3d(const float *v1, const float *v2);

/** @brief 滑动窗口均值滤波 */
float averageFilter(float new_data, float *buf, uint8_t len);

} // namespace alg
