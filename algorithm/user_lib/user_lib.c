/**
 ******************************************************************************
 * @file    user_lib.c
 * @author  Wang Hongxi
 * @author  modified by neozng
 * @version 0.2 beta
 * @date    2021/2/18
 * @brief   通用基础数学、限幅、三维向量代数、均值滤波与矩阵初始化函数实现
 ******************************************************************************
 * @attention
 *  本文件为工程内各控制、传感器及姿态解算模块提供轻量级常用数学与工具函数。
 ******************************************************************************
 */
#include "stdlib.h"
#include "memory.h"
#include "user_lib.h"
#include "math.h"
#include "main.h"

#ifdef _CMSIS_OS_H
#define user_malloc pvPortMalloc
#else
#define user_malloc malloc
#endif

/**
 * @brief  分配并清零指定大小的堆内存（类似 calloc）
 * @param  size 分配字节数
 * @return void* 已清零内存指针（注意：未检查 malloc 返回 NULL）
 */
void *zmalloc(size_t size)
{
    void *ptr = malloc(size);
    memset(ptr, 0, size);
    return ptr;
}

/**
 * @brief  牛顿-拉夫森迭代法快速开方
 * @param  x 待开方数（x <= 0 时直接返回 0）
 * @return float 满足 |y^2 - x| <= 0.001 * x 的平方根近似值
 */
float Sqrt(float x)
{
    float y;
    float delta;
    float maxError;

    if (x <= 0)
    {
        return 0;
    }

    // 初始猜测值设为 x / 2
    y = x / 2;

    // 收敛容差：允许 0.1% 的平方误差
    maxError = x * 0.001f;

    do
    {
        delta = (y * y) - x;
        y -= delta / (2 * y); // 牛顿迭代步：y_{k+1} = y_k - (y_k^2 - x) / (2*y_k)
    } while (delta > maxError || delta < -maxError);

    return y;
}

/**
 * @brief  对称绝对值限幅，将 num 限制在 [-Limit, +Limit]
 */
float abs_limit(float num, float Limit)
{
    if (num > Limit)
    {
        num = Limit;
    }
    else if (num < -Limit)
    {
        num = -Limit;
    }
    return num;
}

/**
 * @brief  符号判断函数：非负返回 +1.0f，负值返回 -1.0f
 */
float sign(float value)
{
    if (value >= 0.0f)
    {
        return 1.0f;
    }
    else
    {
        return -1.0f;
    }
}

/**
 * @brief  浮点死区处理：开区间 (minValue, maxValue) 内输出归零
 * @note   死区外保持原值不变（非连续死区，边界处存在阶跃）
 */
float float_deadband(float Value, float minValue, float maxValue)
{
    if (Value < maxValue && Value > minValue)
    {
        Value = 0.0f;
    }
    return Value;
}

/**
 * @brief  单精度浮点区间限幅 [minValue, maxValue]
 */
float float_constrain(float Value, float minValue, float maxValue)
{
    if (Value < minValue)
        return minValue;
    else if (Value > maxValue)
        return maxValue;
    else
        return Value;
}

/**
 * @brief  16 位有符号整数区间限幅 [minValue, maxValue]
 */
int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue)
{
    if (Value < minValue)
        return minValue;
    else if (Value > maxValue)
        return maxValue;
    else
        return Value;
}

/**
 * @brief  周期循环限幅：将超出 [minValue, maxValue] 的值按区间宽度 len 循环折叠回区间内
 * @note   若 maxValue < minValue 则直接原样返回 Input
 */
float loop_float_constrain(float Input, float minValue, float maxValue)
{
    if (maxValue < minValue)
    {
        return Input;
    }

    if (Input > maxValue)
    {
        float len = maxValue - minValue;
        while (Input > maxValue)
        {
            Input -= len;
        }
    }
    else if (Input < minValue)
    {
        float len = maxValue - minValue;
        while (Input < minValue)
        {
            Input += len;
        }
    }
    return Input;
}

// 弧度格式化为 -PI ~ PI 见头文件宏 rad_format(Ang)

/**
 * @brief  角度归一化至 [-180°, 180°]
 */
float theta_format(float Ang)
{
    return loop_float_constrain(Ang, -180.0f, 180.0f);
}

/**
 * @brief  浮点四舍五入取整（仅对非负数四舍五入，负数按向零截断）
 * @note   使用 static 局部变量保存中间值，非线程安全
 */
int float_rounding(float raw)
{
    static int integer;
    static float decimal;
    integer = (int)raw;
    decimal = raw - integer;
    if (decimal > 0.5f)
        integer++;
    return integer;
}

/**
 * @brief  三维向量原地归一化（调用前须保证非零向量，防止除以 0）
 */
float *Norm3d(float *v)
{
    float len = Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    v[0] /= len;
    v[1] /= len;
    v[2] /= len;
    return v;
}

/**
 * @brief  计算三维向量的欧几里得模长
 */
float NormOf3d(float *v)
{
    return Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/**
 * @brief  三维向量叉乘：res = v1 × v2（右手定则）
 */
void Cross3d(float *v1, float *v2, float *res)
{
    res[0] = v1[1] * v2[2] - v1[2] * v2[1];
    res[1] = v1[2] * v2[0] - v1[0] * v2[2];
    res[2] = v1[0] * v2[1] - v1[1] * v2[0];
}

/**
 * @brief  三维向量点乘：v1 · v2
 */
float Dot3d(float *v1, float *v2)
{
    return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
}

/**
 * @brief  滑动窗口均值滤波
 * @note   每次调用将 buf[1..len-1] 整体左移一位（丢弃 buf[0] 最旧数据），
 *         把 new_data 放入 buf[len-1] 并返回整个窗口的算术平均值。
 */
float AverageFilter(float new_data, float *buf, uint8_t len)
{
    float sum = 0;
    for (uint8_t i = 0; i < len - 1; i++)
    {
        buf[i] = buf[i + 1];
        sum += buf[i];
    }
    buf[len - 1] = new_data;
    sum += new_data;
    return sum / len;
}

/**
 * @brief  初始化 CMSIS-DSP 矩阵维度并通过 zmalloc 分配清零后的矩阵数据区
 */
void MatInit(mat *m, uint8_t row, uint8_t col)
{
    m->numCols = col;
    m->numRows = row;
    m->pData = (float *)zmalloc(row * col * sizeof(float));
}
