/**
 * @file user_lib.cpp
 * @brief 通用基础数学、限幅、三维向量代数、均值滤波与矩阵初始化实现（纯 C++20）
 */

#include "user_lib.hpp"

#include <cstdlib>
#include <cstring>

namespace alg {

/**
 * @brief 统一动态内存分配封装（RTOS 环境下走 pvPortMalloc，裸机/主机环境走 std::malloc）
 */
void *userMalloc(size_t size)
{
#ifdef _CMSIS_OS_H
    return pvPortMalloc(size);
#else
    return std::malloc(size);
#endif
}

/**
 * @brief 分配并清零指定字节数的内存块
 */
void *zmalloc(size_t size)
{
    void *ptr = userMalloc(size);
    if (ptr != nullptr)
    {
        std::memset(ptr, 0, size);
    }
    return ptr;
}

/**
 * @brief 牛顿迭代法求单精度平方根（相对精度 0.1%，非正输入安全返回 0）
 */
float sqrt(float x)
{
    if (x <= 0.0f)
    {
        return 0.0f;
    }

    /* 以 x/2 为初值，按 y_{k+1} = y_k - (y_k^2 - x)/(2*y_k) 迭代收敛 */
    float y = x * 0.5f;
    const float max_error = x * 0.001f;
    float delta = 0.0f;

    do
    {
        delta = (y * y) - x;
        y -= delta / (2.0f * y);
    } while (delta > max_error || delta < -max_error);

    return y;
}

/**
 * @brief 对称幅值限幅：将 num 钳位到 [-limit_val, +limit_val]
 */
float absLimit(float num, float limit_val)
{
    if (num > limit_val)
    {
        return limit_val;
    }
    if (num < -limit_val)
    {
        return -limit_val;
    }
    return num;
}

/**
 * @brief 符号函数：value >= 0 返回 +1.0f，否则返回 -1.0f
 */
float sign(float value)
{
    return (value >= 0.0f) ? 1.0f : -1.0f;
}

/**
 * @brief 单精度浮点数死区滤除：落入开区间 (min_value, max_value) 内则置 0
 */
float floatDeadband(float value, float min_value, float max_value)
{
    if (value < max_value && value > min_value)
    {
        return 0.0f;
    }
    return value;
}

/**
 * @brief 16 位有符号整数死区滤除：落入开区间 (min_value, max_value) 内则置 0
 */
int16_t int16Deadband(int16_t value, int16_t min_value, int16_t max_value)
{
    if (value < max_value && value > min_value)
    {
        return 0;
    }
    return value;
}

/**
 * @brief 单精度浮点数闭区间限幅 [min_value, max_value]
 */
float floatConstrain(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

/**
 * @brief 16 位有符号整数闭区间限幅 [min_value, max_value]
 */
int16_t int16Constrain(int16_t value, int16_t min_value, int16_t max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

/**
 * @brief 周期性循环限幅：将 input 按周期 (max_value - min_value) 折叠到 [min_value, max_value]
 */
float loopFloatConstrain(float input, float min_value, float max_value)
{
    if (max_value < min_value)
    {
        return input;
    }

    const float len = max_value - min_value;
    if (len <= 0.0f)
    {
        return min_value;
    }

    if (input > max_value)
    {
        while (input > max_value)
        {
            input -= len;
        }
    }
    else if (input < min_value)
    {
        while (input < min_value)
        {
            input += len;
        }
    }
    return input;
}

/**
 * @brief 将角度（度）循环折叠至标准主值区间 [-180, +180]
 */
float thetaFormat(float ang)
{
    return loopFloatConstrain(ang, -180.0f, 180.0f);
}

/**
 * @brief 正数向最近整数四舍五入（截断整数部分后按小数部分 > 0.5 进位）
 */
int floatRounding(float raw)
{
    int integer = static_cast<int>(raw);
    const float decimal = raw - static_cast<float>(integer);
    if (decimal > 0.5f)
    {
        ++integer;
    }
    return integer;
}

/**
 * @brief 三维向量原地单位化并返回原指针
 */
float *norm3d(float *v)
{
    const float len = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    v[0] /= len;
    v[1] /= len;
    v[2] /= len;
    return v;
}

/**
 * @brief 计算三维向量的欧几里得模长
 */
float normOf3d(const float *v)
{
    return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/**
 * @brief 计算三维向量叉积 res = v1 × v2
 */
void cross3d(const float *v1, const float *v2, float *res)
{
    res[0] = v1[1] * v2[2] - v1[2] * v2[1];
    res[1] = v1[2] * v2[0] - v1[0] * v2[2];
    res[2] = v1[0] * v2[1] - v1[1] * v2[0];
}

/**
 * @brief 计算三维向量点积 v1 · v2
 */
float dot3d(const float *v1, const float *v2)
{
    return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
}

/**
 * @brief 定长滑动窗口算术均值滤波（将新样本移入队尾并返回全窗口均值）
 */
float averageFilter(float new_data, float *buf, uint8_t len)
{
    if (buf == nullptr || len == 0)
    {
        return new_data;
    }

    float sum = 0.0f;
    for (uint8_t i = 0; i < len - 1; ++i)
    {
        buf[i] = buf[i + 1];
        sum += buf[i];
    }
    buf[len - 1] = new_data;
    sum += new_data;
    return sum / static_cast<float>(len);
}

/**
 * @brief 初始化矩阵描述符并为其分配清零后的 row × col 连续数据区
 */
void matInit(Mat *m, uint8_t row, uint8_t col)
{
    m->numCols = col;
    m->numRows = row;
    m->pData = static_cast<float *>(zmalloc(static_cast<size_t>(row) * col * sizeof(float)));
}

} // namespace alg
