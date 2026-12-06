/**
 * @file user_lib.cpp
 * @brief 通用基础数学、限幅、三维向量代数、均值滤波与矩阵初始化实现（纯 C++20）
 */

#include "user_lib.hpp"

#include <cstdlib>
#include <cstring>

namespace alg {

void *userMalloc(size_t size)
{
#ifdef _CMSIS_OS_H
    return pvPortMalloc(size);
#else
    return std::malloc(size);
#endif
}

void *zmalloc(size_t size)
{
    void *ptr = userMalloc(size);
    if (ptr != nullptr)
    {
        std::memset(ptr, 0, size);
    }
    return ptr;
}

float sqrt(float x)
{
    if (x <= 0.0f)
    {
        return 0.0f;
    }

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

float sign(float value)
{
    return (value >= 0.0f) ? 1.0f : -1.0f;
}

float floatDeadband(float value, float min_value, float max_value)
{
    if (value < max_value && value > min_value)
    {
        return 0.0f;
    }
    return value;
}

int16_t int16Deadband(int16_t value, int16_t min_value, int16_t max_value)
{
    if (value < max_value && value > min_value)
    {
        return 0;
    }
    return value;
}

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

float thetaFormat(float ang)
{
    return loopFloatConstrain(ang, -180.0f, 180.0f);
}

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

float *norm3d(float *v)
{
    const float len = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    v[0] /= len;
    v[1] /= len;
    v[2] /= len;
    return v;
}

float normOf3d(const float *v)
{
    return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

void cross3d(const float *v1, const float *v2, float *res)
{
    res[0] = v1[1] * v2[2] - v1[2] * v2[1];
    res[1] = v1[2] * v2[0] - v1[0] * v2[2];
    res[2] = v1[0] * v2[1] - v1[1] * v2[0];
}

float dot3d(const float *v1, const float *v2)
{
    return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
}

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

void matInit(Mat *m, uint8_t row, uint8_t col)
{
    m->numCols = col;
    m->numRows = row;
    m->pData = static_cast<float *>(zmalloc(static_cast<size_t>(row) * col * sizeof(float)));
}

} // namespace alg
