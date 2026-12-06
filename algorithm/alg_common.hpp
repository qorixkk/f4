/**
 * @file alg_common.hpp
 * @brief 算法库公共基础头文件（纯 C++20，零硬件/RTOS 依赖）
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace alg {

inline constexpr float kPi = 3.14159265358979323846f;

/** @brief 判断单精度浮点数是否非法（NaN 或 ±Inf） */
inline bool isInvalidFloat(float x)
{
    return !std::isfinite(x);
}

/** @brief 将单精度浮点数限幅到闭区间 [min_val, max_val] */
inline float constrain(float x, float min_val, float max_val)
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

/** @brief 单精度浮点数绝对值 */
inline float abs(float x)
{
    return (x > 0.0f) ? x : -x;
}

/** @brief 检查浮点数组中的所有元素是否均为有限数 */
inline bool vecIsFinite(const float *vec, int len)
{
    if (len > 0 && vec == nullptr)
    {
        return false;
    }
    for (int i = 0; i < len; ++i)
    {
        if (!std::isfinite(vec[i]))
        {
            return false;
        }
    }
    return true;
}

} // namespace alg
