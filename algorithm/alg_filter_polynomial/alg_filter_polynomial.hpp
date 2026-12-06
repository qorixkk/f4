/**
 * @file alg_filter_polynomial.hpp
 * @brief 固定周期标量滑动多项式滤波与微分器（纯 C++20）
 *
 * 采用离散正交多项式在滑动窗口末端作等权最小二乘拟合（类似单边 Savitzky-Golay 滤波），
 * 同时输出平滑后的原量及 1~3 阶时间导数：
 *   - 系数在 init 阶段一次性预计算，热路径仅需乘加，无矩阵求逆；
 *   - 卷积时采用 (x[i] - now) 差分形式，减少大偏置信号下的浮点舍入误差；
 *   - 窗口未填满前原量直通、导数为 0、isReady() 返回 false。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace alg {

/**
 * @brief 0~3 阶等权滑动多项式滤波与微分器
 * @note  init、reset 与采样须在同一上下文串行调用；窗口末端求值存在固有相位延迟。
 *        角度信号须由调用方预先展开（unwrap）为连续量后再送入。
 */
class PolynomialFilter {
public:
    /** @brief 支持的最大滑动窗口长度 */
    static constexpr std::size_t kMaxWindowSize = 33U;
    /** @brief 支持的最大拟合多项式阶数 */
    static constexpr std::size_t kMaxOrder = 3U;
    /** @brief 输出导数阶数数量（0~3 阶共 4 项） */
    static constexpr std::size_t kOrderCount = kMaxOrder + 1U;

    PolynomialFilter() = default;

    /**
     * @brief 构造并初始化多项式滤波器
     * @param window_size      滑动窗口样本数，须满足 polynomial_order < window_size <= 33
     * @param d_t              固定采样周期（s，> 0）
     * @param polynomial_order 多项式拟合阶数，范围 0~3（常用 2 阶求位置/速度/加速度）
     */
    PolynomialFilter(uint32_t window_size, float d_t, uint32_t polynomial_order);

    /**
     * @brief 生成窗口末端的等权最小二乘系数并清空历史
     * @param window_size      滑动窗口样本数，须满足 polynomial_order < window_size <= 33
     * @param d_t              固定采样周期（s，> 0）
     * @param polynomial_order 多项式拟合阶数，范围 0~3（常用 2 阶求位置/速度/加速度）
     * @return 参数及所有导数系数均可由单精度浮点表示时返回 true；失败返回 false 且保留原状态
     */
    bool init(uint32_t window_size, float d_t, uint32_t polynomial_order);

    /**
     * @brief 清空窗口计数，将原量输出对齐到 value、导数清零（不伪造历史样本）
     */
    void reset(float value = 0.0f);

    /**
     * @brief 写入本周期新采样值（忽略 NaN/Inf）
     */
    void setNow(float now);

    /**
     * @brief 推入当前 now 并更新平滑值及 1~3 阶导数
     */
    void calculate();

    /**
     * @brief 便捷单步更新接口：等价于 setNow + calculate 并返回平滑原量 out(0)
     */
    float update(float now);

    /* 只读状态查询 */
    bool isReady() const { return window_size_ != 0U && sample_count_ == window_size_; }
    float out(std::size_t derivative_order = 0U) const
    {
        return (derivative_order < kOrderCount) ? out_[derivative_order] : 0.0f;
    }
    const std::array<float, kOrderCount> &outputs() const { return out_; }
    float now() const { return now_; }
    uint32_t windowSize() const { return window_size_; }
    uint32_t polynomialOrder() const { return polynomial_order_; }
    uint32_t sampleCount() const { return sample_count_; }

private:
    std::array<std::array<float, kMaxWindowSize>, kOrderCount> coefficient_{}; /**< 0~3 阶导数预计算卷积系数 */
    std::array<float, kMaxWindowSize> input_signal_{};                         /**< 环形历史样本缓冲 */
    std::array<float, kOrderCount> out_{};                                     /**< 输出数组：out_[0]=原量，out_[1..3]=1~3阶导数 */
    float now_ = 0.0f;                                                         /**< 当前周期输入样本 */

    uint32_t window_size_ = 0U;                                                /**< 窗口样本数（polynomial_order < N <= 33） */
    uint32_t polynomial_order_ = 0U;                                           /**< 拟合阶数（0~3） */
    uint32_t signal_flag_ = 0U;                                                /**< 环形缓冲写指针 */
    uint32_t sample_count_ = 0U;                                               /**< 已积累的有效样本数 */
};

} // namespace alg
