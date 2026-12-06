/**
 * @file alg_filter_iir.hpp
 * @brief 一阶低通 / 二阶陷波 / 二阶低通 IIR 滤波器（纯 C++20）
 *
 * 提供三类嵌入式控制常用 IIR 滤波器：
 *   1. IirFirstOrder（一阶 IIR 低通，匹配极点法）：计算量极小，适用于微分速率滤波、编码器/电流信号平滑；
 *   2. IirNotch（二阶 IIR 陷波，Biquad 直接 I 型）：针对特定频点窄带抑制，适用于结构共振与电源/电机谐波消除；
 *   3. IirLpf2（二阶 IIR 低通，Biquad 直接 I 型）：-40 dB/dec 滚降，支持通过品质因数 Q 切换巴特沃斯/临界阻尼等响应。
 */

#pragma once

#include "alg_common.hpp"

namespace alg {

/**
 * @brief 一阶 IIR 低通滤波器（匹配极点法）
 *
 * 差分方程：y[k] = y[k-1] + alpha * (x[k] - y[k-1])
 * 其中 alpha = 1 - exp(-2 * pi * cutoff_hz / sample_hz) ∈ [0, 1]。
 */
class IirFirstOrder {
public:
    IirFirstOrder() = default;

    /**
     * @brief 构造并初始化一阶 IIR 低通滤波器系数
     * @param cutoff_hz 截止频率（Hz）；<= 0 或非法时退化为直通（alpha = 1），高于奈奎斯特频率时限幅至 sample_hz/2
     * @param sample_hz 采样频率（Hz），须大于 0
     */
    IirFirstOrder(float cutoff_hz, float sample_hz);

    /** @brief 重新初始化系数并清空状态，等待首帧对齐 */
    void init(float cutoff_hz, float sample_hz);

    /** @brief 用指定初值复位滤波器并标记为已初始化 */
    void reset(float value = 0.0f);

    /** @brief 写入本周期新输入样本（忽略 NaN/Inf；未初始化时自动用该值对齐初值） */
    void setNow(float now);

    /** @brief 使用当前 now 执行一次一阶低通递推计算 */
    void calculate();

    /** @brief 便捷单步更新接口：等价于 setNow + calculate 并返回滤波输出 */
    float update(float now);

    float out() const { return out_; }
    float now() const { return now_; }
    float alpha() const { return alpha_; }
    bool initialized() const { return initialized_; }

private:
    float alpha_ = 1.0f;      /**< 离散滤波系数，为 1.0f 时表示直通不滤波 */
    float now_ = 0.0f;        /**< 当前周期送入的原始输入样本 x[k] */
    float out_ = 0.0f;        /**< 最近一次计算得到的滤波输出 y[k] */
    bool initialized_ = false; /**< 首帧初始化标志 */
};

/**
 * @brief 二阶 IIR 陷波滤波器（归一化 Biquad 直接 I 型）
 *
 * 差分方程：y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2] - a1*y[k-1] - a2*y[k-2]
 * 系数均已除以 a0 完成归一化。
 */
class IirNotch {
public:
    IirNotch() = default;

    /**
     * @brief 构造并初始化二阶 IIR 陷波滤波器系数
     * @param center_hz      陷波中心频率（Hz），须满足 0 < center_hz < sample_hz / 2
     * @param sample_hz      采样频率（Hz），须大于 0
     * @param quality_factor 品质因数 Q（> 0），带宽近似为 center_hz / Q
     * @note  任一参数不满足约束时自动退化为全通直通滤波器（b0 = 1，其余系数为 0）。
     */
    IirNotch(float center_hz, float sample_hz, float quality_factor);

    /** @brief 初始化二阶陷波滤波器系数并清空历史状态 */
    void init(float center_hz, float sample_hz, float quality_factor);

    /** @brief 用指定初值填满所有输入/输出历史，并标记为已初始化 */
    void reset(float value = 0.0f);

    /** @brief 写入本周期新输入样本（忽略 NaN/Inf；未初始化时自动调用 reset 对齐初值） */
    void setNow(float now);

    /** @brief 执行一次二阶陷波 Biquad 递推计算（输出异常时自动复位至当前输入） */
    void calculate();

    /** @brief 便捷单步更新接口：等价于 setNow + calculate 并返回滤波输出 */
    float update(float now);

    float out() const { return out_; }
    float now() const { return now_; }
    bool initialized() const { return initialized_; }

private:
    float b0_ = 1.0f;
    float b1_ = 0.0f;
    float b2_ = 0.0f;
    float a1_ = 0.0f;
    float a2_ = 0.0f;

    float now_ = 0.0f;
    float input_1_ = 0.0f;
    float input_2_ = 0.0f;
    float output_1_ = 0.0f;
    float output_2_ = 0.0f;
    float out_ = 0.0f;
    bool initialized_ = false;
};

/**
 * @brief 二阶 IIR 低通滤波器（归一化 Biquad 直接 I 型）
 *
 * 差分方程：y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2] - a1*y[k-1] - a2*y[k-2]
 * 低频分子采用 2*sin^2(omega/2) 形式提升单精度浮点数值稳定性。
 */
class IirLpf2 {
public:
    IirLpf2() = default;

    /**
     * @brief 构造并初始化二阶 IIR 低通滤波器系数
     * @param cutoff_hz      截止频率（Hz），须满足 0 < cutoff_hz < sample_hz / 2
     * @param sample_hz      采样频率（Hz），须大于 0
     * @param quality_factor 品质因数 Q（> 0）：0.7071f 为巴特沃斯，0.5f 为临界阻尼
     * @note  任一参数不满足约束时自动退化为全通直通滤波器（b0 = 1，其余系数为 0）。
     */
    IirLpf2(float cutoff_hz, float sample_hz, float quality_factor);

    /** @brief 初始化二阶低通滤波器系数并清空历史状态 */
    void init(float cutoff_hz, float sample_hz, float quality_factor);

    /** @brief 用指定初值填满所有输入/输出历史，并标记为已初始化 */
    void reset(float value = 0.0f);

    /** @brief 写入本周期新输入样本（忽略 NaN/Inf；未初始化时自动调用 reset 对齐初值） */
    void setNow(float now);

    /** @brief 执行一次二阶低通 Biquad 递推计算（输出异常时自动复位至当前输入） */
    void calculate();

    /** @brief 便捷单步更新接口：等价于 setNow + calculate 并返回滤波输出 */
    float update(float now);

    float out() const { return out_; }
    float now() const { return now_; }
    bool initialized() const { return initialized_; }

private:
    float b0_ = 1.0f;
    float b1_ = 0.0f;
    float b2_ = 0.0f;
    float a1_ = 0.0f;
    float a2_ = 0.0f;

    float now_ = 0.0f;
    float input_1_ = 0.0f;
    float input_2_ = 0.0f;
    float output_1_ = 0.0f;
    float output_2_ = 0.0f;
    float out_ = 0.0f;
    bool initialized_ = false;
};

} // namespace alg
