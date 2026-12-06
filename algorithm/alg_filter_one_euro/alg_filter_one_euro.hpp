/**
 * @file alg_filter_one_euro.hpp
 * @brief One Euro 自适应低通滤波器（纯 C++20）
 *
 * 根据信号变化速率动态调整截止频率：
 *   - 信号静止或慢变时使用较低截止频率（min_cutoff_hz），强抑制高频抖动；
 *   - 信号快速变化时提高截止频率（min_cutoff_hz + beta * |dx/dt|），显著降低相位滞后。
 * 采用原作者 2023 年修正版：速度估计使用当前输入与上一拍滤波输出之差。
 * 参考：https://gery.casiez.net/1euro/
 */

#pragma once

namespace alg {

/**
 * @brief 标量 One Euro 自适应低通滤波器
 * @note  init 成功后按固定周期输入有限测量值，每个采样周期计算一次；
 *        首帧 setNow 自动对齐初值，避免从 0 爬坡；周期或参数改变时重新 init。
 */
class OneEuroFilter {
public:
    OneEuroFilter() = default;

    /**
     * @brief 构造并初始化 One Euro 滤波器
     * @param min_cutoff_hz 最低截止频率（Hz），须 > 0
     * @param beta          速度对截止频率的影响系数，须 >= 0（为 0 时退化为固定截止一阶低通）
     * @param d_cutoff_hz   速度估计支路的低通截止频率（Hz），须 > 0，常用 1.0f
     * @param d_t           固定采样周期（s），须 > 0（如 0.001f）
     */
    OneEuroFilter(float min_cutoff_hz, float beta, float d_cutoff_hz, float d_t);

    /**
     * @brief 初始化 One Euro 滤波器并清空历史状态
     * @param min_cutoff_hz 最低截止频率（Hz），须 > 0
     * @param beta          速度对截止频率的影响系数，须 >= 0（为 0 时退化为固定截止一阶低通）
     * @param d_cutoff_hz   速度估计支路的低通截止频率（Hz），须 > 0，常用 1.0f
     * @param d_t           固定采样周期（s），须 > 0（如 0.001f）
     * @return 参数及中间系数均有效时返回 true；失败返回 false 且保留原配置与状态
     */
    bool init(float min_cutoff_hz, float beta, float d_cutoff_hz, float d_t);

    /**
     * @brief 将输入与输出硬复位到给定值，清空速度估计，保留已有配置
     * @param value 目标初值（非法浮点时忽略）
     */
    void reset(float value = 0.0f);

    /**
     * @brief 写入本周期原始输入（忽略 NaN/Inf；未初始化时自动用该值对齐初值）
     */
    void setNow(float now);

    /**
     * @brief 使用当前 now 执行一次 One Euro 滤波计算，结果写入 out_
     */
    void calculate();

    /**
     * @brief 便捷单步更新接口：等价于 setNow + calculate 并返回滤波输出
     */
    float update(float now);

    /* 只读状态查询 */
    float out() const { return out_; }
    float derivativeOut() const { return derivative_out_; }
    float now() const { return now_; }
    float minCutoffHz() const { return min_cutoff_hz_; }
    float beta() const { return beta_; }
    float samplingHz() const { return sampling_hz_; }
    bool isInitialized() const { return initialized_; }

private:
    float min_cutoff_hz_ = 0.0f;    /**< 最低截止频率（Hz，> 0），决定静止时的平滑程度 */
    float beta_ = 0.0f;             /**< 速度灵敏度系数（>= 0），越大高速响应越快（量纲与输入相关） */
    float sampling_hz_ = 0.0f;      /**< 采样频率 1 / d_t（Hz） */
    float derivative_alpha_ = 0.0f; /**< 速度支路一阶低通系数 */

    float now_ = 0.0f;              /**< 当前周期原始输入样本 */
    float derivative_out_ = 0.0f;   /**< 滤波后的信号变化率估计 */
    float out_ = 0.0f;              /**< 最近一次滤波输出 */
    bool initialized_ = false;      /**< 首帧初始化标志 */
};

} // namespace alg
