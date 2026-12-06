/**
 * @file alg_slope.hpp
 * @brief 斜坡速度/位置规划器（纯 C++20）
 *
 * 支持非对称加/减速率（increase_value / decrease_value）与两种规划优先模式：
 *   - FirstMode::Real（真实值优先）：当真实值夹在规划值与目标值之间时，从真实值起跳，
 *     避免机械受阻或外力助推后规划值与真实值脱节产生滞后；
 *   - FirstMode::Target（目标值优先）：严格按上一拍规划值线性过渡（硬规划）。
 */

#pragma once

#include <cstdint>

namespace alg {

class Slope {
public:
    /** @brief 斜坡规划优先模式 */
    enum class FirstMode : uint8_t {
        Real = 0, /**< 真实值优先：若真实值位于规划值与目标值之间，则以真实值为起点 */
        Target,   /**< 目标值优先：始终从上一拍规划值向目标值硬规划 */
    };

    Slope() = default;

    /**
     * @brief 构造并初始化斜坡规划器（非法或负步长自动钳位为 0）
     * @param increase_value 绝对值增大方向每周期步长（>= 0）
     * @param decrease_value 绝对值减小方向每周期步长（>= 0）
     * @param first_mode     规划优先模式
     */
    Slope(float increase_value, float decrease_value, FirstMode first_mode = FirstMode::Real);

    /** @brief 重新初始化步长与模式并清空内部状态 */
    void init(float increase_value, float decrease_value, FirstMode first_mode = FirstMode::Real);

    /** @brief 将规划值、输出和目标同步复位到指定值，保留步长与模式配置 */
    void reset(float value = 0.0f);

    /** @brief 设置目标值（忽略 NaN/Inf） */
    void setTarget(float target);

    /** @brief 更新外部反馈的真实值（忽略 NaN/Inf） */
    void setNowReal(float now_real);

    /** @brief 运行时更新增大/减小步长（非法或负值钳位为 0） */
    void setStep(float increase_value, float decrease_value);

    /** @brief 执行单周期斜坡推进 */
    void calculate();

    /** @brief 便捷单步更新接口：写入 target 与 now_real、执行计算并返回当前输出 */
    float update(float target, float now_real);

    /* 只读状态查询 */
    float out() const { return out_; }
    float target() const { return target_; }
    float nowPlanning() const { return now_planning_; }
    float nowReal() const { return now_real_; }
    FirstMode firstMode() const { return first_mode_; }

private:
    static float sanitizeStep(float step);

    float out_ = 0.0f;                      /**< 当前规划输出 */
    FirstMode first_mode_ = FirstMode::Real;/**< 规划优先模式 */
    float now_planning_ = 0.0f;             /**< 内部当前规划值 */
    float now_real_ = 0.0f;                 /**< 外部反馈的当前真实值 */
    float increase_value_ = 0.0f;           /**< 绝对值增大方向每周期最大步长（>= 0） */
    float decrease_value_ = 0.0f;           /**< 绝对值减小方向每周期最大步长（>= 0） */
    float target_ = 0.0f;                   /**< 目标值 */
};

} // namespace alg
