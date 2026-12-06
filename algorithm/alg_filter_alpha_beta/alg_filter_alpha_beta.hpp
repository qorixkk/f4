/**
 * @file alg_filter_alpha_beta.hpp
 * @brief 固定周期与变步长标量 Alpha-Beta 滤波器（纯 C++20）
 *
 * 基于常速度模型同时估计位置与速度，并支持任意提前量 delta_t 的位置外推预测：
 *   - 固定周期模式：init / initGain 后周期调用 setNow + calculate；
 *   - 变步长异步模式：每次收到新测量（如视觉帧、测距帧）调用 update(meas, d_t)，
 *     临界阻尼模式下按实际 d_t 自动重算最优 (alpha, beta) 增益。
 */

#pragma once

#include <limits>

namespace alg {

/**
 * @brief 标量 Alpha-Beta 滤波器
 * @note  位置与测量值同单位 U，速度单位 U/s，时间常数 tau 与步长 d_t 单位 s。
 */
class AlphaBetaFilter {
public:
    AlphaBetaFilter() = default;

    /**
     * @brief 以临界阻尼时间常数构造并初始化滤波器
     * @param tau 观测器时间常数（s，> 0）；越小响应越快，越大越平滑
     * @param d_t 固定采样周期（s，> 0）
     */
    AlphaBetaFilter(float tau, float d_t);

    /**
     * @brief 以临界阻尼时间常数配置 Alpha-Beta 滤波器并清空状态
     * @param tau 观测器时间常数（s，> 0）；越小响应越快，越大越平滑
     * @param d_t 固定采样周期（s，> 0）
     * @return 参数合法时返回 true；失败返回 false 且保留原配置与状态
     */
    bool init(float tau, float d_t);

    /**
     * @brief 使用手动增益配置 Alpha-Beta 滤波器并清空状态
     * @param alpha 位置校正增益，范围 (0, 1]
     * @param beta  速度校正增益，范围 [0, 2]
     * @param d_t   固定采样周期（s，> 0）
     * @return 参数合法时返回 true；失败返回 false 且保留原配置与状态
     */
    bool initGain(float alpha, float beta, float d_t);

    /**
     * @brief 清空历史估计，等待首个有效测量直接确定位置（速度置零），保留参数配置
     */
    void reset();

    /**
     * @brief 硬复位到已知位置与速度（标记 initialized = true，下一帧执行常规预测更新）
     */
    void resetState(float position, float velocity);

    /**
     * @brief 固定周期模式：写入本周期测量值
     */
    void setNow(float now);

    /**
     * @brief 固定周期模式：使用配置周期 d_t 执行一次预测与校正
     */
    void calculate();

    /**
     * @brief 变步长模式：按实际采样间隔 d_t 更新状态（不修改固定周期配置）
     * @param measurement 当前测量值
     * @param d_t         距上次被接受测量的时间间隔（s，> 0）
     * @return 已配置且成功更新返回 true；非法输入或溢出返回 false 且保留原估计
     */
    bool update(float measurement, float d_t);

    /**
     * @brief 从最近一次估计时刻向前外推 delta_t 秒的位置
     * @param delta_t 外推时间（s，>= 0）
     * @return 外推位置；未初始化、步长非法或溢出时返回当前 position
     */
    float predictPosition(float delta_t) const;

    /* 只读状态查询 */
    float position() const { return position_; }
    float velocity() const { return velocity_; }
    float now() const { return now_; }
    float tau() const { return tau_; }
    float dt() const { return d_t_; }
    float alpha() const { return alpha_; }
    float beta() const { return beta_; }
    bool isInitialized() const { return initialized_; }

private:
    static void calcGains(float tau, float d_t, float &alpha, float &beta);
    bool updateState(float measurement, float d_t, float alpha, float velocity_gain);

    float tau_ = 0.0f;                                          /**< 观测器时间常数（s）；0 表示手动增益模式 */
    float d_t_ = 0.0f;                                          /**< 固定采样周期（s）；0 表示尚未初始化 */
    float alpha_ = 0.0f;                                        /**< 位置校正增益 ∈ (0, 1] */
    float beta_ = 0.0f;                                         /**< 速度校正增益 ∈ [0, 2] */
    float velocity_gain_ = 0.0f;                                /**< 固定周期预计算的 beta / d_t */

    float now_ = std::numeric_limits<float>::quiet_NaN();       /**< 固定周期模式待处理的最新测量值 */
    float position_ = 0.0f;                                     /**< 位置估计输出 */
    float velocity_ = 0.0f;                                     /**< 速度估计输出 */
    bool initialized_ = false;                                  /**< 首帧状态是否已建立 */
};

} // namespace alg
