/**
 * @file alg_lqr.hpp
 * @brief 定长全状态反馈 LQR 控制器: u = K * (x_ref - x_now)（纯 C++20）
 *
 * 适用于离线求解黎卡提方程得到反馈增益矩阵 K 后的嵌入式在线控制，支持多输入多输出（MIMO）、
 * 在线增益调度（如轮腿机器人随腿长插值更新 K）、逐通道不对称输出限幅及 NaN/Inf 安全回零保护。
 *
 * 符号约定：
 *   u = clip(K * (x_ref - x_now), u_min, u_max)
 *   与 MATLAB/Python `lqr(A, B, Q, R)` 求得的经典反馈律 u = -K*(x - x_ref) 完全等价，
 *   只要模型状态与输入正方向一致，可直接填入 K 矩阵，无需取反。
 */

#pragma once

#include <array>
#include <cstddef>

namespace alg {

/**
 * @brief 定长全状态反馈 LQR 控制器
 */
class Lqr {
public:
#ifdef ALG_LQR_MAX_STATE_DIM
    static constexpr int kMaxStateDim = ALG_LQR_MAX_STATE_DIM;
#else
    static constexpr int kMaxStateDim = 8; /**< 支持的最大状态维度 */
#endif

#ifdef ALG_LQR_MAX_CTRL_DIM
    static constexpr int kMaxCtrlDim = ALG_LQR_MAX_CTRL_DIM;
#else
    static constexpr int kMaxCtrlDim = 4; /**< 支持的最大控制输入维度 */
#endif

    Lqr() = default;

    /**
     * @brief 构造并初始化 LQR 控制器
     */
    Lqr(int state_dim, int control_dim,
        const float *gain_k, const float *u_min, const float *u_max);

    /**
     * @brief 初始化 LQR 控制器实例、增益矩阵与输出上下限
     * @param state_dim   状态维度 n（1 ~ kMaxStateDim）
     * @param control_dim 控制维度 m（1 ~ kMaxCtrlDim）
     * @param gain_k      行优先增益矩阵 K，长度 control_dim * state_dim，元素须全有限
     * @param u_min       各通道输出下限数组，长度 control_dim
     * @param u_max       各通道输出上限数组，长度 control_dim，须满足 u_min[i] <= u_max[i]
     * @return true 初始化成功；false 参数非法或含 NaN/Inf
     */
    bool init(int state_dim, int control_dim,
              const float *gain_k, const float *u_min, const float *u_max);

    /**
     * @brief 运行时在线更新增益矩阵 K（用于增益调度）
     * @param gain_k 新的行优先增益矩阵，长度 control_dim * state_dim，须全有限
     * @return true 更新成功；false 未初始化、指针为空或含 NaN/Inf（保留旧矩阵）
     */
    bool setGain(const float *gain_k);

    /**
     * @brief 更新期望参考状态向量 x_ref（长度须不少于 stateDim()）
     */
    void setRef(const float *x_ref);

    /**
     * @brief 更新当前实际状态向量 x_now（长度须不少于 stateDim()）
     */
    void setNow(const float *x_now);

    /**
     * @brief 执行一次 LQR 全状态反馈计算 u = clip(K * (x_ref - x_now), u_min, u_max)
     * @return true 计算成功，结果保存在 out()[0..controlDim()-1]；
     *         false 未初始化或出现 NaN/Inf（此时会将全部输出安全置为限幅后的 0）
     */
    bool calculate();

    /* 只读状态查询 */
    int stateDim() const { return state_dim_; }
    int controlDim() const { return control_dim_; }
    bool isInitialized() const { return initialized_; }
    const float *out() const { return out_.data(); }
    float out(int idx) const
    {
        return (idx >= 0 && idx < control_dim_) ? out_[static_cast<size_t>(idx)] : 0.0f;
    }
    const std::array<float, kMaxCtrlDim> &outArray() const { return out_; }
    const std::array<float, kMaxStateDim> &xRef() const { return x_ref_; }
    const std::array<float, kMaxStateDim> &xNow() const { return x_now_; }

private:
    void setZeroOut();

    int state_dim_ = 0;    /**< 实际状态向量维度 n */
    int control_dim_ = 0;  /**< 实际控制输出维度 m */
    bool initialized_ = false; /**< 初始化成功标志 */

    std::array<float, kMaxCtrlDim * kMaxStateDim> k_{}; /**< 状态反馈增益矩阵 K（行优先） */
    std::array<float, kMaxStateDim> x_ref_{};           /**< 期望参考状态向量 x_ref */
    std::array<float, kMaxStateDim> x_now_{};           /**< 当前实测/估计状态向量 x_now */
    std::array<float, kMaxCtrlDim> u_min_{};            /**< 各控制通道输出下限 */
    std::array<float, kMaxCtrlDim> u_max_{};            /**< 各控制通道输出上限 */
    std::array<float, kMaxCtrlDim> out_{};              /**< 最近一次计算得到的限幅控制输出 u */
};

} // namespace alg
