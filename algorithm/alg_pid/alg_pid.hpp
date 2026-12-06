/**
 * @file alg_pid.hpp
 * @brief 带一阶 IIR 微分滤波的增强版 PID 控制器
 */

#pragma once

#include "alg_common.hpp"
#include "alg_filter_iir.hpp"

#include <cstdint>

namespace alg {

/**
 * @brief 带一阶 IIR 微分滤波的增强版 PID 控制器
 *
 * 支持功能：
 *   - 连续死区处理
 *   - 变速积分 + 积分分离 + 积分限幅
 *   - 微分先行（测量值反向差分）+ 一阶 IIR 速率低通滤波
 *   - 目标增量前馈
 *   - NaN/Inf 安全防护与原子状态提交
 */
class Pid {
public:
    /** @brief 微分项差分来源 */
    enum class DFirst : uint8_t {
        Disable = 0, /**< 常规微分：本次误差减上次误差（均已做死区处理） */
        Enable = 1,  /**< 微分先行：上次测量值减本次测量值，消除目标跳变微分冲击 */
    };

    /** @brief PID 配置参数 */
    struct Config {
        float k_p = 0.0f;                  /**< 比例增益 */
        float k_i = 0.0f;                  /**< 积分增益（设为 0 后下次有效计算清空积分） */
        float k_d = 0.0f;                  /**< 微分增益 */
        float k_f = 0.0f;                  /**< 前馈增益（乘以目标单周期增量） */
        float i_out_max = 0.0f;            /**< 积分输出幅值上限（0 表示关闭限幅） */
        float out_max = 0.0f;              /**< 总输出幅值上限（0 表示关闭限幅） */
        float d_t = 0.001f;                /**< 固定控制周期（秒，必须 > 0） */
        float dead_zone = 0.0f;            /**< 非负误差死区半宽 */
        float i_variable_speed_a = 0.0f;   /**< 变速积分内阈值 A（A、B 同为 0 关闭变速） */
        float i_variable_speed_b = 0.0f;   /**< 变速积分外阈值 B（启用时 0 <= A < B） */
        float i_separate_threshold = 0.0f; /**< 积分分离阈值（0 表示关闭） */
        DFirst d_first = DFirst::Disable;  /**< 微分模式 */
        float d_filter_cutoff = 0.0f;      /**< 微分一阶低通截止频率（Hz，<= 0 关闭滤波） */
    };

    Pid() = default;
    explicit Pid(const Config &cfg) { init(cfg); }

    /** @brief 初始化或在线更新参数（保留积分与历史状态） */
    void init(const Config &cfg);

    /** @brief 清空内部历史状态（不改变配置参数） */
    void reset();

    /**
     * @brief 执行一次定周期 PID 计算
     * @param target 期望目标值
     * @param now    当前实际测量值
     * @return       限幅后的控制输出；若输入或计算出现异常，返回上一拍有效输出
     */
    float calculate(float target, float now);

    float out() const { return out_; }
    float target() const { return target_; }
    float now() const { return now_; }
    float integralError() const { return integral_error_; }
    float kp() const { return k_p_; }
    float ki() const { return k_i_; }
    float kd() const { return k_d_; }
    float kf() const { return k_f_; }
    float outMax() const { return out_max_; }
    float dt() const { return d_t_; }

private:
    /* 当前生效的配置参数 */
    float k_p_ = 0.0f;
    float k_i_ = 0.0f;
    float k_d_ = 0.0f;
    float k_f_ = 0.0f;
    float i_out_max_ = 0.0f;
    float out_max_ = 0.0f;
    float d_t_ = 0.0f;
    float dead_zone_ = 0.0f;
    float i_variable_speed_a_ = 0.0f;
    float i_variable_speed_b_ = 0.0f;
    float i_separate_threshold_ = 0.0f;
    DFirst d_first_ = DFirst::Disable;
    float d_filter_cutoff_ = 0.0f;

    /* 内部状态 */
    float target_ = 0.0f;
    float now_ = 0.0f;
    float pre_now_ = 0.0f;
    float pre_target_ = 0.0f;
    float pre_out_ = 0.0f;
    float pre_error_ = 0.0f;
    float integral_error_ = 0.0f;
    float out_ = 0.0f;
    IirFirstOrder d_filter_{};
};

} // namespace alg
