/**
 * @file alg_smc.hpp
 * @brief 单轴二阶对象线性滑模面 + 饱和边界层滑模控制器 (SMC，纯 C++20)
 *
 * 面向二阶动力学模型 d2y/dt2 = model + gain * u + d，采用线性滑模面与指数趋近律，
 * 并以连续饱和函数 sat(s / boundary) 替代不连续符号函数 sgn(s) 以削弱执行器高频抖振。
 * 本模块为无内部时间积分的纯代数控制律（不依赖 d_t），支持在线更新时变控制增益与标称动力学项。
 */

#pragma once

namespace alg {

/**
 * @brief 单轴二阶滑模控制器
 *
 * 模型: d2y/dt2 = model + gain * u + d
 * 滑模面: s = de/dt + lambda * e, 趋近律: ds/dt = -k*s - eta*sat(s/boundary)
 */
class Smc {
public:
    Smc() = default;

    /**
     * @brief 构造并初始化单轴二阶滑模控制器
     * @param lambda   滑模面斜率系数（1/s，必须 > 0）
     * @param k        指数趋近增益（1/s，必须 >= 0）
     * @param eta      切换趋近增益（加速度量纲，必须 > 0）
     * @param boundary 饱和边界层半宽（与 s 同量纲，必须 > 0）
     * @param gain     名义控制增益（非零有限值）
     * @param out_max  对称输出幅值上限（必须 >= 0；0.0f 表示不限制）
     */
    Smc(float lambda, float k, float eta, float boundary, float gain, float out_max = 0.0f);

    /**
     * @brief 初始化单轴二阶滑模控制器并清零所有输入与输出状态
     * @return 参数全部合法返回 true，否则返回 false（不修改实例）
     */
    bool init(float lambda, float k, float eta, float boundary, float gain, float out_max = 0.0f);

    /**
     * @brief 在线更新时变名义控制增益 gain（自动刷新 gain_inv）
     * @param gain 新的名义控制增益（非零有限值；非法值会被忽略）
     */
    void setGain(float gain);

    /**
     * @brief 设置本周期的目标位置、目标速度与目标加速度前馈
     */
    void setTarget(float target, float target_dot = 0.0f, float target_ddot = 0.0f);

    /**
     * @brief 设置本周期的实际测量位置与实际测量速度
     */
    void setNow(float now, float now_dot = 0.0f);

    /**
     * @brief 设置本周期的已知标称动力学加速度项
     */
    void setModel(float model);

    /**
     * @brief 根据当前已设置的目标、测量与模型项执行一次滑模控制律计算
     * @return 限幅后的控制输出 u（同时保存在 out()，滑模面值保存在 surface()）
     */
    float calculate();

    /* 只读参数与状态查询 */
    float lambda() const { return lambda_; }
    float k() const { return k_; }
    float eta() const { return eta_; }
    float boundary() const { return boundary_; }
    float gain() const { return gain_; }
    float gainInv() const { return gain_inv_; }
    float outMax() const { return out_max_; }
    float target() const { return target_; }
    float targetDot() const { return target_dot_; }
    float targetDdot() const { return target_ddot_; }
    float now() const { return now_; }
    float nowDot() const { return now_dot_; }
    float model() const { return model_; }
    float surface() const { return surface_; }
    float out() const { return out_; }

private:
    /* 控制器参数 */
    float lambda_ = 0.0f;   /**< 滑模面斜率系数 (1/s) */
    float k_ = 0.0f;        /**< 指数趋近律线性增益 (1/s) */
    float eta_ = 0.0f;      /**< 切换趋近增益 */
    float boundary_ = 0.0f; /**< 饱和边界层半宽 */
    float gain_ = 0.0f;     /**< 名义输入增益 g */
    float gain_inv_ = 0.0f; /**< 1 / gain 缓存值 */
    float out_max_ = 0.0f;  /**< 对称输出幅值上限（0 表示关闭限幅） */

    /* 本周期外部输入量 */
    float target_ = 0.0f;      /**< 期望位置 y_d */
    float target_dot_ = 0.0f;  /**< 期望速度 y_d' */
    float target_ddot_ = 0.0f; /**< 期望加速度 y_d'' */
    float now_ = 0.0f;         /**< 当前实际位置 y */
    float now_dot_ = 0.0f;     /**< 当前实际速度 y' */
    float model_ = 0.0f;       /**< 已知标称动力学项 f_model */

    /* 计算输出 */
    float surface_ = 0.0f; /**< 最近一次计算的滑模面值 s */
    float out_ = 0.0f;     /**< 最近一次计算的限幅后控制输出 u */
};

} // namespace alg
