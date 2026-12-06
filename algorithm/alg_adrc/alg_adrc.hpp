/**
 * @file alg_adrc.hpp
 * @brief 临界阻尼线性跟踪微分器 (TD) 与二阶线性自抗扰控制器 (LADRC)（纯 C++20）
 *
 * 包含两个可独立或组合使用的组件：
 *   1. TrackingDifferentiator：临界阻尼二阶线性跟踪微分器（ZOH 精确离散），用于将阶跃/粗糙目标值平滑为
 *      无超调的位置过渡曲线及其解析速度导数；
 *   2. LadrcSecondOrder：面向二阶对象 y'' = b0*u + f 的线性自抗扰控制器，
 *      内部集成二阶 LESO（EsoSecondOrder）与带宽参数化离散状态反馈律，支持外环抗饱和输入回传。
 */

#pragma once

#include "alg_eso.hpp"

namespace alg {

/**
 * @brief 临界阻尼线性跟踪微分器（ZOH 精确离散）
 *
 * 对应连续系统 v1' = v2, v2' = -omega^2 * (v1 - r) - 2*omega * v2，
 * 对阶跃目标无超调，同时输出平滑过渡位置 position 和速度前馈 velocity。
 */
class TrackingDifferentiator {
public:
    TrackingDifferentiator() = default;

    /**
     * @brief 构造并初始化临界阻尼线性跟踪微分器
     * @param omega 跟踪微分器带宽（rad/s，必须 > 0；越大跟踪越快，平滑度越弱）
     * @param d_t   固定采样周期（s，必须 > 0）
     */
    TrackingDifferentiator(float omega, float d_t);

    /**
     * @brief 初始化临界阻尼线性跟踪微分器，并将内部状态复位到 0
     * @return 参数合法且初始化成功返回 true，否则返回 false
     */
    bool init(float omega, float d_t);

    /**
     * @brief 复位跟踪微分器状态（保留已配置的离散系数，速度自动清零）
     * @param position 初始位置（通常传入当前实际位置）
     * @return 复位成功返回 true，参数非法返回 false
     */
    bool reset(float position = 0.0f);

    /**
     * @brief 执行一拍跟踪微分器更新
     * @param target 当前原始目标值 r[k]
     * @return 更新成功返回 true；若结果出现 NaN/Inf 返回 false 并保持旧状态
     */
    bool update(float target);

    /* 只读状态查询 */
    float position() const { return position_; }
    float velocity() const { return velocity_; }

private:
    /* 预计算的 ZOH 精确离散状态转移系数 */
    float position_gain_ = 0.0f;          /**< 目标位置误差对下一拍位置增量的增益 */
    float position_from_velocity_ = 0.0f; /**< 当前速度对下一拍位置增量的增益 */
    float velocity_gain_ = 0.0f;          /**< 目标位置误差对下一拍速度的增益 */
    float velocity_retention_ = 0.0f;     /**< 当前速度的衰减保持系数 */

    /* 运行时输出状态 */
    float position_ = 0.0f; /**< 平滑目标位置 v1 */
    float velocity_ = 0.0f; /**< 平滑目标速度 v2 */
};

/**
 * @brief 二阶线性自抗扰控制器 (LESO + 带宽参数化离散反馈)
 *
 * 面向二阶被控对象 y'' = b0*u + f。内部通过 observer 实时估计位置 z1、速度 z2 与总扰动 z3，
 * 并结合目标参考 (ref_position, ref_velocity) 计算带扰动主动抵消的限幅控制量 out。
 */
class LadrcSecondOrder {
public:
    LadrcSecondOrder() = default;

    /**
     * @brief 构造并初始化二阶线性自抗扰控制器
     * @param b0      控制增益名义估计值（必须为有限非零数）
     * @param omega_o 观测器带宽（rad/s，必须 > 0；通常取 3 ~ 5 倍 omega_c）
     * @param omega_c 期望闭环控制器带宽（rad/s，必须 > 0）
     * @param out_max 控制器对称输出幅值上限（必须 > 0）
     * @param d_t     固定控制周期（s，必须 > 0）
     */
    LadrcSecondOrder(float b0, float omega_o, float omega_c, float out_max, float d_t);

    /**
     * @brief 初始化二阶线性自抗扰控制器
     * @return 初始化成功返回 true，否则返回 false（不修改实例）
     */
    bool init(float b0, float omega_o, float omega_c, float out_max, float d_t);

    /**
     * @brief 复位 LADRC 内部状态（含内置 ESO，保留控制参数）
     * @param position 初始位置（同时写入 ESO 的 z1 与 ref_position）
     * @param velocity 初始速度（写入 ESO 的 z2；ref_velocity 与 out 清零）
     * @return 复位成功返回 true，参数非法返回 false
     */
    bool reset(float position = 0.0f, float velocity = 0.0f);

    /**
     * @brief 设置本周期的期望参考位置与参考速度
     * @param position 期望位置
     * @param velocity 期望速度（无速度前馈时填 0.0f）
     */
    void setRef(float position, float velocity = 0.0f);

    /**
     * @brief 使用上一周期本控制器输出作为观测输入进行一次计算
     * @param measurement 当前周期传感器位置测量值 y[k]
     * @return 计算成功返回 true（结果保存在 out()）；异常时置 out=0 并返回 false
     */
    bool calculate(float measurement);

    /**
     * @brief 外部存在二次限幅/覆盖时，显式传入上一周期实际施加的控制量
     * @param measurement   当前周期传感器位置测量值 y[k]
     * @param applied_input 上一周期实际施加到执行器的控制量 u[k-1]
     * @return 计算成功返回 true（结果保存在 out()）；异常时置 out=0 并返回 false
     */
    bool calculateWithInput(float measurement, float applied_input);

    /* 只读参数与状态查询 */
    const EsoSecondOrder &observer() const { return observer_; }
    float kPosition() const { return k_position_; }
    float kVelocity() const { return k_velocity_; }
    float outMax() const { return out_max_; }
    float refPosition() const { return ref_position_; }
    float refVelocity() const { return ref_velocity_; }
    float out() const { return out_; }

private:
    EsoSecondOrder observer_{}; /**< 内置二阶线性扩张状态观测器 */
    float k_position_ = 0.0f;   /**< 位置误差反馈增益（已除以 b0） */
    float k_velocity_ = 0.0f;   /**< 速度误差反馈增益（已除以 b0） */
    float out_max_ = 0.0f;      /**< 对称输出限幅上限（> 0） */

    float ref_position_ = 0.0f; /**< 期望目标位置 */
    float ref_velocity_ = 0.0f; /**< 期望目标速度 */
    float out_ = 0.0f;          /**< 最近一次成功计算的限幅后控制输出 u */
};

} // namespace alg
