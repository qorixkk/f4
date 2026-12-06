/**
 * @file alg_eso.hpp
 * @brief 一阶与二阶线性扩张状态观测器 (LESO，纯 C++20)
 *
 * 将被控对象的未建模动态、参数摄动与外部载荷统一归结为“总扰动 f”，
 * 并将其扩张为一个新的状态变量进行实时估计，供上层控制器（如 LADRC、PID）做前馈抵消。
 * 本模块采用零阶保持（ZOH）精确极点配置与“预测-校正”现行观测器结构，
 * 无硬件/RTOS 依赖，无内部静态变量，多实例线程安全。
 */

#pragma once

namespace alg {

/**
 * @brief 一阶模型 y' = b0*u + f 的线性扩张状态观测器 (ZOH 精确极点配置)
 *
 * 典型应用：电机速度环（y 为角速度，u 为电流/转矩指令，f 为负载转矩与摩擦扰动折算的角加速度）。
 */
class EsoFirstOrder {
public:
    EsoFirstOrder() = default;

    /**
     * @brief 构造并初始化一阶线性扩张状态观测器
     * @param b0      控制增益名义值（必须为有限非零数，符号与物理增益一致）
     * @param omega_o 观测器带宽（单位 rad/s，必须大于 0）
     * @param d_t     固定采样周期（单位 s，必须大于 0）
     */
    EsoFirstOrder(float b0, float omega_o, float d_t);

    /**
     * @brief 初始化一阶线性扩张状态观测器并清零内部状态
     * @return 参数合法且初始化成功返回 true，否则返回 false（不修改实例）
     */
    bool init(float b0, float omega_o, float d_t);

    /**
     * @brief 复位一阶观测器内部状态（保留已配置的参数）
     * @param initial_y 初始状态估计值 z1（通常传入当前传感器测量值，避免启动瞬间大误差冲击）
     * @return 复位成功返回 true，参数非法返回 false
     */
    bool reset(float initial_y = 0.0f);

    /**
     * @brief 执行一拍一阶观测器预测与校正
     * @param measurement   当前周期传感器测量值 y[k]
     * @param applied_input 上一周期实际施加到被控对象的控制量 u[k-1]（须为限幅后的实际值）
     * @return 更新成功返回 true；若出现 NaN/Inf 返回 false 并保持原状态不变
     */
    bool update(float measurement, float applied_input);

    /* 只读参数与状态查询 */
    float b0() const { return b0_; }
    float b0Inv() const { return b0_inv_; }
    float dt() const { return d_t_; }
    float l1() const { return l1_; }
    float l2() const { return l2_; }
    float z1() const { return z1_; }
    float z2() const { return z2_; }
    float compensation() const { return compensation_; }

private:
    /* 预计算的离散参数 */
    float b0_ = 0.0f;     /**< 控制增益名义估计值（非零） */
    float b0_inv_ = 0.0f; /**< 1 / b0 的缓存值 */
    float d_t_ = 0.0f;    /**< 固定采样周期（s） */
    float l1_ = 0.0f;     /**< 观测器状态 z1 的校正增益（无量纲） */
    float l2_ = 0.0f;     /**< 观测器扰动 z2 的校正增益（1/s） */

    /* 运行时估计状态 */
    float z1_ = 0.0f;           /**< 估计状态 y */
    float z2_ = 0.0f;           /**< 估计总扰动 f（与 y' 同单位） */
    float compensation_ = 0.0f; /**< 扰动补偿量 z2 / b0（与 u 同单位） */
};

/**
 * @brief 二阶模型 y'' = b0*u + f 的线性扩张状态观测器 (ZOH 精确极点配置)
 *
 * 典型应用：云台/关节位置环（y 为角度/位置，y' 为角速度/速度，u 为电流/力矩指令，
 * f 为重力矩、摩擦力与建模误差折算的角加速度）。
 */
class EsoSecondOrder {
public:
    EsoSecondOrder() = default;

    /**
     * @brief 构造并初始化二阶线性扩张状态观测器
     * @param b0      控制增益名义值（必须为有限非零数，符号与物理增益一致）
     * @param omega_o 观测器带宽（单位 rad/s，必须大于 0）
     * @param d_t     固定采样周期（单位 s，必须大于 0）
     */
    EsoSecondOrder(float b0, float omega_o, float d_t);

    /**
     * @brief 初始化二阶线性扩张状态观测器并清零内部状态
     * @return 参数合法且初始化成功返回 true，否则返回 false（不修改实例）
     */
    bool init(float b0, float omega_o, float d_t);

    /**
     * @brief 复位二阶观测器内部状态（保留已配置的参数）
     * @param initial_y  初始位置估计值 z1（通常传入当前测量位置）
     * @param initial_dy 初始速度估计值 z2（通常传入当前测量速度或 0）
     * @return 复位成功返回 true，参数非法返回 false
     */
    bool reset(float initial_y = 0.0f, float initial_dy = 0.0f);

    /**
     * @brief 执行一拍二阶观测器预测与校正
     * @param measurement   当前周期传感器位置测量值 y[k]
     * @param applied_input 上一周期实际施加到被控对象的控制量 u[k-1]（须为限幅后的实际值）
     * @return 更新成功返回 true；若出现 NaN/Inf 返回 false 并保持原状态不变
     */
    bool update(float measurement, float applied_input);

    /* 只读参数与状态查询 */
    float b0() const { return b0_; }
    float b0Inv() const { return b0_inv_; }
    float dt() const { return d_t_; }
    float l1() const { return l1_; }
    float l2() const { return l2_; }
    float l3() const { return l3_; }
    float z1() const { return z1_; }
    float z2() const { return z2_; }
    float z3() const { return z3_; }
    float compensation() const { return compensation_; }

private:
    /* 预计算的离散参数 */
    float b0_ = 0.0f;     /**< 控制增益名义估计值（非零） */
    float b0_inv_ = 0.0f; /**< 1 / b0 的缓存值 */
    float d_t_ = 0.0f;    /**< 固定采样周期（s） */
    float l1_ = 0.0f;     /**< 观测器位置 z1 的校正增益（无量纲） */
    float l2_ = 0.0f;     /**< 观测器速度 z2 的校正增益（1/s） */
    float l3_ = 0.0f;     /**< 观测器扰动 z3 的校正增益（1/s^2） */

    /* 运行时估计状态 */
    float z1_ = 0.0f;           /**< 估计位置 y */
    float z2_ = 0.0f;           /**< 估计速度 y' */
    float z3_ = 0.0f;           /**< 估计总扰动 f（与 y'' 同单位） */
    float compensation_ = 0.0f; /**< 扰动补偿量 z3 / b0（与 u 同单位） */
};

} // namespace alg
