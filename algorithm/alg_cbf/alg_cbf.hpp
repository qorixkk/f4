/**
 * @file alg_cbf.hpp
 * @brief 控制障碍函数安全滤波器：标量一/二阶解析投影 + 多约束软松弛 QP（纯 C++20）
 *
 * 作为串接在名义控制器（PID / LQR / 遥控指令）与执行器之间的“安全护栏”，
 * 在尽量贴近名义控制量 u_nom 的前提下，强制系统状态保持在安全集合内：
 *   1. CbfScalar：适用于单输入一阶/二阶系统的双边状态安全边界 [x_min, x_max]，
 *      零迭代解析求解，耗时极低，支持任意非零控制增益 b0（含负增益）；
 *   2. CbfQp：适用于多输入（<= 4 维）、多线性安全约束（<= 8 条）场景，
 *      引入二次松弛变量避免多约束冲突无解，内部采用「对偶 Nesterov 加速投影梯度 +
 *      原始投影牛顿精修」两阶段求解器。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace alg {

/* ======================= 标量解析 CBF ======================= */

/**
 * @brief 标量解析 CBF 安全滤波器
 */
class CbfScalar {
public:
    /** @brief 标量 CBF 工作阶次模式 */
    enum class Mode : uint8_t {
        Uninitialized = 0, /**< 未初始化状态 */
        FirstOrder = 1,    /**< 一阶系统：x_dot = f0 + b0 * u */
        SecondOrder = 2,   /**< 二阶系统（相对阶 2）：x_dot = v, v_dot = f0 + b0 * u */
    };

    CbfScalar() = default;

    /**
     * @brief 初始化一阶标量 CBF（系统模型：x_dot = drift_f0 + b0 * u）
     * @return true 初始化成功；false 任一参数非法
     */
    bool initFirstOrder(float x_min, float x_max, float alpha, float b0,
                        float u_min, float u_max);

    /**
     * @brief 初始化二阶标量 HOCBF（系统模型：x_dot = v, v_dot = drift_f0 + b0 * u）
     * @return true 初始化成功；false 任一参数非法
     */
    bool initSecondOrder(float x_min, float x_max, float alpha1, float alpha2, float b0,
                         float u_min, float u_max);

    /** @brief 运行时动态更新状态安全边界 [x_min, x_max] */
    bool setStateBounds(float x_min, float x_max);

    /** @brief 运行时动态更新执行器输入边界 [u_min, u_max]（同时对当前 out 重新限幅） */
    bool setInputBounds(float u_min, float u_max);

    /**
     * @brief 执行一次一阶标量 CBF 安全滤波
     * @return true 安全区间与执行器限幅交集非空；false 输入异常或交集为空（仍输出尽力保护值）
     */
    bool filterFirstOrder(float u_nom, float x, float drift_f0 = 0.0f);

    /**
     * @brief 执行一次二阶标量 HOCBF 安全滤波
     * @return true 可行且求解成功；false 异常或与执行器限幅冲突（仍输出最大安全制动量）
     */
    bool filterSecondOrder(float u_nom, float x, float v, float drift_f0 = 0.0f);

    /* 只读参数与状态查询 */
    Mode mode() const { return mode_; }
    float xMin() const { return x_min_; }
    float xMax() const { return x_max_; }
    float uMin() const { return u_min_; }
    float uMax() const { return u_max_; }
    float rate() const { return rate_; }
    float stiffness() const { return stiffness_; }
    float inputGain() const { return input_gain_; }
    float out() const { return out_; }
    bool isActive() const { return active_; }

private:
    static bool validStateBounds(float lower, float upper);
    static bool validInputBounds(float lower, float upper);

    bool initCommon(Mode mode, float x_min, float x_max, float rate, float stiffness,
                    float b0, float u_min, float u_max);
    bool filterCommon(Mode mode, float nominal, float x, float v, float drift);

    Mode mode_ = Mode::Uninitialized; /**< 当前工作模式 */
    float x_min_ = 0.0f;              /**< 状态安全下界 */
    float x_max_ = 0.0f;              /**< 状态安全上界 */
    float u_min_ = 0.0f;              /**< 执行器控制输入下限 */
    float u_max_ = 0.0f;              /**< 执行器控制输入上限 */
    float rate_ = 0.0f;               /**< 速度阻尼系数：一阶为 0，二阶为 alpha1 + alpha2 */
    float stiffness_ = 0.0f;          /**< 位置刚度系数：一阶为 alpha，二阶为 alpha1 * alpha2 */
    float input_gain_ = 0.0f;         /**< 控制输入增益 b0 */
    float out_ = 0.0f;                /**< 最近一次滤波后的安全控制输出 */
    bool active_ = false;             /**< 安全约束介入标志 */
};

/* ======================= 多约束软松弛 CBF-QP ======================= */

/**
 * @brief 多约束软松弛 CBF-QP 求解器
 *
 * 求解目标：
 *   min_{u ∈ [u_min, u_max], delta >= 0}  0.5 * ||u - u_nom||_2^2 + 0.5 * w * ||delta||_2^2
 *   s.t.  a_i^T * u + delta_i >= b_i,  i = 0 .. constraintCount()-1
 */
class CbfQp {
public:
    static constexpr int kMaxCtrlDim = 4;        /**< QP 支持的最大控制输入维度 */
    static constexpr int kMaxConstraints = 8;    /**< QP 支持的最大线性 CBF 约束条数 */
    static constexpr uint32_t kMaxIterations = 64U; /**< 允许配置的最大迭代次数上限 */

    CbfQp() = default;

    /**
     * @brief 构造并初始化多约束软松弛 CBF-QP 求解器
     */
    CbfQp(int control_dim, int max_constraints,
          const float *u_min, const float *u_max,
          float slack_weight, uint32_t max_iterations, float tolerance);

    /**
     * @brief 初始化多约束软松弛 CBF-QP 求解器
     * @return true 初始化成功；false 参数非法
     */
    bool init(int control_dim, int max_constraints,
              const float *u_min, const float *u_max,
              float slack_weight, uint32_t max_iterations, float tolerance);

    /** @brief 清空本周期已添加的所有线性安全约束 */
    void clearConstraints();

    /**
     * @brief 追加一条线性安全约束 a^T * u + delta >= b
     * @return true 追加成功；false 未初始化、超出 maxConstraints() 或含 NaN/Inf（并触发安全回零）
     */
    bool addConstraint(const float *a, float b);

    /**
     * @brief 求解当前约束集下的最优安全控制量，结果写入 out()
     * @return true 求解完成；false 发生异常或数值溢出（此时 out() 已安全回零）
     */
    bool solve(const float *u_nom);

    /* 只读状态与结果查询 */
    int controlDim() const { return control_dim_; }
    int maxConstraints() const { return max_constraints_; }
    int constraintCount() const { return count_; }
    bool isInitialized() const { return initialized_; }
    bool isActive() const { return active_; }
    bool isConverged() const { return converged_; }
    const float *out() const { return out_.data(); }
    float out(int idx) const
    {
        return (idx >= 0 && idx < control_dim_) ? out_[static_cast<size_t>(idx)] : 0.0f;
    }
    const std::array<float, kMaxCtrlDim> &outArray() const { return out_; }

private:
    struct Constraint {
        std::array<float, kMaxCtrlDim> normal{};
        float bound = 0.0f;
    };

    static float dot(const float *a, const float *b, int dim);
    static bool solveDirection(std::array<std::array<float, kMaxCtrlDim>, kMaxCtrlDim> &factor,
                               float *direction, int n);

    void setZeroOut();
    bool fail();
    bool evaluate(const float *nominal, const float *dual,
                  float *candidate, float *residual) const;
    float residualNorm(const float *dual, const float *residual) const;
    float merit(const float *candidate, const float *nominal, float *violation) const;
    bool polish(const float *nominal, float *candidate, uint32_t limit);

    int control_dim_ = 0;     /**< 控制向量维度 n */
    int max_constraints_ = 0; /**< 允许添加的最大约束条数 */
    int count_ = 0;           /**< 当前周期已添加的约束条数 */

    std::array<Constraint, kMaxConstraints> rows_{}; /**< 线性约束列表 */
    std::array<float, kMaxCtrlDim> u_min_{};         /**< 各控制通道下限 */
    std::array<float, kMaxCtrlDim> u_max_{};         /**< 各控制通道上限 */
    std::array<float, kMaxCtrlDim> out_{};           /**< 求解得到的安全控制输出 */

    float inverse_weight_ = 0.0f;  /**< 松弛惩罚权重的倒数 1 / slack_weight */
    float tolerance_ = 0.0f;       /**< KKT 残差收敛容差 */
    uint32_t iteration_limit_ = 0U; /**< 单次求解总迭代上限 */
    bool initialized_ = false;     /**< 初始化成功标志 */
    bool active_ = false;          /**< 约束介入标志 */
    bool converged_ = false;       /**< 收敛标志 */
};

} // namespace alg
