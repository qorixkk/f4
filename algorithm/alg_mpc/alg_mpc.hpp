/**
 * @file alg_mpc.hpp
 * @brief 定长线性 MPC：缓存 Riccati 递推 + 状态/输入盒约束 ADMM（纯 C++20）
 *
 * 面向离散线性时不变系统 x_{k+1} = A x_k + B u_k 的有限时域最优控制：
 *   - 初始化阶段离线预计算并缓存 Riccati 增益矩阵与稳态前缀（无状态约束 / 有状态约束两套缓存）；
 *   - 运行时采用 ADMM（交替方向乘子法）求解带输入盒约束和可选状态盒约束的二次规划，
 *     每次迭代只需一次反向前馈递推 + 一次前向仿真投影，无需在线矩阵求逆；
 *   - 求解结束时进行严格可行性认证，若 ADMM 序列因迭代次数受限略有越界，自动执行半平面投影修复、
 *     上拍计划平移回退、稳态反馈回退及凸混合逼近，确保输出始终安全可行。
 *
 * @note 建议将 Mpc 实例定义为 static/全局变量，避免占用任务栈（默认配置约 7.0 KB）。
 *       在 STM32F407 (168 MHz) 上建议用于小维度 (state_dim <= 4, horizon <= 15) 或较低频率控制环。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace alg {

/**
 * @brief 定长线性 MPC 控制器
 */
class Mpc {
public:
#ifdef ALG_MPC_MAX_STATE_DIM
    static constexpr int kMaxStateDim = ALG_MPC_MAX_STATE_DIM;
#else
    static constexpr int kMaxStateDim = 6; /**< 允许的最大状态维数 nx */
#endif

#ifdef ALG_MPC_MAX_CTRL_DIM
    static constexpr int kMaxCtrlDim = ALG_MPC_MAX_CTRL_DIM;
#else
    static constexpr int kMaxCtrlDim = 2; /**< 允许的最大控制输入维数 nu（1 或 2） */
#endif

#ifdef ALG_MPC_MAX_HORIZON
    static constexpr int kMaxHorizon = ALG_MPC_MAX_HORIZON;
#else
    static constexpr int kMaxHorizon = 25; /**< 允许的最大预测步数 N */
#endif

    static constexpr uint32_t kMaxIterations = 32U; /**< 单周期 ADMM 最大允许迭代次数硬上限 */

    /** @brief 传给 init() 的配置结构体（调用后参数会深拷贝到 Mpc 实例） */
    struct Config {
        int state_dim = 0;   /**< 实际状态维数 nx，范围 1..kMaxStateDim */
        int control_dim = 0; /**< 实际控制输入维数 nu，范围 1..kMaxCtrlDim（1 或 2） */
        int horizon = 0;     /**< 预测时域步数 N，范围 1..kMaxHorizon */

        const float *a = nullptr;               /**< 离散状态转移矩阵 A，行优先 [state_dim x state_dim] */
        const float *b = nullptr;               /**< 离散输入矩阵 B，行优先 [state_dim x control_dim] */
        const float *q = nullptr;               /**< 状态跟踪权重矩阵 Q，行优先 [state_dim x state_dim]，对称半正定 */
        const float *r = nullptr;               /**< 控制输入权重矩阵 R，行优先 [control_dim x control_dim]，对称正定 */
        const float *terminal_weight = nullptr; /**< 终端状态权重矩阵 P_N，行优先 [state_dim x state_dim]，对称半正定 */
        const float *u_min = nullptr;           /**< 控制输入下限向量 [control_dim] */
        const float *u_max = nullptr;           /**< 控制输入上限向量 [control_dim] */

        float rho = 0.0f;               /**< ADMM 增广拉格朗日惩罚系数 ρ（> 0） */
        uint32_t max_iterations = 0U;   /**< 单周期 ADMM 最大迭代次数（1..kMaxIterations） */
        float tolerance = 0.0f;         /**< 原始/对偶残差收敛阈值 ε（> 0） */
        bool warm_start = true;         /**< 是否启用热启动 */
    };

    Mpc() = default;

    /**
     * @brief 构造并初始化 MPC 实例
     */
    explicit Mpc(const Config &cfg);

    /**
     * @brief 初始化 MPC 实例并离线预计算双套 Riccati 缓存
     * @param cfg 配置参数
     * @return true 表示参数合法且缓存构建成功；false 表示参数非法或 DARE 无法收敛
     */
    bool init(const Config &cfg);

    /**
     * @brief 在线更新控制输入盒约束 [u_min, u_max]
     * @return true 表示更新成功（同时会重置热启动状态）；false 表示参数非法
     */
    bool setInputBounds(const float *u_min, const float *u_max);

    /**
     * @brief 设置状态盒约束；mask 第 i 位为 1 表示启用第 i 个状态分量，0 关闭全部状态约束
     * @return true 表示更新成功（同时会重置热启动状态）；false 表示参数非法
     */
    bool setStateBounds(const float *x_min, const float *x_max, uint32_t mask);

    /** @brief 更新当前系统测量/估计状态 x_0 */
    void setNow(const float *x_now);

    /** @brief 更新期望参考状态 x_ref */
    void setRef(const float *x_ref);

    /** @brief 重置热启动缓存与上拍可行计划，并将输出安全归位到靠近 0 的合法输入 */
    void resetWarmStart();

    /**
     * @brief 求解当前控制周期的输入，找到满足预测盒约束的序列时返回 true
     * @return true 表示成功求得可行控制序列，结果写入 out() 与内部预测轨迹；
     *         false 表示输入异常、数值溢出或无法在盒约束内找到可行计划
     */
    bool calculate();

    /**
     * @brief 读取最近成功求解的实际预测状态，step 取 1..horizon()
     * @param step      预测步序号（1 表示下一步 x_1，horizon() 表示终端状态 x_N）
     * @param state_out 输出缓冲区 [stateDim()]
     * @return true 表示拷贝成功；false 表示预测无效或参数越界
     */
    bool getPredictedState(int step, float *state_out) const;

    /* 只读状态与结果查询 */
    int stateDim() const { return state_dim_; }
    int controlDim() const { return control_dim_; }
    int horizon() const { return horizon_; }
    uint32_t stateMask() const { return state_mask_; }
    uint32_t iterations() const { return iterations_; }
    bool isInitialized() const { return initialized_; }
    bool isConverged() const { return converged_; }
    bool isPredictionValid() const { return prediction_valid_; }
    const float *out() const { return out_.data(); }
    float out(int idx) const
    {
        return (idx >= 0 && idx < control_dim_) ? out_[static_cast<size_t>(idx)] : 0.0f;
    }
    const std::array<float, kMaxCtrlDim> &outArray() const { return out_; }

private:
    using StateVec = std::array<float, kMaxStateDim>;
    using CtrlVec = std::array<float, kMaxCtrlDim>;
    using StateMat = std::array<StateVec, kMaxStateDim>;
    using InputMat = std::array<CtrlVec, kMaxStateDim>;
    using CtrlMat = std::array<CtrlVec, kMaxCtrlDim>;
    using GainMat = std::array<StateVec, kMaxCtrlDim>;

    /** @brief 单步 Riccati 递推缓存 */
    struct RiccatiStage {
        GainMat k{};  /**< 状态反馈增益矩阵 K_k */
        CtrlMat c1{}; /**< 控制 Hessian 逆矩阵 C1_k */
    };

    /** @brief 一整套预测时域的 Riccati 缓存 */
    struct RiccatiCache {
        std::array<RiccatiStage, kMaxHorizon> stages{}; /**< 尾部时变增益 */
        RiccatiStage steady{};                          /**< 无限时域稳态增益 K_∞ 与 C1_∞ */
        StateMat p_infinity{};                          /**< 稳态代价矩阵 P_∞ */
        StateMat c2{};                                  /**< 稳态闭环状态转移矩阵转置 (A - B K_∞)^T */
        int steady_prefix = 0;                          /**< 共享稳态增益的前缀步数 */
    };

    /** @brief 单步双精度 Riccati 递推工作区 */
    struct RiccatiWork {
        std::array<std::array<double, kMaxStateDim>, kMaxStateDim> p{};
        std::array<std::array<double, kMaxStateDim>, kMaxCtrlDim> k{};
        std::array<std::array<double, kMaxCtrlDim>, kMaxCtrlDim> c1{};
    };

    /** @brief 可行性认证阶段尝试的候选控制计划来源 */
    enum class PlanSource : uint8_t {
        Admm = 0,
        Shifted = 1,
        Feedback = 2,
    };

    /** @brief 候选计划前向推演与修复的执行结果 */
    enum class PlanResult : uint8_t {
        Valid = 0,
        Infeasible = 1,
        Invalid = 2,
    };

    /** @brief 输入空间中的线性半平面约束：normal^T * u <= bound */
    struct HalfPlane {
        CtrlVec normal{};
        float bound = 0.0f;
    };

    static bool fitsFloat(double value);
    static bool validBounds(const float *lower, const float *upper, int dim);
    static bool validWeight(const float *mat, int dim, bool semidefinite);
    static bool riccatiStep(int nx, int nu,
                            const StateMat &a, const InputMat &b,
                            const StateMat &q, const CtrlMat &r,
                            double rho_x, double rho_u,
                            const std::array<std::array<double, kMaxStateDim>, kMaxStateDim> &next_p,
                            RiccatiWork &work);
    static bool storeStage(int nx, int nu, const RiccatiWork &work, RiccatiStage &stage);
    static bool buildCache(int nx, int nu, int horizon,
                           const StateMat &a, const InputMat &b,
                           const StateMat &q, const CtrlMat &r,
                           const StateMat &term_p,
                           float rho, bool split_state, RiccatiCache &cache);

    bool stateBounded(int idx) const;
    bool inStateBox(const float *state) const;
    void invalidateResult();
    bool fail();
    void resetIterates();
    bool backward(const RiccatiCache &cache, const StateVec &ref_grad, const StateVec &term_grad);
    bool project(float value, float lower, float upper, bool bounded,
                 float &projected, float &scaled_dual, float &primal, float &dual) const;
    void stepDynamics(const float *x, const float *u, float *x_next) const;
    bool forward(const RiccatiCache &cache, float &primal, float &dual);
    PlanResult repairInput(const float *base, const float *nominal, float *corrected, float *state_out) const;
    PlanResult buildPlan(const RiccatiCache &cache, PlanSource plan);
    void blendInput(int step, float fraction, float *out_u) const;
    bool approachAdmmPlan();
    bool certifyPrediction(const RiccatiCache &cache);

    /* 问题维度 */
    int state_dim_ = 0;
    int control_dim_ = 0;
    int horizon_ = 0;

    /* 离线预计算的 Riccati 缓存与离散模型/权重拷贝 */
    std::array<RiccatiCache, 2> cache_{};
    StateMat a_{};
    InputMat b_{};
    StateMat q_{};
    StateMat p_{};

    /* 当前状态、目标参考与状态盒约束 */
    StateVec x_now_{};
    StateVec x_ref_{};
    StateVec x_min_{};
    StateVec x_max_{};

    /* ADMM 状态分裂变量与认证后的预测轨迹 */
    std::array<StateVec, kMaxHorizon> projected_x_{};
    std::array<StateVec, kMaxHorizon> dual_x_{};
    std::array<StateVec, kMaxHorizon> prediction_{};

    /* ADMM 输入分裂变量、前馈缓存与上拍可行计划 */
    std::array<CtrlVec, kMaxHorizon> projected_u_{};
    std::array<CtrlVec, kMaxHorizon> dual_u_{};
    std::array<CtrlVec, kMaxHorizon> feedforward_{};
    std::array<CtrlVec, kMaxHorizon> previous_plan_{};

    /* 输入盒约束与最终控制输出 */
    CtrlVec u_min_{};
    CtrlVec u_max_{};
    CtrlVec out_{};

    /* 求解器超参数与运行统计 */
    float rho_ = 0.0f;
    float tolerance_ = 0.0f;
    uint32_t state_mask_ = 0U;
    uint32_t iteration_limit_ = 0U;
    uint32_t iterations_ = 0U;

    /* 内部状态标志 */
    bool initialized_ = false;
    bool warm_start_ = false;
    bool converged_ = false;
    bool seeded_ = false;
    bool prediction_valid_ = false;
    bool previous_plan_valid_ = false;
};

} // namespace alg
