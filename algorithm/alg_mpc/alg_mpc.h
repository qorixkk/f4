/**
 * @file alg_mpc.h
 * @brief 定长线性 MPC：缓存 Riccati 递推 + 状态/输入盒约束 ADMM (纯 C 移植自 H7_BSP)
 *
 * 面向离散线性时不变系统 x_{k+1} = A x_k + B u_k 的有限时域最优控制：
 *   - 初始化阶段离线预计算并缓存 Riccati 增益矩阵与稳态前缀（无状态约束 / 有状态约束两套缓存）；
 *   - 运行时采用 ADMM（交替方向乘子法）求解带输入盒约束和可选状态盒约束的二次规划，
 *     每次迭代只需一次反向前馈递推 + 一次前向仿真投影，无需在线矩阵求逆；
 *   - 求解结束时进行严格可行性认证，若 ADMM 序列因迭代次数受限略有越界，自动执行半平面投影修复、
 *     上拍计划平移回退、稳态反馈回退及凸混合逼近，确保输出始终安全可行。
 *
 * @note 建议将 ALG_MPC_t 实例定义为 static/全局变量，避免占用任务栈（默认配置约 7.0 KB）。
 *       在 STM32F407 (168 MHz) 上建议用于小维度 (state_dim <= 4, horizon <= 15) 或较低频率控制环。
 */

#ifndef ALG_MPC_H
#define ALG_MPC_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief 允许的最大状态维数 nx（编译期可通过 -D 覆盖以节省 RAM） */
#ifndef ALG_MPC_MAX_STATE_DIM
#define ALG_MPC_MAX_STATE_DIM 6
#endif

/** @brief 允许的最大控制输入维数 nu（当前求解器专门针对 nu = 1 或 2 做了闭式求逆与几何修复优化） */
#ifndef ALG_MPC_MAX_CTRL_DIM
#define ALG_MPC_MAX_CTRL_DIM 2
#endif

/** @brief 允许的最大预测步数 N（编译期可通过 -D 覆盖以节省 RAM） */
#ifndef ALG_MPC_MAX_HORIZON
#define ALG_MPC_MAX_HORIZON 25
#endif

/** @brief 单周期 ADMM 最大允许迭代次数硬上限 */
#define ALG_MPC_MAX_ITERATIONS 32U

/** @brief 单步 Riccati 递推缓存：保存该时间步的反馈增益与 Hessian 逆矩阵。 */
typedef struct
{
    float k[ALG_MPC_MAX_CTRL_DIM][ALG_MPC_MAX_STATE_DIM]; /**< 状态反馈增益矩阵 K_k = (R + ρ_u I + B^T P_{k+1} B)^{-1} B^T P_{k+1} A。 */
    float c1[ALG_MPC_MAX_CTRL_DIM][ALG_MPC_MAX_CTRL_DIM]; /**< 控制 Hessian 逆矩阵 C1_k = (R + ρ_u I + B^T P_{k+1} B)^{-1}，用于反向求前馈。 */
} ALG_MPC_RiccatiStage_t;

/**
 * @brief 一整套预测时域的 Riccati 缓存。
 * @note  当预测步数较长时，靠前的时间步往往已收敛到无限时域稳态解 P_∞，
 *        这些步共享 steady 与 c2，避免重复计算并提高数值稳定性。
 */
typedef struct
{
    ALG_MPC_RiccatiStage_t stages[ALG_MPC_MAX_HORIZON]; /**< 尚未收敛到稳态的尾部各步（step >= steady_prefix）对应的时变增益。 */
    ALG_MPC_RiccatiStage_t steady;                      /**< 无限时域稳态（DARE）对应的反馈增益 K_∞ 与逆矩阵 C1_∞。 */
    float p_infinity[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM]; /**< 增广代数 Riccati 方程的稳态代价矩阵 P_∞。 */
    float c2[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM];         /**< 稳态闭环状态转移矩阵的转置 (A - B K_∞)^T，用于稳态前缀反向递推。 */
    int steady_prefix; /**< 共享稳态增益的前缀步数：step < steady_prefix 用 steady，否则用 stages[step]。 */
} ALG_MPC_RiccatiCache_t;

/** @brief 传给 ALG_MPC_Init 的配置结构体（调用后参数会深拷贝到 ALG_MPC_t 实例）。 */
typedef struct
{
    int state_dim;   /**< 实际状态维数 nx，范围 1..ALG_MPC_MAX_STATE_DIM。 */
    int control_dim; /**< 实际控制输入维数 nu，范围 1..ALG_MPC_MAX_CTRL_DIM（1 或 2）。 */
    int horizon;     /**< 预测时域步数 N，范围 1..ALG_MPC_MAX_HORIZON。 */

    const float *a;               /**< 离散状态转移矩阵 A，行优先 [state_dim x state_dim]。 */
    const float *b;               /**< 离散输入矩阵 B，行优先 [state_dim x control_dim]。 */
    const float *q;               /**< 状态跟踪权重矩阵 Q，行优先 [state_dim x state_dim]，须对称半正定。 */
    const float *r;               /**< 控制输入权重矩阵 R，行优先 [control_dim x control_dim]，须对称正定。 */
    const float *terminal_weight; /**< 终端状态权重矩阵 P_N，行优先 [state_dim x state_dim]，须对称半正定。 */
    const float *u_min;           /**< 控制输入下限向量 [control_dim]，须满足 u_min[i] <= u_max[i]。 */
    const float *u_max;           /**< 控制输入上限向量 [control_dim]。 */

    float rho;               /**< ADMM 增广拉格朗日惩罚系数 ρ，必须 > 0；越大约束收敛越硬，过小收敛偏慢。 */
    uint32_t max_iterations; /**< 单周期 ADMM 最大迭代次数，范围 1..ALG_MPC_MAX_ITERATIONS。 */
    float tolerance;         /**< 原始/对偶残差收敛阈值 ε，必须 > 0；两者均 <= tolerance 时提前终止。 */
    bool warm_start;         /**< 是否启用热启动（将本拍求解序列左移一拍作为下拍 ADMM 初值，显著减少迭代次数）。 */
} ALG_MPC_Config_t;

/** @brief 一个 MPC 控制器实例，保存系统模型、离线 Riccati 缓存、ADMM 迭代状态与输出。 */
typedef struct
{
    /* 问题维度 */
    int state_dim;   /**< 实际状态维数 nx。 */
    int control_dim; /**< 实际控制输入维数 nu。 */
    int horizon;     /**< 预测时域步数 N。 */

    /* 离线预计算的 Riccati 缓存与离散模型/权重拷贝 */
    ALG_MPC_RiccatiCache_t cache[2]; /**< 双缓存：cache[0] 用于无状态约束 (ρ_x = 0)，cache[1] 用于有状态约束 (ρ_x = ρ)。 */
    float a[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM]; /**< 状态转移矩阵 A。 */
    float b[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_CTRL_DIM];  /**< 控制输入矩阵 B。 */
    float q[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM]; /**< 状态权重矩阵 Q。 */
    float p[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM]; /**< 终端状态权重矩阵 P_N。 */

    /* 当前状态、目标参考与状态盒约束 */
    float x_now[ALG_MPC_MAX_STATE_DIM]; /**< 当前测量/估计状态向量 x_0。 */
    float x_ref[ALG_MPC_MAX_STATE_DIM]; /**< 期望参考状态向量 x_ref（整个预测时域共享常数参考）。 */
    float x_min[ALG_MPC_MAX_STATE_DIM]; /**< 状态盒约束下限（按 state_mask 对应位生效）。 */
    float x_max[ALG_MPC_MAX_STATE_DIM]; /**< 状态盒约束上限（按 state_mask 对应位生效）。 */

    /* ADMM 状态分裂变量与认证后的预测轨迹（索引 step 对应预测状态 x_{step+1}） */
    float projected_x[ALG_MPC_MAX_HORIZON][ALG_MPC_MAX_STATE_DIM]; /**< ADMM 状态投影变量 z_x。 */
    float dual_x[ALG_MPC_MAX_HORIZON][ALG_MPC_MAX_STATE_DIM];      /**< ADMM 缩放状态对偶变量 y_x（乘子 / ρ）。 */
    float prediction[ALG_MPC_MAX_HORIZON][ALG_MPC_MAX_STATE_DIM];  /**< 最近一次成功求解并经可行性认证的预测状态轨迹 x_1..x_N。 */

    /* ADMM 输入分裂变量、前馈缓存与上拍可行计划 */
    float projected_u[ALG_MPC_MAX_HORIZON][ALG_MPC_MAX_CTRL_DIM];   /**< ADMM 输入投影变量 z_u。 */
    float dual_u[ALG_MPC_MAX_HORIZON][ALG_MPC_MAX_CTRL_DIM];        /**< ADMM 缩放输入对偶变量 y_u（乘子 / ρ）。 */
    float feedforward[ALG_MPC_MAX_HORIZON][ALG_MPC_MAX_CTRL_DIM];   /**< 反向递推得到的控制前馈项，认证阶段复用作候选控制序列缓存。 */
    float previous_plan[ALG_MPC_MAX_HORIZON][ALG_MPC_MAX_CTRL_DIM]; /**< 上一拍认证通过的控制序列，供下拍可行性回退时平移复用。 */

    /* 输入盒约束与最终控制输出 */
    float u_min[ALG_MPC_MAX_CTRL_DIM]; /**< 控制输入下限。 */
    float u_max[ALG_MPC_MAX_CTRL_DIM]; /**< 控制输入上限。 */
    float out[ALG_MPC_MAX_CTRL_DIM];   /**< 当前控制周期的最终输出 u_0（求解失败时自动钳位到靠近 0 的合法输入）。 */

    /* 求解器超参数与运行统计 */
    float rho;                /**< ADMM 惩罚系数 ρ。 */
    float tolerance;          /**< 原始与对偶残差收敛容差。 */
    uint32_t state_mask;      /**< 状态约束掩码：第 i 位为 1 表示约束 x[i]，为 0 表示关闭全部状态约束。 */
    uint32_t iteration_limit; /**< 单周期 ADMM 最大迭代次数。 */
    uint32_t iterations;      /**< 最近一次 ALG_MPC_Calculate 实际执行的 ADMM 迭代次数。 */

    /* 内部状态标志 */
    bool initialized;         /**< 是否已完成 ALG_MPC_Init 且双套 Riccati 缓存构造成功。 */
    bool warm_start;          /**< 是否启用热启动。 */
    bool converged;           /**< 最近一次求解 ADMM 是否在容差内收敛（若触发了大幅可行性修复/回退会置 false）。 */
    bool seeded;              /**< ADMM 迭代变量 (z, y) 是否已完成初始化或承载上拍热启动初值。 */
    bool prediction_valid;    /**< prediction[] 中的预测轨迹是否有效（为 true 时方可调用 GetPredictedState）。 */
    bool previous_plan_valid; /**< previous_plan[] 是否保存了上一拍有效可行计划。 */
} ALG_MPC_t;

/**
 * @brief 初始化 MPC 实例并离线预计算双套 Riccati 缓存
 * @param mpc MPC 实例指针（建议静态/全局分配）
 * @param cfg 配置参数指针
 * @return true 表示参数合法且缓存构建成功；false 表示参数非法或 DARE 无法收敛
 * @note 初始化默认关闭状态约束（state_mask = 0），如需开启请随后调用 ALG_MPC_SetStateBounds()。
 */
bool ALG_MPC_Init(ALG_MPC_t *mpc, const ALG_MPC_Config_t *cfg);

/**
 * @brief 在线更新控制输入盒约束 [u_min, u_max]
 * @param mpc   已初始化的 MPC 实例指针
 * @param u_min 新的输入下限数组 [control_dim]
 * @param u_max 新的输入上限数组 [control_dim]
 * @return true 表示更新成功（同时会重置热启动状态）；false 表示参数非法
 */
bool ALG_MPC_SetInputBounds(ALG_MPC_t *mpc, const float *u_min, const float *u_max);

/**
 * @brief 设置状态盒约束；mask 第 i 位为 1 表示启用第 i 个状态分量，0 关闭全部状态约束
 * @param mpc   已初始化的 MPC 实例指针
 * @param x_min 状态下限数组 [state_dim]（即使某位未启用，仍需为有限且 x_min[i] <= x_max[i]）
 * @param x_max 状态上限数组 [state_dim]
 * @param mask  位掩码（高位超出 state_dim 范围将返回 false）
 * @return true 表示更新成功（同时会重置热启动状态）；false 表示参数非法
 */
bool ALG_MPC_SetStateBounds(ALG_MPC_t *mpc, const float *x_min, const float *x_max, uint32_t mask);

/**
 * @brief 更新当前系统测量/估计状态 x_0
 * @param mpc   已初始化的 MPC 实例指针
 * @param x_now 当前状态数组 [state_dim]
 */
void ALG_MPC_SetNow(ALG_MPC_t *mpc, const float *x_now);

/**
 * @brief 更新期望参考状态 x_ref
 * @param mpc   已初始化的 MPC 实例指针
 * @param x_ref 目标参考状态数组 [state_dim]
 */
void ALG_MPC_SetRef(ALG_MPC_t *mpc, const float *x_ref);

/**
 * @brief 重置热启动缓存与上拍可行计划，并将输出安全归位到靠近 0 的合法输入
 * @param mpc MPC 实例指针
 * @note 建议在电机失能恢复、工作模式切换或目标发生极大跳变时调用。
 */
void ALG_MPC_ResetWarmStart(ALG_MPC_t *mpc);

/**
 * @brief 求解当前控制周期的输入，找到满足预测盒约束的序列时返回 true
 * @param mpc MPC 实例指针
 * @return true 表示成功求得可行控制序列，结果写入 mpc->out[] 与 mpc->prediction[]；
 *         false 表示输入异常、数值溢出或无法在盒约束内找到可行计划（mpc->out 已钳位到安全值）
 */
bool ALG_MPC_Calculate(ALG_MPC_t *mpc);

/**
 * @brief 读取最近成功求解的实际预测状态，step 取 1..horizon
 * @param mpc       MPC 实例指针
 * @param step      预测步序号（1 表示下一步 x_1，horizon 表示终端状态 x_N）
 * @param state_out 输出缓冲区 [state_dim]
 * @return true 表示拷贝成功；false 表示预测无效或参数越界
 */
bool ALG_MPC_GetPredictedState(const ALG_MPC_t *mpc, int step, float *state_out);

#ifdef __cplusplus
}
#endif

#endif /* ALG_MPC_H */
