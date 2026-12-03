/**
 * @file alg_cbf.h
 * @brief 控制障碍函数安全滤波器：标量一/二阶解析投影 + 多约束软松弛 QP (纯 C 移植自 H7_BSP)
 *
 * 作为串接在名义控制器（PID / LQR / 遥控指令）与执行器之间的“安全护栏”，
 * 在尽量贴近名义控制量 u_nom 的前提下，强制系统状态保持在安全集合内：
 *   1. 标量解析 CBF（ALG_CBF_Scalar_t）：适用于单输入一阶/二阶系统的双边状态安全边界 [x_min, x_max]，
 *      零迭代解析求解，耗时极低，支持任意非零控制增益 b0（含负增益）；
 *   2. 多约束软松弛 CBF-QP（ALG_CBF_QP_t）：适用于多输入（<= 4 维）、多线性安全约束（<= 8 条）
 *      场景，引入二次松弛变量避免多约束冲突无解，内部采用「对偶 Nesterov 加速投影梯度 +
 *      原始投影牛顿精修」两阶段求解器。
 */

#ifndef ALG_CBF_H
#define ALG_CBF_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/* ======================= 标量解析 CBF ======================= */

/** @brief 标量 CBF 工作阶次模式。 */
typedef enum
{
    ALG_CBF_SCALAR_UNINITIALIZED = 0, /**< 未初始化状态。 */
    ALG_CBF_SCALAR_FIRST_ORDER = 1,   /**< 一阶系统：x_dot = f0 + b0 * u。 */
    ALG_CBF_SCALAR_SECOND_ORDER = 2,  /**< 二阶系统（相对阶 2）：x_dot = v, v_dot = f0 + b0 * u。 */
} ALG_CBF_Scalar_Mode_e;

/**
 * @brief 标量解析 CBF 安全滤波器实例
 */
typedef struct
{
    ALG_CBF_Scalar_Mode_e mode; /**< 当前初始化的工作模式（一阶或二阶）。 */
    float x_min;                /**< 状态安全下界（须严格小于 x_max）。 */
    float x_max;                /**< 状态安全上界（须严格大于 x_min）。 */
    float u_min;                /**< 执行器控制输入下限（须 <= u_max）。 */
    float u_max;                /**< 执行器控制输入上限（须 >= u_min）。 */
    float rate;                 /**< 速度阻尼系数：一阶为 0，二阶为 alpha1 + alpha2。 */
    float stiffness;            /**< 位置刚度系数：一阶为 alpha，二阶为 alpha1 * alpha2（> 0）。 */
    float input_gain;           /**< 控制输入增益 b0（不可为 0，支持正负号）。 */
    float out;                  /**< 最近一次滤波后的安全控制输出。 */
    bool active;                /**< 安全约束介入标志：true 表示输出已偏离 u_nom（或触发异常/不可行保护）。 */
} ALG_CBF_Scalar_t;

/**
 * @brief 初始化一阶标量 CBF（系统模型：x_dot = drift_f0 + b0 * u）
 * @param cbf   实例指针
 * @param x_min 状态安全下界（< x_max）
 * @param x_max 状态安全上界（> x_min）
 * @param alpha 类 K 增益（> 0），越大允许越靠近边界才减速，越小越早温和制动
 * @param b0    控制增益（非零有限数）
 * @param u_min 控制输入下限（<= u_max）
 * @param u_max 控制输入上限（>= u_min）
 * @return true 初始化成功；false 任一参数非法
 */
bool ALG_CBF_Scalar_InitFirstOrder(ALG_CBF_Scalar_t *cbf, float x_min, float x_max,
                                   float alpha, float b0, float u_min, float u_max);

/**
 * @brief 初始化二阶标量 HOCBF（系统模型：x_dot = v, v_dot = drift_f0 + b0 * u）
 * @param cbf    实例指针
 * @param x_min  位置安全下界（< x_max）
 * @param x_max  位置安全上界（> x_min）
 * @param alpha1 外层障碍函数极点（> 0）
 * @param alpha2 内层障碍函数极点（> 0），等效阻尼系数 alpha1 + alpha2，刚度 alpha1 * alpha2
 * @param b0     控制增益（非零有限数，如 1/m 或 1/J）
 * @param u_min  控制输入下限（<= u_max）
 * @param u_max  控制输入上限（>= u_min）
 * @return true  初始化成功；false 任一参数非法
 */
bool ALG_CBF_Scalar_InitSecondOrder(ALG_CBF_Scalar_t *cbf, float x_min, float x_max,
                                    float alpha1, float alpha2, float b0,
                                    float u_min, float u_max);

/**
 * @brief 运行时动态更新状态安全边界 [x_min, x_max]
 */
bool ALG_CBF_Scalar_SetStateBounds(ALG_CBF_Scalar_t *cbf, float x_min, float x_max);

/**
 * @brief 运行时动态更新执行器输入边界 [u_min, u_max]（同时对当前 out 重新限幅）
 */
bool ALG_CBF_Scalar_SetInputBounds(ALG_CBF_Scalar_t *cbf, float u_min, float u_max);

/**
 * @brief 执行一次一阶标量 CBF 安全滤波
 * @param cbf      已按一阶模式初始化的实例
 * @param u_nom    名义控制器给出的期望输入
 * @param x        当前状态值
 * @param drift_f0 已知漂移项 f0（无漂移时填 0.0f）
 * @return true    安全区间与执行器限幅交集非空，cbf->out 为最优安全输出；
 *         false   输入异常或安全区间与执行器限幅无交集（此时 cbf->out 仍会输出尽力保护值并置 active=true）
 */
bool ALG_CBF_Scalar_FilterFirstOrder(ALG_CBF_Scalar_t *cbf, float u_nom, float x, float drift_f0);

/**
 * @brief 执行一次二阶标量 HOCBF 安全滤波
 * @param cbf      已按二阶模式初始化的实例
 * @param u_nom    名义控制器给出的期望输入（如期望力/力矩/加速度）
 * @param x        当前位置状态
 * @param v        当前速度状态（x_dot）
 * @param drift_f0 已知加速度漂移项 f0（如重力、阻尼项，无漂移填 0.0f）
 * @return true    可行且求解成功；false 异常或安全区间与执行器限幅冲突（仍输出最大安全制动量）
 */
bool ALG_CBF_Scalar_FilterSecondOrder(ALG_CBF_Scalar_t *cbf, float u_nom, float x, float v, float drift_f0);

/* ======================= 多约束软松弛 CBF-QP ======================= */

#define ALG_CBF_QP_MAX_CTRL_DIM    4   /**< QP 支持的最大控制输入维度。 */
#define ALG_CBF_QP_MAX_CONSTRAINTS 8   /**< QP 支持的最大线性 CBF 约束条数。 */
#define ALG_CBF_QP_MAX_ITERATIONS  64U /**< 允许配置的最大迭代次数上限。 */

/**
 * @brief 单条线性安全约束：normal^T * u + slack >= bound
 */
typedef struct
{
    float normal[ALG_CBF_QP_MAX_CTRL_DIM]; /**< 约束法向量 a（仅前 control_dim 项有效）。 */
    float bound;                           /**< 约束右端标量下界 b。 */
} ALG_CBF_QP_Constraint_t;

/**
 * @brief 多约束软松弛 CBF-QP 求解器实例
 *
 * 求解目标：
 *   min_{u ∈ [u_min, u_max], delta >= 0}  0.5 * ||u - u_nom||_2^2 + 0.5 * w * ||delta||_2^2
 *   s.t.  a_i^T * u + delta_i >= b_i,  i = 0 .. count-1
 */
typedef struct
{
    int control_dim;     /**< 控制向量维度 n（1 ~ ALG_CBF_QP_MAX_CTRL_DIM）。 */
    int max_constraints; /**< 允许添加的最大约束条数（1 ~ ALG_CBF_QP_MAX_CONSTRAINTS）。 */
    int count;           /**< 当前周期已添加的约束条数。 */

    ALG_CBF_QP_Constraint_t rows[ALG_CBF_QP_MAX_CONSTRAINTS]; /**< 线性约束列表。 */
    float u_min[ALG_CBF_QP_MAX_CTRL_DIM];                     /**< 各控制通道下限。 */
    float u_max[ALG_CBF_QP_MAX_CTRL_DIM];                     /**< 各控制通道上限。 */
    float out[ALG_CBF_QP_MAX_CTRL_DIM];                       /**< 求解得到的安全控制输出。 */

    float inverse_weight;     /**< 松弛惩罚权重的倒数 1 / slack_weight（> 0），越小约束越“硬”。 */
    float tolerance;          /**< KKT 残差收敛容差（> 0）。 */
    uint32_t iteration_limit; /**< 单次求解总迭代上限（含对偶加速梯度与牛顿精修）。 */
    bool initialized;         /**< 初始化成功标志。 */
    bool active;              /**< 约束介入标志：true 表示输出与 u_nom 不同或发生求解失败。 */
    bool converged;           /**< 收敛标志：true 表示在迭代上限内达到 tolerance 精度。 */
} ALG_CBF_QP_t;

/**
 * @brief 初始化多约束软松弛 CBF-QP 求解器
 * @param qp              求解器实例指针
 * @param control_dim     控制维度 n（1 ~ ALG_CBF_QP_MAX_CTRL_DIM）
 * @param max_constraints 最大约束条数（1 ~ ALG_CBF_QP_MAX_CONSTRAINTS）
 * @param u_min           各通道输出下限数组
 * @param u_max           各通道输出上限数组（须满足 u_min[i] <= u_max[i]）
 * @param slack_weight    松弛惩罚权重 w（> 0），越大越严格执行安全约束（常用 1e2 ~ 1e4）
 * @param max_iterations  最大迭代次数（1 ~ ALG_CBF_QP_MAX_ITERATIONS）
 * @param tolerance       收敛容差（> 0，常用 1e-4f ~ 1e-3f）
 * @return true           初始化成功；false 参数非法
 */
bool ALG_CBF_QP_Init(ALG_CBF_QP_t *qp, int control_dim, int max_constraints,
                     const float *u_min, const float *u_max,
                     float slack_weight, uint32_t max_iterations, float tolerance);

/**
 * @brief 清空本周期已添加的所有线性安全约束（每控制周期开始添加约束前调用）
 */
void ALG_CBF_QP_ClearConstraints(ALG_CBF_QP_t *qp);

/**
 * @brief 追加一条线性安全约束 a^T * u + delta >= b
 * @param qp 求解器实例指针
 * @param a  长度为 control_dim 的法向量（对应 L_g h）
 * @param b  标量下界（对应 -L_f h - alpha(h)）
 * @return true 追加成功；false 未初始化、超出 max_constraints 或含 NaN/Inf（并触发安全回零）
 */
bool ALG_CBF_QP_AddConstraint(ALG_CBF_QP_t *qp, const float *a, float b);

/**
 * @brief 求解当前约束集下的最优安全控制量，结果写入 qp->out
 * @param qp    已初始化的求解器实例
 * @param u_nom 名义控制输入向量（长度 control_dim）
 * @return true 求解完成（可进一步检查 qp->converged 与 qp->active）；
 *         false 发生异常或数值溢出（此时 qp->out 已安全回零）
 */
bool ALG_CBF_QP_Solve(ALG_CBF_QP_t *qp, const float *u_nom);

#ifdef __cplusplus
}
#endif

#endif /* ALG_CBF_H */
