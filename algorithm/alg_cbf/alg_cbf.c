/**
 * @file alg_cbf.c
 * @brief 控制障碍函数安全滤波器 (纯 C 移植自 H7_BSP)
 *
 * 包含两部分实现：
 *   1. 标量一阶/二阶解析 CBF：
 *      将上下边界障碍条件统一整理为 b0*u ∈ [stiffness*(x_min - x) - rate*v - f0,
 *                                         stiffness*(x_max - x) - rate*v - f0]，
 *      按 b0 正负号换算为安全输入区间，再与 [u_min, u_max] 求交集并对 u_nom 做解析裁剪。
 *   2. 多约束软松弛 CBF-QP：
 *      - 阶段 1：对偶问题采用 Nesterov 加速投影梯度上升（FISTA），利用 Gershgorin 上界估计步长；
 *      - 阶段 2：若阶段 1 未达收敛容差，启动原始空间带盒约束的投影牛顿精修（Cholesky 分解 + 回溯线搜索），
 *        兼顾嵌入式实时性与强耦合/大权重下的收敛精度。
 */

#include "alg_cbf.h"

/* ======================= 标量解析 CBF ======================= */

/** @brief 校验状态安全边界：有限且严格满足 lower < upper */
static bool cbf_valid_state_bounds(float lower, float upper)
{
    return isfinite(lower) && isfinite(upper) && lower < upper;
}

/** @brief 校验执行器输入边界：有限且满足 lower <= upper */
static bool cbf_valid_input_bounds(float lower, float upper)
{
    return isfinite(lower) && isfinite(upper) && lower <= upper;
}

/**
 * @brief 一阶与二阶标量 CBF 的公共初始化逻辑
 */
static bool cbf_scalar_init_common(ALG_CBF_Scalar_t *cbf, ALG_CBF_Scalar_Mode_e mode,
                                   float x_min, float x_max, float rate, float stiffness,
                                   float b0, float u_min, float u_max)
{
    if (cbf == NULL ||
        !cbf_valid_state_bounds(x_min, x_max) || !cbf_valid_input_bounds(u_min, u_max) ||
        !isfinite(rate) || !isfinite(stiffness) || stiffness <= 0.0f ||
        !isfinite(b0) || b0 == 0.0f)
    {
        return false;
    }

    cbf->x_min = x_min;
    cbf->x_max = x_max;
    cbf->u_min = u_min;
    cbf->u_max = u_max;
    cbf->rate = rate;
    cbf->stiffness = stiffness;
    cbf->input_gain = b0;
    cbf->mode = mode;
    cbf->out = alg_constrain_f32(0.0f, u_min, u_max);
    cbf->active = false;
    return true;
}

/**
 * @brief 初始化一阶标量 CBF（rate = 0, stiffness = alpha）
 */
bool ALG_CBF_Scalar_InitFirstOrder(ALG_CBF_Scalar_t *cbf, float x_min, float x_max,
                                   float alpha, float b0, float u_min, float u_max)
{
    return cbf_scalar_init_common(cbf, ALG_CBF_SCALAR_FIRST_ORDER,
                                  x_min, x_max, 0.0f, alpha, b0, u_min, u_max);
}

/**
 * @brief 初始化二阶标量 HOCBF（rate = alpha1 + alpha2, stiffness = alpha1 * alpha2）
 */
bool ALG_CBF_Scalar_InitSecondOrder(ALG_CBF_Scalar_t *cbf, float x_min, float x_max,
                                    float alpha1, float alpha2, float b0,
                                    float u_min, float u_max)
{
    if (!isfinite(alpha1) || !isfinite(alpha2) || alpha1 <= 0.0f || alpha2 <= 0.0f)
    {
        return false;
    }
    return cbf_scalar_init_common(cbf, ALG_CBF_SCALAR_SECOND_ORDER,
                                  x_min, x_max, alpha1 + alpha2, alpha1 * alpha2,
                                  b0, u_min, u_max);
}

/**
 * @brief 在线修改状态安全边界
 */
bool ALG_CBF_Scalar_SetStateBounds(ALG_CBF_Scalar_t *cbf, float x_min, float x_max)
{
    if (cbf == NULL || !cbf_valid_state_bounds(x_min, x_max))
    {
        return false;
    }
    cbf->x_min = x_min;
    cbf->x_max = x_max;
    return true;
}

/**
 * @brief 在线修改执行器输入边界并同步裁剪当前输出
 */
bool ALG_CBF_Scalar_SetInputBounds(ALG_CBF_Scalar_t *cbf, float u_min, float u_max)
{
    if (cbf == NULL || !cbf_valid_input_bounds(u_min, u_max))
    {
        return false;
    }
    cbf->u_min = u_min;
    cbf->u_max = u_max;
    cbf->out = alg_constrain_f32(cbf->out, u_min, u_max);
    return true;
}

/**
 * @brief 一阶/二阶标量 CBF 统一解析滤波实现
 *
 * 推导：
 *   下界 h_min = x - x_min >= 0 => b0*u >= stiffness*(x_min - x) - rate*v - drift
 *   上界 h_max = x_max - x >= 0 => b0*u <= stiffness*(x_max - x) - rate*v - drift
 * 两边同除以 b0（注意 b0 < 0 时不等号方向翻转），与 [u_min, u_max] 求交后裁剪 u_nom。
 */
static bool cbf_scalar_filter_common(ALG_CBF_Scalar_t *cbf, ALG_CBF_Scalar_Mode_e mode,
                                     float nominal, float x, float v, float drift)
{
    if (cbf == NULL)
    {
        return false;
    }
    /* 模式不匹配或输入含 NaN/Inf 时，触发安全回零 */
    if (cbf->mode != mode || !isfinite(nominal) || !isfinite(x) || !isfinite(v) || !isfinite(drift))
    {
        cbf->out = alg_constrain_f32(0.0f, cbf->u_min, cbf->u_max);
        cbf->active = true;
        return false;
    }

    /* 1. 计算上下安全边界对应的控制量阈值 */
    const float offset = -cbf->rate * v - drift;
    const float from_lower = (cbf->stiffness * (cbf->x_min - x) + offset) / cbf->input_gain;
    const float from_upper = (cbf->stiffness * (cbf->x_max - x) + offset) / cbf->input_gain;
    if (isnan(from_lower) || isnan(from_upper))
    {
        cbf->out = alg_constrain_f32(0.0f, cbf->u_min, cbf->u_max);
        cbf->active = true;
        return false;
    }

    /* 2. 根据 b0 正负号确定安全区间 [safe_lower, safe_upper]，再与执行器限幅求交 */
    const float safe_lower = (cbf->input_gain > 0.0f) ? from_lower : from_upper;
    const float safe_upper = (cbf->input_gain > 0.0f) ? from_upper : from_lower;
    const float lower = fmaxf(safe_lower, cbf->u_min);
    const float upper = fminf(safe_upper, cbf->u_max);

    /* 3. 若交集为空（执行器能力不足以满足当前速率下的障碍条件），尽最大能力朝安全侧输出 */
    if (lower > upper)
    {
        cbf->out = (safe_upper < cbf->u_min) ? cbf->u_min : cbf->u_max;
        cbf->active = true;
        return false;
    }

    /* 4. 一维欧氏投影等价于直接裁剪到可行安全区间 [lower, upper] */
    cbf->out = alg_constrain_f32(nominal, lower, upper);
    cbf->active = (cbf->out != nominal);
    return true;
}

/** @brief 一阶标量 CBF 滤波入口（v 固定传 0） */
bool ALG_CBF_Scalar_FilterFirstOrder(ALG_CBF_Scalar_t *cbf, float u_nom, float x, float drift_f0)
{
    return cbf_scalar_filter_common(cbf, ALG_CBF_SCALAR_FIRST_ORDER, u_nom, x, 0.0f, drift_f0);
}

/** @brief 二阶标量 HOCBF 滤波入口 */
bool ALG_CBF_Scalar_FilterSecondOrder(ALG_CBF_Scalar_t *cbf, float u_nom, float x, float v, float drift_f0)
{
    return cbf_scalar_filter_common(cbf, ALG_CBF_SCALAR_SECOND_ORDER, u_nom, x, v, drift_f0);
}

/* ======================= 多约束软松弛 CBF-QP ======================= */

/** @brief 向量内积 a · b */
static float qp_dot(const float *a, const float *b, int dim)
{
    float value = 0.0f;
    for (int i = 0; i < dim; ++i)
    {
        value += a[i] * b[i];
    }
    return value;
}

/** @brief 将 QP 全部控制通道置为限幅后的零值 */
static void qp_set_zero_out(ALG_CBF_QP_t *qp)
{
    for (int i = 0; i < qp->control_dim; ++i)
    {
        qp->out[i] = alg_constrain_f32(0.0f, qp->u_min[i], qp->u_max[i]);
    }
}

/** @brief 统一故障返回路径：输出安全回零、置 active=true 且 converged=false */
static bool qp_fail(ALG_CBF_QP_t *qp)
{
    if (qp != NULL)
    {
        qp_set_zero_out(qp);
        qp->active = true;
        qp->converged = false;
    }
    return false;
}

/**
 * @brief 由对偶变量 dual (lambda >= 0) 恢复原始候选解 u(lambda) 并计算对偶梯度残差
 *
 * KKT 关系：
 *   u(lambda) = clip(u_nom + sum_i lambda_i * a_i, u_min, u_max)
 *   residual_i = b_i - a_i^T * u(lambda) - lambda_i / w
 */
static bool qp_evaluate(const ALG_CBF_QP_t *qp, const float *nominal, const float *dual,
                        float *candidate, float *residual)
{
    const int n = qp->control_dim;
    for (int j = 0; j < n; ++j)
    {
        candidate[j] = nominal[j];
    }
    for (int i = 0; i < qp->count; ++i)
    {
        for (int j = 0; j < n; ++j)
        {
            candidate[j] += qp->rows[i].normal[j] * dual[i];
        }
    }
    if (!alg_vec_is_finite(candidate, n))
    {
        return false;
    }
    /* 投影到执行器盒约束 [u_min, u_max] */
    for (int i = 0; i < n; ++i)
    {
        candidate[i] = alg_constrain_f32(candidate[i], qp->u_min[i], qp->u_max[i]);
    }
    /* 计算各条约束的对偶梯度（即互补松弛残差） */
    for (int i = 0; i < qp->count; ++i)
    {
        residual[i] = qp->rows[i].bound - qp_dot(qp->rows[i].normal, candidate, n) -
                      dual[i] * qp->inverse_weight;
        if (!isfinite(residual[i]))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 计算 KKT 互补松弛残差的无穷范数
 * @note  lambda_i > 0 时要求 |residual_i| 趋近 0；lambda_i == 0 时仅要求 residual_i <= 0。
 */
static float qp_residual_norm(const ALG_CBF_QP_t *qp, const float *dual, const float *residual)
{
    float largest = 0.0f;
    for (int i = 0; i < qp->count; ++i)
    {
        const float value = (dual[i] > 0.0f) ? fabsf(residual[i]) : residual[i];
        largest = fmaxf(largest, value);
    }
    return largest;
}

/**
 * @brief 计算等价无松弛变量的原始罚函数（Merit Function）值与各约束违背量
 *
 * merit(u) = (1/w) * ||u - u_nom||_2^2 + sum_i max(0, b_i - a_i^T * u)^2
 * （与原问题 0.5*||u - u_nom||^2 + 0.5*w*||delta||^2 仅差正常数倍 2/w，极小点完全一致）
 */
static float qp_merit(const ALG_CBF_QP_t *qp, const float *candidate, const float *nominal, float *violation)
{
    const int n = qp->control_dim;
    float change_sq = 0.0f;
    for (int i = 0; i < n; ++i)
    {
        const float d = candidate[i] - nominal[i];
        change_sq += d * d;
    }
    float merit = qp->inverse_weight * change_sq;
    for (int i = 0; i < qp->count; ++i)
    {
        const float gap = qp->rows[i].bound - qp_dot(qp->rows[i].normal, candidate, n);
        if (!isfinite(gap))
        {
            return INFINITY;
        }
        violation[i] = fmaxf(0.0f, gap);
        merit += violation[i] * violation[i];
    }
    return merit;
}

/**
 * @brief 原地 Cholesky 分解（L * L^T = H）并前后代回求解正定线性方程组 H * d = g
 * @param factor    输入为对称正定矩阵 H（下三角有效），原地覆写为下三角因子 L
 * @param direction 输入为右端向量 g，输出覆写为牛顿步方向 d
 * @param n         矩阵维度（control_dim <= 4）
 * @return true     分解与求解成功；false 矩阵非正定或出现非有限值
 */
static bool qp_solve_direction(float factor[ALG_CBF_QP_MAX_CTRL_DIM][ALG_CBF_QP_MAX_CTRL_DIM],
                               float *direction, int n)
{
    /* Cholesky 分解与前代（L * y = g）合并进行 */
    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j <= i; ++j)
        {
            float value = factor[i][j];
            for (int k = 0; k < j; ++k)
            {
                value -= factor[i][k] * factor[j][k];
            }
            if (i == j && !(value > 0.0f))
            {
                return false;
            }
            factor[i][j] = (i == j) ? sqrtf(value) : (value / factor[j][j]);
        }
        for (int j = 0; j < i; ++j)
        {
            direction[i] -= factor[i][j] * direction[j];
        }
        direction[i] /= factor[i][i];
    }
    /* 回代求解 L^T * d = y */
    for (int i = n - 1; i >= 0; --i)
    {
        for (int j = i + 1; j < n; ++j)
        {
            direction[i] -= factor[j][i] * direction[j];
        }
        direction[i] /= factor[i][i];
    }
    return alg_vec_is_finite(direction, n);
}

/**
 * @brief 阶段 2：原始空间投影牛顿精修（Active-Set Projected Newton + 回溯线搜索）
 * @note  当对偶 FISTA 在大松弛权重或强耦合约束下收敛缓慢时，本函数直接利用二阶曲率快速逼近精确解。
 */
static bool qp_polish(ALG_CBF_QP_t *qp, const float *nominal, float *candidate, uint32_t limit)
{
    const int n = qp->control_dim;
    for (uint32_t iteration = 0; iteration <= limit; ++iteration)
    {
        float violation[ALG_CBF_QP_MAX_CONSTRAINTS] = {0};
        const float merit = qp_merit(qp, candidate, nominal, violation);
        if (!isfinite(merit))
        {
            return false;
        }

        /* 1. 计算罚函数的负半梯度（最速下降方向）：g = (u_nom - u)/w + sum_i v_i * a_i */
        float direction[ALG_CBF_QP_MAX_CTRL_DIM];
        for (int i = 0; i < n; ++i)
        {
            direction[i] = (nominal[i] - candidate[i]) * qp->inverse_weight;
        }
        for (int i = 0; i < qp->count; ++i)
        {
            for (int j = 0; j < n; ++j)
            {
                direction[j] += qp->rows[i].normal[j] * violation[i];
            }
        }
        if (!alg_vec_is_finite(direction, n))
        {
            return false;
        }

        /* 2. 识别被盒约束锁定的分量，并检查自由分量的投影梯度残差是否已收敛 */
        bool locked[ALG_CBF_QP_MAX_CTRL_DIM];
        float projected_residual = 0.0f;
        for (int i = 0; i < n; ++i)
        {
            const float at = candidate[i];
            const float descent = direction[i];
            locked[i] = (at <= qp->u_min[i] && descent <= 0.0f) ||
                        (at >= qp->u_max[i] && descent >= 0.0f);
            projected_residual = fmaxf(projected_residual, locked[i] ? 0.0f : fabsf(descent));
        }
        if (projected_residual <= qp->tolerance * qp->inverse_weight)
        {
            qp->converged = true;
            return true;
        }
        if (iteration == limit)
        {
            break;
        }

        /* 3. 构造自由变量子空间上的广义 Hessian：H = (1/w)*I + sum_{v_k > 0} a_k * a_k^T */
        float factor[ALG_CBF_QP_MAX_CTRL_DIM][ALG_CBF_QP_MAX_CTRL_DIM] = {{0}};
        for (int i = 0; i < n; ++i)
        {
            if (locked[i])
            {
                /* 锁定分量对角置 1、右端置 0，保持该分量步长为 0 */
                factor[i][i] = 1.0f;
                direction[i] = 0.0f;
                continue;
            }
            factor[i][i] = qp->inverse_weight;
            for (int j = 0; j <= i; ++j)
            {
                if (!locked[j])
                {
                    for (int k = 0; k < qp->count; ++k)
                    {
                        if (violation[k] > 0.0f)
                        {
                            factor[i][j] += qp->rows[k].normal[i] * qp->rows[k].normal[j];
                        }
                    }
                }
            }
        }
        for (int i = 0; i < n; ++i)
        {
            if (!alg_vec_is_finite(factor[i], n))
            {
                return false;
            }
        }
        /* 求解牛顿方向 H * d = g */
        if (!qp_solve_direction(factor, direction, n))
        {
            break;
        }

        /* 4. 沿投影牛顿方向做折半回溯线搜索（步长 1 -> 1/128），保证罚函数单调不增 */
        for (float step = 1.0f; step >= 0.0078125f; step *= 0.5f)
        {
            float trial[ALG_CBF_QP_MAX_CTRL_DIM];
            for (int i = 0; i < n; ++i)
            {
                trial[i] = candidate[i] + direction[i] * step;
            }
            if (!alg_vec_is_finite(trial, n))
            {
                return false;
            }
            for (int i = 0; i < n; ++i)
            {
                trial[i] = alg_constrain_f32(trial[i], qp->u_min[i], qp->u_max[i]);
            }
            const float trial_merit = qp_merit(qp, trial, nominal, violation);
            if (!isfinite(trial_merit))
            {
                return false;
            }
            if (trial_merit <= merit)
            {
                memcpy(candidate, trial, sizeof(float) * (size_t)n);
                break;
            }
        }
    }
    return true;
}

/**
 * @brief 初始化多约束软松弛 CBF-QP 求解器
 */
bool ALG_CBF_QP_Init(ALG_CBF_QP_t *qp, int control_dim, int max_constraints,
                     const float *u_min, const float *u_max,
                     float slack_weight, uint32_t max_iterations, float tolerance)
{
    if (qp == NULL || u_min == NULL || u_max == NULL ||
        control_dim < 1 || control_dim > ALG_CBF_QP_MAX_CTRL_DIM ||
        max_constraints < 1 || max_constraints > ALG_CBF_QP_MAX_CONSTRAINTS ||
        !alg_vec_is_finite(u_min, control_dim) || !alg_vec_is_finite(u_max, control_dim) ||
        !isfinite(slack_weight) || slack_weight <= 0.0f ||
        !isfinite(tolerance) || tolerance <= 0.0f ||
        max_iterations == 0U || max_iterations > ALG_CBF_QP_MAX_ITERATIONS)
    {
        return false;
    }

    for (int i = 0; i < control_dim; ++i)
    {
        if (u_min[i] > u_max[i])
        {
            return false;
        }
    }

    /* 校验 1 / slack_weight 未下溢为 0 或溢出 */
    const float inverse_weight = 1.0f / slack_weight;
    if (!isfinite(inverse_weight) || inverse_weight <= 0.0f)
    {
        return false;
    }

    memset(qp, 0, sizeof(*qp));
    qp->control_dim = control_dim;
    qp->max_constraints = max_constraints;
    memcpy(qp->u_min, u_min, sizeof(float) * (size_t)control_dim);
    memcpy(qp->u_max, u_max, sizeof(float) * (size_t)control_dim);
    qp->inverse_weight = inverse_weight;
    qp->iteration_limit = max_iterations;
    qp->tolerance = tolerance;
    qp->initialized = true;
    qp->count = 0;
    qp->active = false;
    qp->converged = false;
    qp_set_zero_out(qp);
    return true;
}

/**
 * @brief 清空本周期约束计数并重置收敛标志
 */
void ALG_CBF_QP_ClearConstraints(ALG_CBF_QP_t *qp)
{
    if (qp == NULL)
    {
        return;
    }
    qp->count = 0;
    qp->converged = false;
}

/**
 * @brief 添加一条线性 CBF 约束 a^T * u + delta >= b
 */
bool ALG_CBF_QP_AddConstraint(ALG_CBF_QP_t *qp, const float *a, float b)
{
    if (qp == NULL || !qp->initialized || a == NULL ||
        qp->count >= qp->max_constraints ||
        !alg_vec_is_finite(a, qp->control_dim) || !isfinite(b))
    {
        return qp_fail(qp);
    }

    memcpy(qp->rows[qp->count].normal, a, sizeof(float) * (size_t)qp->control_dim);
    qp->rows[qp->count].bound = b;
    qp->count++;
    qp->converged = false;
    return true;
}

/**
 * @brief 求解软松弛 CBF-QP：先检验名义解可行性，再执行「对偶 FISTA + 原始牛顿精修」
 */
bool ALG_CBF_QP_Solve(ALG_CBF_QP_t *qp, const float *u_nom)
{
    if (qp == NULL || !qp->initialized || u_nom == NULL ||
        !alg_vec_is_finite(u_nom, qp->control_dim))
    {
        return qp_fail(qp);
    }

    const int n = qp->control_dim;
    qp->converged = false;

    float previous[ALG_CBF_QP_MAX_CONSTRAINTS] = {0};
    float dual[ALG_CBF_QP_MAX_CONSTRAINTS] = {0};
    float accelerated[ALG_CBF_QP_MAX_CONSTRAINTS] = {0};
    float residual[ALG_CBF_QP_MAX_CONSTRAINTS] = {0};
    float candidate[ALG_CBF_QP_MAX_CTRL_DIM] = {0};

    /* 1. 零对偶快速路径：若限幅后的名义控制量已满足全部约束，直接返回无需迭代 */
    if (!qp_evaluate(qp, u_nom, dual, candidate, residual))
    {
        return qp_fail(qp);
    }

    if (qp_residual_norm(qp, dual, residual) <= qp->tolerance)
    {
        memcpy(qp->out, candidate, sizeof(float) * (size_t)n);
        qp->converged = true;
    }
    else
    {
        /* 2. 用 Gershgorin 行和估计对偶梯度的 Lipschitz 常数 L，取步长 step = 1 / L */
        float lipschitz = 0.0f;
        for (int i = 0; i < qp->count; ++i)
        {
            float row_sum = qp->inverse_weight;
            for (int j = 0; j < qp->count; ++j)
            {
                row_sum += fabsf(qp_dot(qp->rows[i].normal, qp->rows[j].normal, n));
            }
            if (!isfinite(row_sum))
            {
                return qp_fail(qp);
            }
            lipschitz = fmaxf(lipschitz, row_sum);
        }

        const float step = 1.0f / lipschitz;
        if (!isfinite(step) || step <= 0.0f)
        {
            return qp_fail(qp);
        }

        /* 3. 阶段 1：对偶 Nesterov 加速投影梯度上升（FISTA），预留最多 4 步给阶段 2 精修 */
        const uint32_t polish_limit = (qp->iteration_limit / 4U < 4U) ? (qp->iteration_limit / 4U) : 4U;
        for (uint32_t iteration = 0; iteration < qp->iteration_limit - polish_limit; ++iteration)
        {
            if (iteration != 0U && !qp_evaluate(qp, u_nom, accelerated, candidate, residual))
            {
                return qp_fail(qp);
            }
            /* Nesterov 动量系数 k / (k + 3) */
            const float momentum = (float)iteration / ((float)iteration + 3.0f);
            for (int i = 0; i < qp->count; ++i)
            {
                const float next = accelerated[i] + step * residual[i];
                if (!isfinite(next))
                {
                    return qp_fail(qp);
                }
                /* 投影到非负象限 lambda_i >= 0，并更新外推点 */
                dual[i] = fmaxf(0.0f, next);
                accelerated[i] = dual[i] + momentum * (dual[i] - previous[i]);
                previous[i] = dual[i];
            }
            if (!qp_evaluate(qp, u_nom, dual, candidate, residual))
            {
                return qp_fail(qp);
            }
            if (qp_residual_norm(qp, dual, residual) <= qp->tolerance)
            {
                qp->converged = true;
                break;
            }
        }

        /* 4. 阶段 2：若一阶方法未达容差，启用原始投影牛顿精修 */
        if (!qp->converged && !qp_polish(qp, u_nom, candidate, polish_limit))
        {
            return qp_fail(qp);
        }
        memcpy(qp->out, candidate, sizeof(float) * (size_t)n);
    }

    /* 5. 判断安全滤波器是否实际介入修改了名义控制量 */
    qp->active = false;
    for (int i = 0; i < n; ++i)
    {
        if (qp->out[i] != u_nom[i])
        {
            qp->active = true;
            break;
        }
    }
    return true;
}
