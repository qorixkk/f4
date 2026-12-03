/**
 * @file alg_mpc.c
 * @brief 定长线性 MPC：缓存 Riccati 递推 + 状态/输入盒约束 ADMM (纯 C 移植自 H7_BSP)
 *
 * 整体架构与求解流程：
 *   1. 离线缓存阶段（ALG_MPC_Init -> mpc_build_cache）：
 *      - 在双精度下迭代求解增广离散代数 Riccati 方程（DARE），得到稳态解 P_∞、K_∞、C1_∞、C2_∞；
 *      - 从终端权重 P_N + ρ_x I 反向递推 N 步，将尚未收敛到稳态的尾部增益存入 stages[]，
 *        已收敛的前缀步通过 steady_prefix 共享稳态解；
 *      - 一次性构建两套缓存：cache[0]（无状态约束，ρ_x = 0）和 cache[1]（有状态约束，ρ_x = ρ），
 *        使得运行时切换状态约束开关无需重新做 Riccati 递推。
 *   2. 在线 ADMM 迭代阶段（ALG_MPC_Calculate -> mpc_backward / mpc_forward）：
 *      - 反向遍历（mpc_backward）：利用缓存的 C1、K、C2 计算无约束子问题的仿射前馈项；
 *      - 前向遍历（mpc_forward）：按闭环律 u_k = -K_k x_k - ff_k 展开状态轨迹，
 *        并对输入/状态执行带超松弛的盒约束投影（mpc_project）与缩放对偶变量更新，统计原始/对偶残差；
 *      - 残差均 <= tolerance 时提前收敛退出，否则迭代至 iteration_limit。
 *   3. 可行性认证与回退阶段（mpc_certify_prediction）：
 *      - 依次尝试：ADMM 投影输入计划 -> 上拍平移计划 -> 稳态反馈计划；
 *      - 若前向推演中某步预测状态越出状态盒，通过半平面最小距离投影（mpc_repair_input）即时修复该步输入；
 *      - 若触发了回退计划，再通过沿可行线段凸混合（mpc_approach_admm_plan）尽量拉回靠近 ADMM 解；
 *      - 认证通过后输出 u_0，并在启用热启动时将序列左移一拍供下周期复用。
 */

#include "alg_mpc.h"

/** @brief 单步双精度 Riccati 递推工作区，离线建缓存时在栈上使用以保证数值精度。 */
typedef struct
{
    double p[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM]; /**< 当前步代价矩阵 P_k */
    double k[ALG_MPC_MAX_CTRL_DIM][ALG_MPC_MAX_STATE_DIM];  /**< 当前步反馈增益 K_k */
    double c1[ALG_MPC_MAX_CTRL_DIM][ALG_MPC_MAX_CTRL_DIM];  /**< 当前步控制 Hessian 逆矩阵 C1_k */
} mpc_riccati_work_t;

/** @brief 可行性认证阶段尝试的候选控制计划来源（按优先级递减）。 */
typedef enum
{
    MPC_PLAN_ADMM = 0,     /**< 首选：直接使用本拍 ADMM 求得的投影输入序列 projected_u */
    MPC_PLAN_SHIFTED = 1,  /**< 一级回退：将上一拍已认证的控制计划左移一拍（末步复用末值） */
    MPC_PLAN_FEEDBACK = 2, /**< 二级回退：以稳态增益 K_∞ 围绕约束盒中心/原点做饱和状态反馈 */
} mpc_plan_e;

/** @brief 候选计划前向推演与修复的执行结果。 */
typedef enum
{
    MPC_PLAN_VALID = 0,      /**< 计划完全满足输入与预测状态盒约束 */
    MPC_PLAN_INFEASIBLE = 1, /**< 存在无法通过单步半平面修复消除的状态约束违背 */
    MPC_PLAN_INVALID = 2,    /**< 计算过程出现 NaN / Inf 等数值异常，需中止认证 */
} mpc_plan_result_e;

/** @brief 输入空间中的线性半平面约束：normal^T * u <= bound。 */
typedef struct
{
    float normal[ALG_MPC_MAX_CTRL_DIM]; /**< 半平面法向量 */
    float bound;                        /**< 右端常数上界 */
} mpc_half_plane_t;

/** @brief 检查 double 数值是否有限且可安全无溢出转换为单精度 float。 */
static bool mpc_fits_float(double value)
{
    return isfinite(value) && fabs(value) <= (double)FLT_MAX;
}

/** @brief 检查上下界数组是否全部有限且满足 lower[i] <= upper[i]。 */
static bool mpc_valid_bounds(const float *lower, const float *upper, int dim)
{
    for (int i = 0; i < dim; ++i)
    {
        if (!isfinite(lower[i]) || !isfinite(upper[i]) || lower[i] > upper[i])
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 校验权重矩阵（Q / P_N / R）的合法性：对称 + 正定或半正定
 * @param mat          行优先方阵 [dim x dim]
 * @param dim          矩阵阶数
 * @param semidefinite true 允许对称半正定（用于 Q / P_N）；false 要求严格对称正定（用于 R）
 * @return true 表示合法；false 表示不对称、含非有限数或存在负特征值
 *
 * 实现采用“对角归一化 + 双精度 Cholesky 分解”：
 * 先按 sqrt(diag) 归一化各行列以消除量纲悬殊带来的病态，再逐列做 Cholesky 检验；
 * 对半正定情形允许零主元（容差 1e-12），并检查零主元对应列余项是否同样为零。
 */
static bool mpc_valid_weight(const float *mat, int dim, bool semidefinite)
{
    double factor[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM];
    double scale[ALG_MPC_MAX_STATE_DIM];
    memset(factor, 0, sizeof(factor));

    for (int i = 0; i < dim; ++i)
    {
        const float diag = mat[i * dim + i];
        if (!isfinite(diag) || diag < 0.0f)
        {
            return false;
        }
        scale[i] = sqrt((double)diag);
    }

    for (int i = 0; i < dim; ++i)
    {
        for (int j = 0; j <= i; ++j)
        {
            const float entry = mat[i * dim + j];
            if (!isfinite(entry) || entry != mat[j * dim + i] ||
                ((scale[i] == 0.0 || scale[j] == 0.0) && entry != 0.0f))
            {
                return false;
            }
            double pivot = (entry == 0.0f) ? 0.0 : ((double)entry / (scale[i] * scale[j]));
            for (int k = 0; k < j; ++k)
            {
                pivot -= factor[i][k] * factor[j][k];
            }
            if (i == j)
            {
                if (semidefinite && fabs(pivot) <= 1e-12)
                {
                    factor[i][i] = 0.0;
                }
                else if (pivot > 0.0)
                {
                    factor[i][i] = sqrt(pivot);
                }
                else
                {
                    return false;
                }
            }
            else if (factor[j][j] != 0.0)
            {
                factor[i][j] = pivot / factor[j][j];
            }
            else if (fabs(pivot) > 1e-12)
            {
                return false;
            }
        }
    }
    return true;
}

/** @brief 查询第 idx 个状态分量是否启用了盒约束。 */
static bool mpc_state_bounded(const ALG_MPC_t *mpc, int idx)
{
    return (mpc->state_mask & (1U << (uint32_t)idx)) != 0U;
}

/** @brief 检查状态向量是否全部落在已启用的状态盒约束 [x_min, x_max] 内。 */
static bool mpc_in_state_box(const ALG_MPC_t *mpc, const float *state)
{
    for (int i = 0; i < mpc->state_dim; ++i)
    {
        if (mpc_state_bounded(mpc, i) && (state[i] < mpc->x_min[i] || state[i] > mpc->x_max[i]))
        {
            return false;
        }
    }
    return true;
}

/** @brief 标记当前求解结果无效，并将输出钳位到距 0 最近的合法输入（防止输出非法指令）。 */
static void mpc_invalidate_result(ALG_MPC_t *mpc)
{
    mpc->converged = false;
    mpc->prediction_valid = false;
    for (int i = 0; i < mpc->control_dim; ++i)
    {
        mpc->out[i] = alg_constrain_f32(0.0f, mpc->u_min[i], mpc->u_max[i]);
    }
}

/** @brief 统一失败出口：清空结果、失效热启动与上拍计划，并返回 false。 */
static bool mpc_fail(ALG_MPC_t *mpc)
{
    mpc_invalidate_result(mpc);
    mpc->seeded = false;
    mpc->previous_plan_valid = false;
    return false;
}

/**
 * @brief 冷启动初始化 ADMM 迭代变量 (z_u, y_u, z_x, y_x)
 * 将投影变量置为靠近 0 的合法盒内点，缩放对偶变量全部清零。
 */
static void mpc_reset_iterates(ALG_MPC_t *mpc)
{
    float init_u[ALG_MPC_MAX_CTRL_DIM] = {0};
    float init_x[ALG_MPC_MAX_STATE_DIM] = {0};

    for (int i = 0; i < mpc->control_dim; ++i)
    {
        init_u[i] = alg_constrain_f32(0.0f, mpc->u_min[i], mpc->u_max[i]);
    }
    for (int i = 0; i < mpc->state_dim; ++i)
    {
        if (mpc_state_bounded(mpc, i))
        {
            init_x[i] = alg_constrain_f32(0.0f, mpc->x_min[i], mpc->x_max[i]);
        }
    }
    for (int step = 0; step < mpc->horizon; ++step)
    {
        memcpy(mpc->projected_u[step], init_u, sizeof(float) * (size_t)mpc->control_dim);
        memset(mpc->dual_u[step], 0, sizeof(float) * (size_t)mpc->control_dim);
        memcpy(mpc->projected_x[step], init_x, sizeof(float) * (size_t)mpc->state_dim);
        memset(mpc->dual_x[step], 0, sizeof(float) * (size_t)mpc->state_dim);
    }
    mpc->seeded = true;
}

/**
 * @brief 执行一步双精度增广离散 Riccati 递推
 *
 * 给定下一拍代价矩阵 P_{k+1}，计算：
 *   H_k  = (R + ρ_u I) + B^T P_{k+1} B       （控制 Hessian）
 *   C1_k = H_k^{-1}                          （利用 nu <= 2 做闭式 LDL^T 求逆）
 *   G_k  = B^T P_{k+1} A                     （耦合梯度项）
 *   K_k  = C1_k * G_k                        （状态反馈增益）
 *   P_k  = (Q + ρ_x I) + A^T P_{k+1} A - G_k^T K_k  （强制对称写入）
 */
static bool mpc_riccati_step(int nx, int nu,
                             const float a[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM],
                             const float b[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_CTRL_DIM],
                             const float q[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM],
                             const float r[ALG_MPC_MAX_CTRL_DIM][ALG_MPC_MAX_CTRL_DIM],
                             double rho_x, double rho_u,
                             const double next_p[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM],
                             mpc_riccati_work_t *work)
{
    double pa[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM];
    double pb[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_CTRL_DIM];
    memset(pa, 0, sizeof(pa));
    memset(pb, 0, sizeof(pb));

    /* 1. 预计算 P_{k+1} * A 与 P_{k+1} * B */
    for (int i = 0; i < nx; ++i)
    {
        for (int k = 0; k < nx; ++k)
        {
            for (int j = 0; j < nx; ++j)
            {
                pa[i][j] += next_p[i][k] * (double)a[k][j];
            }
            for (int j = 0; j < nu; ++j)
            {
                pb[i][j] += next_p[i][k] * (double)b[k][j];
            }
        }
    }

    double hessian[ALG_MPC_MAX_CTRL_DIM][ALG_MPC_MAX_CTRL_DIM];
    double gradient[ALG_MPC_MAX_CTRL_DIM][ALG_MPC_MAX_STATE_DIM];
    memset(gradient, 0, sizeof(gradient));

    /* 2. 组装控制 Hessian H_k = R + ρ_u I + B^T P_{k+1} B 与耦合项 G_k = B^T P_{k+1} A */
    for (int i = 0; i < nu; ++i)
    {
        for (int j = 0; j < nu; ++j)
        {
            hessian[i][j] = (double)r[i][j] + ((i == j) ? rho_u : 0.0);
            for (int k = 0; k < nx; ++k)
            {
                hessian[i][j] += (double)b[k][i] * pb[k][j];
            }
        }
        for (int k = 0; k < nx; ++k)
        {
            for (int j = 0; j < nx; ++j)
            {
                gradient[i][j] += (double)b[k][i] * pa[k][j];
            }
        }
    }

    /* 3. 1x1 或 2x2 对称正定矩阵闭式求逆，得到 C1_k = H_k^{-1} */
    const double h00 = hessian[0][0];
    if (!isfinite(h00) || h00 <= 0.0)
    {
        return false;
    }
    work->c1[0][0] = 1.0 / h00;
    if (nu == 2)
    {
        const double cross = 0.5 * (hessian[0][1] + hessian[1][0]);
        const double ratio = cross / h00;
        const double pivot = hessian[1][1] - ratio * cross;
        if (!isfinite(pivot) || pivot <= 0.0)
        {
            return false;
        }
        work->c1[1][1] = 1.0 / pivot;
        work->c1[0][1] = work->c1[1][0] = -ratio * work->c1[1][1];
        work->c1[0][0] += ratio * ratio * work->c1[1][1];
    }

    /* 4. 计算反馈增益 K_k = C1_k * G_k */
    for (int i = 0; i < nu; ++i)
    {
        for (int j = 0; j < nx; ++j)
        {
            double value = 0.0;
            for (int k = 0; k < nu; ++k)
            {
                value += work->c1[i][k] * gradient[k][j];
            }
            work->k[i][j] = value;
        }
    }

    /* 5. 更新下一（更早）步代价矩阵 P_k，仅算下三角再对称填充 */
    for (int i = 0; i < nx; ++i)
    {
        for (int j = 0; j <= i; ++j)
        {
            double value = (double)q[i][j] + ((i == j) ? rho_x : 0.0);
            for (int k = 0; k < nx; ++k)
            {
                value += (double)a[k][i] * pa[k][j];
            }
            for (int k = 0; k < nu; ++k)
            {
                value -= gradient[k][i] * work->k[k][j];
            }
            if (!mpc_fits_float(value))
            {
                return false;
            }
            work->p[i][j] = work->p[j][i] = value;
        }
    }
    return true;
}

/** @brief 将双精度工作区中的 C1 与 K 校验范围后缩窄存入单精度缓存段。 */
static bool mpc_store_stage(int nx, int nu, const mpc_riccati_work_t *work, ALG_MPC_RiccatiStage_t *stage)
{
    for (int i = 0; i < nu; ++i)
    {
        for (int j = 0; j < nu; ++j)
        {
            const double val = work->c1[i][j];
            if (!mpc_fits_float(val) || (i == j && (float)val <= 0.0f))
            {
                return false;
            }
            stage->c1[i][j] = (float)val;
        }
        for (int j = 0; j < nx; ++j)
        {
            const double val = work->k[i][j];
            if (!mpc_fits_float(val))
            {
                return false;
            }
            stage->k[i][j] = (float)val;
        }
    }
    return true;
}

/**
 * @brief 离线构建一整套 Riccati 缓存（稳态 DARE 解 + 有限时域尾部时变增益）
 * @param split_state false 构建无状态约束缓存（ρ_x = 0）；true 构建带状态约束缓存（ρ_x = ρ）
 * @return true 构建成功；false 表示系统不可镇定/DARE 不收敛或数值溢出
 */
static bool mpc_build_cache(int nx, int nu, int horizon,
                            const float a[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM],
                            const float b[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_CTRL_DIM],
                            const float q[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM],
                            const float r[ALG_MPC_MAX_CTRL_DIM][ALG_MPC_MAX_CTRL_DIM],
                            const float term_p[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM],
                            float rho, bool split_state, ALG_MPC_RiccatiCache_t *cache)
{
    const double rho_x = split_state ? (double)rho : 0.0;
    const double rho_u = (double)rho;
    double next_p[ALG_MPC_MAX_STATE_DIM][ALG_MPC_MAX_STATE_DIM];
    memset(next_p, 0, sizeof(next_p));

    /* 1. 从 P = 0 开始反复迭代 Riccati 方程，直至相对变化 <= 1e-11，求得无限时域稳态解 P_∞ */
    mpc_riccati_work_t work;
    bool converged = false;
    for (uint32_t iter = 0; iter < 32768U; ++iter)
    {
        if (!mpc_riccati_step(nx, nu, a, b, q, r, rho_x, rho_u, next_p, &work))
        {
            return false;
        }
        double change = 0.0;
        double scale = 0.0;
        for (int i = 0; i < nx; ++i)
        {
            for (int j = 0; j < nx; ++j)
            {
                change = fmax(change, fabs(work.p[i][j] - next_p[i][j]));
                scale = fmax(scale, fabs(work.p[i][j]));
                next_p[i][j] = work.p[i][j];
            }
        }
        if (change <= 1e-11 * scale)
        {
            converged = true;
            break;
        }
    }

    /* 2. 用收敛后的 P_∞ 再做一次递推，提取稳态增益 K_∞ 与 C1_∞ */
    if (!converged ||
        !mpc_riccati_step(nx, nu, a, b, q, r, rho_x, rho_u, next_p, &work) ||
        !mpc_store_stage(nx, nu, &work, &cache->steady))
    {
        return false;
    }

    /* 3. 保存 P_∞ 与稳态闭环转置矩阵 C2 = (A - B K_∞)^T，并将反向递推起点置为 P_N + ρ_x I */
    for (int i = 0; i < nx; ++i)
    {
        for (int j = 0; j < nx; ++j)
        {
            cache->p_infinity[i][j] = (float)next_p[i][j];
            double closed_loop = (double)a[j][i];
            for (int k = 0; k < nu; ++k)
            {
                closed_loop -= (double)b[j][k] * work.k[k][i];
            }
            if (!mpc_fits_float(closed_loop))
            {
                return false;
            }
            cache->c2[i][j] = (float)closed_loop;
            next_p[i][j] = (double)term_p[i][j] + ((i == j) ? rho_x : 0.0);
        }
    }

    /*
     * 4. 从终端步 N-1 反向递推到 0：
     *    一旦当前 P_{step+1} 与稳态 P_∞ 的相对误差 <= 1e-8，
     *    说明 0..step 这段前缀已进入稳态区，记录 steady_prefix = step + 1 即可提前结束。
     */
    cache->steady_prefix = 0;
    for (int step = horizon - 1; step >= 0; --step)
    {
        bool at_steady = true;
        for (int i = 0; i < nx; ++i)
        {
            for (int j = 0; j < nx; ++j)
            {
                const double steady = (double)cache->p_infinity[i][j];
                const double scale = fmax(fabs(steady), fabs(next_p[i][j]));
                if (fabs(next_p[i][j] - steady) > 1e-8 * scale)
                {
                    at_steady = false;
                }
            }
        }
        if (at_steady)
        {
            cache->steady_prefix = step + 1;
            break;
        }
        if (!mpc_riccati_step(nx, nu, a, b, q, r, rho_x, rho_u, next_p, &work) ||
            !mpc_store_stage(nx, nu, &work, &cache->stages[step]))
        {
            return false;
        }
        memcpy(next_p, work.p, sizeof(next_p));
    }
    return true;
}

/**
 * @brief ADMM 原始子问题反向递推（求解仿射前馈项 feedforward[0..N-1]）
 *
 * 在固定当前 (z_u, y_u, z_x, y_x) 时，增广拉格朗日关于 (x, u) 的二次项 Hessian 恒定，
 * 已预先分解在 cache 中；本函数只需沿时间反向递推线性伴随向量 p_k：
 *   - 终端初值：p_N = -P_N x_ref + ρ(y_{x,N-1} - z_{x,N-1})（若启用状态约束）
 *   - 控制前馈：ff_k = C1_k * (ρ(y_{u,k} - z_{u,k}) + B^T p_{k+1})
 *   - 伴随递推：稳态段利用 C2 = (A - B K_∞)^T 直接一步更新，非稳态段用 A^T p_{k+1} - K_k^T rhs_k。
 */
static bool mpc_backward(ALG_MPC_t *mpc, const ALG_MPC_RiccatiCache_t *cache,
                         const float *ref_grad, const float *term_grad)
{
    const int nx = mpc->state_dim;
    const int nu = mpc->control_dim;
    const int N = mpc->horizon;
    const bool split_state = (mpc->state_mask != 0U);

    /* 1. 终端伴随向量 p_N */
    float p[ALG_MPC_MAX_STATE_DIM];
    for (int i = 0; i < nx; ++i)
    {
        p[i] = term_grad[i];
        if (split_state)
        {
            p[i] += (mpc->dual_x[N - 1][i] - mpc->projected_x[N - 1][i]) * mpc->rho;
        }
    }
    if (!alg_vec_is_finite(p, nx))
    {
        return false;
    }

    /* 2. 从 step = N-1 反向递推至 0 */
    for (int step = N - 1; step >= 0; --step)
    {
        const bool steady = (step < cache->steady_prefix);
        const ALG_MPC_RiccatiStage_t *stage = steady ? &cache->steady : &cache->stages[step];

        /* 组装控制项线性梯度：input_grad = ρ(y_u - z_u)，rhs = input_grad + B^T p */
        float input_grad[ALG_MPC_MAX_CTRL_DIM];
        float rhs[ALG_MPC_MAX_CTRL_DIM];
        for (int i = 0; i < nu; ++i)
        {
            input_grad[i] = (mpc->dual_u[step][i] - mpc->projected_u[step][i]) * mpc->rho;
            rhs[i] = input_grad[i];
            for (int j = 0; j < nx; ++j)
            {
                rhs[i] += mpc->b[j][i] * p[j];
            }
        }

        /* 前馈项 ff_step = C1 * rhs（前向展开时取负号：u = -K x - ff） */
        for (int i = 0; i < nu; ++i)
        {
            float ff = 0.0f;
            for (int j = 0; j < nu; ++j)
            {
                ff += stage->c1[i][j] * rhs[j];
            }
            mpc->feedforward[step][i] = ff;
        }
        if (!alg_vec_is_finite(mpc->feedforward[step], nu))
        {
            return false;
        }
        if (step == 0)
        {
            break;
        }

        /* 递推上一时刻伴随向量 p_step */
        float previous[ALG_MPC_MAX_STATE_DIM];
        for (int i = 0; i < nx; ++i)
        {
            previous[i] = ref_grad[i];
            if (split_state)
            {
                previous[i] += (mpc->dual_x[step - 1][i] - mpc->projected_x[step - 1][i]) * mpc->rho;
            }
            for (int j = 0; j < nx; ++j)
            {
                previous[i] += (steady ? cache->c2[i][j] : mpc->a[j][i]) * p[j];
            }
            for (int j = 0; j < nu; ++j)
            {
                const float g = steady ? input_grad[j] : rhs[j];
                previous[i] -= stage->k[j][i] * g;
            }
        }
        if (!alg_vec_is_finite(previous, nx))
        {
            return false;
        }
        memcpy(p, previous, sizeof(float) * (size_t)nx);
    }
    return true;
}

/**
 * @brief 单分量 ADMM 盒约束投影与缩放对偶变量更新
 * @param value       原始子问题给出的无约束解分量（u 或 x）
 * @param lower/upper 盒约束上下界
 * @param bounded     该分量是否启用盒约束（未启用时投影为恒等映射）
 * @param projected   [in/out] 投影变量 z
 * @param scaled_dual [in/out] 缩放对偶变量 y = λ / ρ
 * @param primal/dual [in/out] 汇总本轮迭代的 L∞ 原始残差 |v - z| 与对偶残差 ρ|z_new - z_old|
 *
 * @note 启用状态约束时，对原始解采用松弛因子 α = 1.5 的超松弛（over-relaxation）：
 *       v_hat = 1.5 * v - 0.5 * z_old，可显著加速耦合状态/输入盒约束下的 ADMM 收敛。
 */
static bool mpc_project(const ALG_MPC_t *mpc, float value, float lower, float upper, bool bounded,
                        float *projected, float *scaled_dual, float *primal, float *dual)
{
    const float relaxed = (mpc->state_mask == 0U) ? value : (value + 0.5f * (value - *projected));
    const float argument = relaxed + *scaled_dual;
    if (!isfinite(argument))
    {
        return false;
    }
    const float next = bounded ? alg_constrain_f32(argument, lower, upper) : argument;
    const float diff = value - next;
    const float disp = mpc->rho * fabsf(next - *projected);
    if (!isfinite(diff) || !isfinite(disp))
    {
        return false;
    }
    *primal = fmaxf(*primal, fabsf(diff));
    *dual = fmaxf(*dual, disp);
    *projected = next;
    *scaled_dual = argument - next;
    return isfinite(*scaled_dual);
}

/** @brief 离散线性系统单步前向动力学递推：x_next = A * x + B * u。 */
static void mpc_step_dynamics(const ALG_MPC_t *mpc, const float *x, const float *u, float *x_next)
{
    const int nx = mpc->state_dim;
    const int nu = mpc->control_dim;
    for (int i = 0; i < nx; ++i)
    {
        float sum = 0.0f;
        for (int j = 0; j < nx; ++j)
        {
            sum += mpc->a[i][j] * x[j];
        }
        for (int j = 0; j < nu; ++j)
        {
            sum += mpc->b[i][j] * u[j];
        }
        x_next[i] = sum;
    }
}

/**
 * @brief ADMM 前向仿真、盒投影与对偶更新
 *
 * 从当前状态 x_now 出发，按反馈 + 前馈律 u_k = -(K_k x_k + ff_k) 推演 N 步状态轨迹，
 * 并同步对每步的输入 u_k（以及启用状态约束时的下一步状态 x_{k+1}）做盒约束投影与乘子更新。
 */
static bool mpc_forward(ALG_MPC_t *mpc, const ALG_MPC_RiccatiCache_t *cache,
                        float *primal, float *dual)
{
    const int nx = mpc->state_dim;
    const int nu = mpc->control_dim;

    float state[ALG_MPC_MAX_STATE_DIM];
    memcpy(state, mpc->x_now, sizeof(float) * (size_t)nx);

    for (int step = 0; step < mpc->horizon; ++step)
    {
        const ALG_MPC_RiccatiStage_t *stage = (step < cache->steady_prefix)
                                                  ? &cache->steady
                                                  : &cache->stages[step];
        /* 计算无约束原始控制量 u_step = -(K_step * x_step + ff_step) */
        float control[ALG_MPC_MAX_CTRL_DIM];
        for (int i = 0; i < nu; ++i)
        {
            float u = mpc->feedforward[step][i];
            for (int j = 0; j < nx; ++j)
            {
                u += stage->k[i][j] * state[j];
            }
            control[i] = -u;
        }

        /* 推演下一步状态 x_{step+1} = A x_step + B u_step */
        float next_state[ALG_MPC_MAX_STATE_DIM];
        mpc_step_dynamics(mpc, state, control, next_state);
        memcpy(state, next_state, sizeof(float) * (size_t)nx);

        if (!alg_vec_is_finite(control, nu) || !alg_vec_is_finite(state, nx))
        {
            return false;
        }
        /* 对控制输入执行盒约束投影与对偶更新 */
        for (int i = 0; i < nu; ++i)
        {
            if (!mpc_project(mpc, control[i], mpc->u_min[i], mpc->u_max[i], true,
                             &mpc->projected_u[step][i], &mpc->dual_u[step][i], primal, dual))
            {
                return false;
            }
        }
        /* 若启用了状态约束，对下一步状态执行盒约束投影与对偶更新 */
        if (mpc->state_mask != 0U)
        {
            for (int i = 0; i < nx; ++i)
            {
                if (!mpc_project(mpc, state[i], mpc->x_min[i], mpc->x_max[i],
                                 mpc_state_bounded(mpc, i),
                                 &mpc->projected_x[step][i], &mpc->dual_x[step][i], primal, dual))
                {
                    return false;
                }
            }
        }
    }
    return true;
}

/**
 * @brief 单步输入几何可行性修复（在 1D/2D 输入多胞体上寻找距 nominal 最近的合法输入）
 * @param base      无输入时的自由演化状态 A * x_k
 * @param nominal   原候选输入 u_nom（导致 base + B * u_nom 越出状态盒）
 * @param corrected [out] 修复后的合法输入 u_corr
 * @param state_out [out] 修复后的下一步状态 base + B * u_corr
 * @return MPC_PLAN_VALID 找到合法修复；MPC_PLAN_INFEASIBLE 可行集为空；MPC_PLAN_INVALID 数值异常
 *
 * 几何原理：
 *   把输入盒约束 u_min <= u <= u_max 与状态盒约束 x_min <= base + B u <= x_max
 *   统一写成半平面族 n_i^T u <= b_i。因为最优投影点必落在某条有效边界上：
 *   - nu == 1 时直接求各边界交点；
 *   - nu == 2 时把 nominal 正交投影到每条边界直线，再按其余半平面裁剪该直线的可行参数区间 [t_min, t_max]，
 *     取距投影点最近的切向点，并选所有合法候选中欧氏距离最小者。
 *   attempt == 0 先对状态边界向内收缩 8*FLT_EPSILON 的安全裕度防浮点舍入越界；若无解则 attempt == 1 放开至精确边界。
 */
static mpc_plan_result_e mpc_repair_input(const ALG_MPC_t *mpc, const float *base,
                                          const float *nominal, float *corrected, float *state_out)
{
    const int nx = mpc->state_dim;
    const int nu = mpc->control_dim;

    for (int attempt = 0; attempt < 2; ++attempt)
    {
        mpc_half_plane_t planes[2 * (ALG_MPC_MAX_STATE_DIM + ALG_MPC_MAX_CTRL_DIM)];
        int count = 0;

        /* 1. 收集输入盒约束半平面：u_i <= u_max[i] 与 -u_i <= -u_min[i] */
        for (int i = 0; i < nu; ++i)
        {
            mpc_half_plane_t upper = {{0}, mpc->u_max[i]};
            mpc_half_plane_t lower = {{0}, -mpc->u_min[i]};
            upper.normal[i] = 1.0f;
            lower.normal[i] = -1.0f;
            planes[count++] = upper;
            planes[count++] = lower;
        }

        /* 2. 收集已启用状态约束对应的输入空间半平面：x_min - base <= B*u <= x_max - base */
        for (int i = 0; i < nx; ++i)
        {
            if (!mpc_state_bounded(mpc, i))
            {
                continue;
            }
            float lower = mpc->x_min[i] - base[i];
            float upper = mpc->x_max[i] - base[i];
            if (!isfinite(lower) || !isfinite(upper))
            {
                return MPC_PLAN_INVALID;
            }
            if (attempt == 0)
            {
                /* 首轮尝试向内收缩微小浮点裕度，避免乘加舍入使验证时刚好落在盒外 */
                const float margin = 8.0f * FLT_EPSILON *
                                     fmaxf(fabsf(base[i]), fmaxf(fabsf(mpc->x_min[i]), fabsf(mpc->x_max[i])));
                if (lower + margin < upper - margin)
                {
                    lower += margin;
                    upper -= margin;
                }
            }
            mpc_half_plane_t lo = {{0}, -lower};
            mpc_half_plane_t hi = {{0}, upper};
            for (int j = 0; j < nu; ++j)
            {
                lo.normal[j] = -mpc->b[i][j];
                hi.normal[j] = mpc->b[i][j];
            }
            planes[count++] = lo;
            planes[count++] = hi;
        }

        /* 3. 遍历每条半平面边界，求 nominal 在该边界可行段上的最近点，取全局最优 */
        float best_distance = INFINITY;
        for (int i = 0; i < count; ++i)
        {
            const mpc_half_plane_t *edge = &planes[i];
            float candidate[ALG_MPC_MAX_CTRL_DIM];
            memcpy(candidate, nominal, sizeof(float) * (size_t)nu);

            if (nu == 1)
            {
                if (edge->normal[0] == 0.0f)
                {
                    continue;
                }
                candidate[0] = edge->bound / edge->normal[0];
            }
            else
            {
                const float scale = fmaxf(fabsf(edge->normal[0]), fabsf(edge->normal[1]));
                if (scale == 0.0f)
                {
                    continue;
                }
                /* 归一化法向量 (n0, n1)，将 nominal 正交投影到边界直线上 */
                const float n0 = edge->normal[0] / scale;
                const float n1 = edge->normal[1] / scale;
                const float norm = n0 * n0 + n1 * n1;
                const float corr = (edge->bound / scale - n0 * nominal[0] - n1 * nominal[1]) / norm;
                candidate[0] += n0 * corr;
                candidate[1] += n1 * corr;
                if (!alg_vec_is_finite(candidate, nu))
                {
                    return MPC_PLAN_INVALID;
                }

                /* 沿切向量 (-n1, n0) 用其余半平面裁剪可行参数区间 [t_min, t_max] */
                float t_min = -INFINITY;
                float t_max = INFINITY;
                bool feasible_edge = true;
                for (int j = 0; j < count; ++j)
                {
                    if (j == i)
                    {
                        continue;
                    }
                    const mpc_half_plane_t *limit = &planes[j];
                    const float divisor = limit->normal[1] * n0 - limit->normal[0] * n1;
                    const float remainder = limit->bound - limit->normal[0] * candidate[0] -
                                            limit->normal[1] * candidate[1];
                    if (!isfinite(divisor) || !isfinite(remainder))
                    {
                        return MPC_PLAN_INVALID;
                    }
                    if (divisor != 0.0f)
                    {
                        const float bound = remainder / divisor;
                        if (!isfinite(bound))
                        {
                            return MPC_PLAN_INVALID;
                        }
                        if (divisor > 0.0f)
                        {
                            t_max = fminf(t_max, bound);
                        }
                        else
                        {
                            t_min = fmaxf(t_min, bound);
                        }
                    }
                    else if (remainder < 0.0f)
                    {
                        feasible_edge = false;
                        break;
                    }
                }
                if (!feasible_edge || t_min > t_max)
                {
                    continue;
                }
                /* 在可行区间内取最接近 0（即最接近正交投影点）的切向位移 */
                const float tangent = alg_constrain_f32(0.0f, t_min, t_max);
                candidate[0] -= n1 * tangent;
                candidate[1] += n0 * tangent;
            }

            if (!alg_vec_is_finite(candidate, nu))
            {
                return MPC_PLAN_INVALID;
            }

            /* 对候选输入二次钳位到输入盒，并计算距 nominal 的欧氏距离与实际下一步状态 */
            float distance = 0.0f;
            for (int j = 0; j < nu; ++j)
            {
                candidate[j] = alg_constrain_f32(candidate[j], mpc->u_min[j], mpc->u_max[j]);
                distance = hypotf(distance, candidate[j] - nominal[j]);
            }

            float next[ALG_MPC_MAX_STATE_DIM];
            for (int r = 0; r < nx; ++r)
            {
                float s = base[r];
                for (int c = 0; c < nu; ++c)
                {
                    s += mpc->b[r][c] * candidate[c];
                }
                next[r] = s;
            }
            if (!isfinite(distance) || !alg_vec_is_finite(next, nx))
            {
                return MPC_PLAN_INVALID;
            }
            if (distance < best_distance && mpc_in_state_box(mpc, next))
            {
                memcpy(corrected, candidate, sizeof(float) * (size_t)nu);
                memcpy(state_out, next, sizeof(float) * (size_t)nx);
                best_distance = distance;
            }
        }
        if (isfinite(best_distance))
        {
            return MPC_PLAN_VALID;
        }
    }
    return MPC_PLAN_INFEASIBLE;
}

/**
 * @brief 按指定策略（ADMM / 上拍平移 / 稳态反馈）前向推演完整 N 步计划并逐拍验证/修复可行性
 * @note 推演得到的控制序列暂存于 mpc->feedforward[]，对应预测轨迹写入 mpc->prediction[]。
 *       若某步触发了超过 tolerance 的几何修复，则将 mpc->converged 置为 false。
 */
static mpc_plan_result_e mpc_build_plan(ALG_MPC_t *mpc, const ALG_MPC_RiccatiCache_t *cache,
                                        mpc_plan_e plan)
{
    const int nx = mpc->state_dim;
    const int nu = mpc->control_dim;
    const int N = mpc->horizon;

    float state[ALG_MPC_MAX_STATE_DIM];
    float center[ALG_MPC_MAX_STATE_DIM] = {0};
    memcpy(state, mpc->x_now, sizeof(float) * (size_t)nx);

    /* 稳态反馈回退时，若某状态约束盒不包含原点，则以该分量约束盒中点为安全吸引中心 */
    if (plan == MPC_PLAN_FEEDBACK)
    {
        for (int i = 0; i < nx; ++i)
        {
            if (mpc_state_bounded(mpc, i) && (mpc->x_min[i] >= 0.0f || mpc->x_max[i] <= 0.0f))
            {
                center[i] = 0.5f * mpc->x_min[i] + 0.5f * mpc->x_max[i];
            }
        }
    }

    for (int step = 0; step < N; ++step)
    {
        float control[ALG_MPC_MAX_CTRL_DIM];
        if (plan == MPC_PLAN_ADMM)
        {
            memcpy(control, mpc->projected_u[step], sizeof(float) * (size_t)nu);
        }
        else if (plan == MPC_PLAN_SHIFTED)
        {
            const int src = (step + 1 < N) ? (step + 1) : step;
            memcpy(control, mpc->previous_plan[src], sizeof(float) * (size_t)nu);
        }
        else
        {
            /* 稳态 LQR 状态反馈：u = K_∞ * (center - x)，并钳位到输入盒 */
            for (int i = 0; i < nu; ++i)
            {
                float u = 0.0f;
                for (int j = 0; j < nx; ++j)
                {
                    u += cache->steady.k[i][j] * (center[j] - state[j]);
                }
                control[i] = u;
            }
            if (!alg_vec_is_finite(control, nu))
            {
                return MPC_PLAN_INVALID;
            }
            for (int i = 0; i < nu; ++i)
            {
                control[i] = alg_constrain_f32(control[i], mpc->u_min[i], mpc->u_max[i]);
            }
        }

        /* 同时保留自由演化项 base = A x_k，便于越界时直接交给 mpc_repair_input 修复 */
        float base[ALG_MPC_MAX_STATE_DIM];
        for (int i = 0; i < nx; ++i)
        {
            float s = 0.0f;
            for (int j = 0; j < nx; ++j)
            {
                s += mpc->a[i][j] * state[j];
            }
            base[i] = s;
            for (int j = 0; j < nu; ++j)
            {
                s += mpc->b[i][j] * control[j];
            }
            state[i] = s;
        }
        if (!alg_vec_is_finite(state, nx))
        {
            return MPC_PLAN_INVALID;
        }

        /* 若预测状态越出状态盒，立即尝试单步几何修复 */
        if (!mpc_in_state_box(mpc, state))
        {
            float nominal[ALG_MPC_MAX_CTRL_DIM];
            memcpy(nominal, control, sizeof(float) * (size_t)nu);
            const mpc_plan_result_e repair = mpc_repair_input(mpc, base, nominal, control, state);
            if (repair != MPC_PLAN_VALID)
            {
                return repair;
            }
            for (int i = 0; i < nu; ++i)
            {
                if (fabsf(control[i] - nominal[i]) > mpc->tolerance)
                {
                    mpc->converged = false;
                }
            }
        }

        memcpy(mpc->feedforward[step], control, sizeof(float) * (size_t)nu);
        memcpy(mpc->prediction[step], state, sizeof(float) * (size_t)nx);
    }
    return MPC_PLAN_VALID;
}

/** @brief 按混合比例 fraction ∈ [0, 1] 对安全回退计划与 ADMM 计划做线性凸组合并钳位。 */
static void mpc_blend_input(const ALG_MPC_t *mpc, int step, float fraction, float *out_u)
{
    for (int i = 0; i < mpc->control_dim; ++i)
    {
        const float u = mpc->feedforward[step][i] +
                        (mpc->projected_u[step][i] - mpc->feedforward[step][i]) * fraction;
        out_u[i] = alg_constrain_f32(u, mpc->u_min[i], mpc->u_max[i]);
    }
}

/**
 * @brief 凸混合逼近：当触发回退计划时，在“安全回退计划”与“ADMM 计划”之间做最大可行步长搜索
 *
 * 利用线性系统动力学与盒约束的凸性：
 *   1. 推演差值轨迹 Δx_k = x_admm,k - x_safe,k，解析求出不触碰任何状态边界的最大混合比例 fraction；
 *   2. 乘以 0.99999 安全系数并做至多 3 次折半验证，确保实际单精度前向仿真严格留在状态盒内，
 *      从而在保证绝对安全的前提下尽量贴近 ADMM 的最优控制目标。
 */
static bool mpc_approach_admm_plan(ALG_MPC_t *mpc)
{
    const int nx = mpc->state_dim;
    const int nu = mpc->control_dim;
    const int N = mpc->horizon;

    float fraction = 1.0f;
    float diff[ALG_MPC_MAX_STATE_DIM] = {0};

    /* 1. 沿差值轨迹解析计算最大可行混合比例 fraction */
    for (int step = 0; step < N; ++step)
    {
        float delta[ALG_MPC_MAX_CTRL_DIM];
        for (int i = 0; i < nu; ++i)
        {
            delta[i] = mpc->projected_u[step][i] - mpc->feedforward[step][i];
        }
        float next_diff[ALG_MPC_MAX_STATE_DIM];
        mpc_step_dynamics(mpc, diff, delta, next_diff);
        memcpy(diff, next_diff, sizeof(float) * (size_t)nx);
        if (!alg_vec_is_finite(diff, nx))
        {
            return false;
        }
        for (int i = 0; i < nx; ++i)
        {
            if (!mpc_state_bounded(mpc, i) || diff[i] == 0.0f)
            {
                continue;
            }
            const float base = mpc->prediction[step][i];
            const float change = diff[i];
            const float proposed = base + fraction * change;
            if (!isfinite(proposed))
            {
                return false;
            }
            if (proposed < mpc->x_min[i] || proposed > mpc->x_max[i])
            {
                const float boundary = (change > 0.0f) ? mpc->x_max[i] : mpc->x_min[i];
                fraction = fmaxf(0.0f, (boundary - base) / change);
            }
        }
    }

    /* 2. 实际前向复验混合计划，必要时折半收缩，通过后写回 feedforward 与 prediction */
    fraction *= 0.99999f;
    for (int attempt = 0; attempt < 3 && fraction > 0.0f; ++attempt)
    {
        float state[ALG_MPC_MAX_STATE_DIM];
        memcpy(state, mpc->x_now, sizeof(float) * (size_t)nx);
        bool feasible = true;

        for (int step = 0; step < N; ++step)
        {
            float blended[ALG_MPC_MAX_CTRL_DIM];
            float next_state[ALG_MPC_MAX_STATE_DIM];
            mpc_blend_input(mpc, step, fraction, blended);
            mpc_step_dynamics(mpc, state, blended, next_state);
            memcpy(state, next_state, sizeof(float) * (size_t)nx);
            if (!alg_vec_is_finite(state, nx))
            {
                return false;
            }
            if (!mpc_in_state_box(mpc, state))
            {
                feasible = false;
                break;
            }
        }
        if (feasible)
        {
            memcpy(state, mpc->x_now, sizeof(float) * (size_t)nx);
            for (int step = 0; step < N; ++step)
            {
                float next_state[ALG_MPC_MAX_STATE_DIM];
                mpc_blend_input(mpc, step, fraction, mpc->feedforward[step]);
                mpc_step_dynamics(mpc, state, mpc->feedforward[step], next_state);
                memcpy(state, next_state, sizeof(float) * (size_t)nx);
                memcpy(mpc->prediction[step], state, sizeof(float) * (size_t)nx);
            }
            break;
        }
        fraction *= 0.5f;
    }
    return true;
}

/**
 * @brief 三级可行性认证与回退调度器
 *
 * 依次尝试：
 *   1. ADMM 投影计划（含单步几何修复）；
 *   2. 上拍可行计划左移一拍（若 previous_plan_valid 为真）；
 *   3. 稳态 LQR 反馈回退计划。
 * 若触发了回退（步骤 2 或 3），再调用 mpc_approach_admm_plan 向 ADMM 解凸混合逼近。
 * 最终将认证通过的控制/状态序列同步回 projected_u、projected_x 与 previous_plan。
 */
static bool mpc_certify_prediction(ALG_MPC_t *mpc, const ALG_MPC_RiccatiCache_t *cache)
{
    mpc_plan_result_e result = mpc_build_plan(mpc, cache, MPC_PLAN_ADMM);
    const bool repaired_plan = (result == MPC_PLAN_INFEASIBLE);
    if (result == MPC_PLAN_INFEASIBLE && mpc->previous_plan_valid)
    {
        mpc->converged = false;
        result = mpc_build_plan(mpc, cache, MPC_PLAN_SHIFTED);
    }
    if (result == MPC_PLAN_INFEASIBLE)
    {
        mpc->converged = false;
        result = mpc_build_plan(mpc, cache, MPC_PLAN_FEEDBACK);
    }
    if (result != MPC_PLAN_VALID)
    {
        return false;
    }
    if (repaired_plan && !mpc_approach_admm_plan(mpc))
    {
        return false;
    }
    for (int step = 0; step < mpc->horizon; ++step)
    {
        memcpy(mpc->projected_u[step], mpc->feedforward[step], sizeof(float) * (size_t)mpc->control_dim);
        memcpy(mpc->projected_x[step], mpc->prediction[step], sizeof(float) * (size_t)mpc->state_dim);
        memcpy(mpc->previous_plan[step], mpc->feedforward[step], sizeof(float) * (size_t)mpc->control_dim);
    }
    mpc->previous_plan_valid = true;
    return true;
}

/**
 * @brief 初始化 MPC 实例并离线构建双套 Riccati 缓存
 * @note  会在栈上占用约 1.3 KB 双精度临时工作区用于 DARE 求解，仅在初始化阶段执行一次。
 */
bool ALG_MPC_Init(ALG_MPC_t *mpc, const ALG_MPC_Config_t *cfg)
{
    /* 1. 指针、维度与参数合法性检查（含权重矩阵对称/正定性 Cholesky 校验） */
    if (mpc == NULL || cfg == NULL ||
        cfg->a == NULL || cfg->b == NULL || cfg->q == NULL || cfg->r == NULL ||
        cfg->terminal_weight == NULL || cfg->u_min == NULL || cfg->u_max == NULL)
    {
        return false;
    }

    const int nx = cfg->state_dim;
    const int nu = cfg->control_dim;
    const int N = cfg->horizon;

    if (nx < 1 || nx > ALG_MPC_MAX_STATE_DIM ||
        nu < 1 || nu > ALG_MPC_MAX_CTRL_DIM ||
        N < 1 || N > ALG_MPC_MAX_HORIZON)
    {
        return false;
    }

    if (!alg_vec_is_finite(cfg->a, nx * nx) ||
        !alg_vec_is_finite(cfg->b, nx * nu) ||
        !mpc_valid_bounds(cfg->u_min, cfg->u_max, nu) ||
        !isfinite(cfg->rho) || cfg->rho <= 0.0f ||
        !isfinite(cfg->tolerance) || cfg->tolerance <= 0.0f ||
        cfg->max_iterations == 0U || cfg->max_iterations > ALG_MPC_MAX_ITERATIONS ||
        !mpc_valid_weight(cfg->q, nx, true) ||
        !mpc_valid_weight(cfg->terminal_weight, nx, true) ||
        !mpc_valid_weight(cfg->r, nu, false))
    {
        return false;
    }

    /* 2. 清空实例并拷贝系统矩阵、权重矩阵与输入上下界 */
    memset(mpc, 0, sizeof(*mpc));
    mpc->state_dim = nx;
    mpc->control_dim = nu;
    mpc->horizon = N;

    float r_mat[ALG_MPC_MAX_CTRL_DIM][ALG_MPC_MAX_CTRL_DIM];
    memset(r_mat, 0, sizeof(r_mat));

    for (int i = 0; i < nx; ++i)
    {
        for (int j = 0; j < nx; ++j)
        {
            mpc->a[i][j] = cfg->a[i * nx + j];
            mpc->q[i][j] = cfg->q[i * nx + j];
            mpc->p[i][j] = cfg->terminal_weight[i * nx + j];
        }
        for (int j = 0; j < nu; ++j)
        {
            mpc->b[i][j] = cfg->b[i * nu + j];
        }
    }
    for (int i = 0; i < nu; ++i)
    {
        for (int j = 0; j < nu; ++j)
        {
            r_mat[i][j] = cfg->r[i * nu + j];
        }
        mpc->u_min[i] = cfg->u_min[i];
        mpc->u_max[i] = cfg->u_max[i];
    }

    /* 3. 离线预计算双套 Riccati 缓存：cache[0] 无状态约束，cache[1] 有状态约束 */
    if (!mpc_build_cache(nx, nu, N, mpc->a, mpc->b, mpc->q, r_mat, mpc->p, cfg->rho, false, &mpc->cache[0]) ||
        !mpc_build_cache(nx, nu, N, mpc->a, mpc->b, mpc->q, r_mat, mpc->p, cfg->rho, true, &mpc->cache[1]))
    {
        mpc->initialized = false;
        return false;
    }

    /* 4. 写入求解器超参数并初始化运行状态 */
    mpc->state_mask = 0U;
    mpc->rho = cfg->rho;
    mpc->tolerance = cfg->tolerance;
    mpc->iteration_limit = cfg->max_iterations;
    mpc->warm_start = cfg->warm_start;
    mpc->initialized = true;
    ALG_MPC_ResetWarmStart(mpc);
    return true;
}

/** @brief 在线更新输入盒约束，并重置热启动以防旧对偶/投影值落在新盒外。 */
bool ALG_MPC_SetInputBounds(ALG_MPC_t *mpc, const float *u_min, const float *u_max)
{
    if (mpc == NULL || !mpc->initialized || u_min == NULL || u_max == NULL ||
        !mpc_valid_bounds(u_min, u_max, mpc->control_dim))
    {
        return false;
    }
    memcpy(mpc->u_min, u_min, sizeof(float) * (size_t)mpc->control_dim);
    memcpy(mpc->u_max, u_max, sizeof(float) * (size_t)mpc->control_dim);
    ALG_MPC_ResetWarmStart(mpc);
    return true;
}

/** @brief 在线更新状态盒约束及掩码，并重置热启动（切换掩码会在 cache[0]/cache[1] 间无缝切换）。 */
bool ALG_MPC_SetStateBounds(ALG_MPC_t *mpc, const float *x_min, const float *x_max, uint32_t mask)
{
    if (mpc == NULL || !mpc->initialized || x_min == NULL || x_max == NULL)
    {
        return false;
    }
    const uint32_t all_states = (1U << (uint32_t)mpc->state_dim) - 1U;
    if ((mask & ~all_states) != 0U || !mpc_valid_bounds(x_min, x_max, mpc->state_dim))
    {
        return false;
    }
    memcpy(mpc->x_min, x_min, sizeof(float) * (size_t)mpc->state_dim);
    memcpy(mpc->x_max, x_max, sizeof(float) * (size_t)mpc->state_dim);
    mpc->state_mask = mask;
    ALG_MPC_ResetWarmStart(mpc);
    return true;
}

/** @brief 写入当前测量/估计状态 x_0。 */
void ALG_MPC_SetNow(ALG_MPC_t *mpc, const float *x_now)
{
    if (mpc == NULL || !mpc->initialized || x_now == NULL)
    {
        return;
    }
    memcpy(mpc->x_now, x_now, sizeof(float) * (size_t)mpc->state_dim);
}

/** @brief 写入期望参考状态 x_ref。 */
void ALG_MPC_SetRef(ALG_MPC_t *mpc, const float *x_ref)
{
    if (mpc == NULL || !mpc->initialized || x_ref == NULL)
    {
        return;
    }
    memcpy(mpc->x_ref, x_ref, sizeof(float) * (size_t)mpc->state_dim);
}

/** @brief 重置热启动与上拍计划，并将当前输出安全归位。 */
void ALG_MPC_ResetWarmStart(ALG_MPC_t *mpc)
{
    if (mpc == NULL)
    {
        return;
    }
    mpc_invalidate_result(mpc);
    mpc->iterations = 0U;
    mpc->seeded = false;
    mpc->previous_plan_valid = false;
}

/**
 * @brief 执行一拍在线 MPC 求解（ADMM 迭代 + 可行性认证 + 热启动移位）
 */
bool ALG_MPC_Calculate(ALG_MPC_t *mpc)
{
    if (mpc == NULL)
    {
        return false;
    }

    mpc->converged = false;
    mpc->prediction_valid = false;
    mpc->iterations = 0U;

    const int nx = mpc->state_dim;
    const int nu = mpc->control_dim;
    const int N = mpc->horizon;

    /* 1. 入口安全检查：防止未初始化或 NaN/Inf 输入污染求解器 */
    if (!mpc->initialized ||
        !alg_vec_is_finite(mpc->x_now, nx) ||
        !alg_vec_is_finite(mpc->x_ref, nx))
    {
        return mpc_fail(mpc);
    }

    /* 2. 预计算参考跟踪线性梯度：ref_grad = -Q * x_ref，term_grad = -P_N * x_ref */
    float ref_grad[ALG_MPC_MAX_STATE_DIM];
    float term_grad[ALG_MPC_MAX_STATE_DIM];
    for (int i = 0; i < nx; ++i)
    {
        float rq = 0.0f;
        float rp = 0.0f;
        for (int j = 0; j < nx; ++j)
        {
            rq += mpc->q[i][j] * mpc->x_ref[j];
            rp += mpc->p[i][j] * mpc->x_ref[j];
        }
        ref_grad[i] = -rq;
        term_grad[i] = -rp;
    }
    if (!alg_vec_is_finite(ref_grad, nx) || !alg_vec_is_finite(term_grad, nx))
    {
        return mpc_fail(mpc);
    }

    /* 3. 若未开启热启动或尚未播种，执行冷启动初始化 */
    if (!mpc->warm_start || !mpc->seeded)
    {
        mpc_reset_iterates(mpc);
    }

    /* 4. 根据当前是否启用状态约束选择对应 Riccati 缓存，执行 ADMM 主循环 */
    const ALG_MPC_RiccatiCache_t *cache = &mpc->cache[(mpc->state_mask == 0U) ? 0 : 1];
    while (mpc->iterations < mpc->iteration_limit)
    {
        float primal = 0.0f;
        float dual = 0.0f;
        if (!mpc_backward(mpc, cache, ref_grad, term_grad) ||
            !mpc_forward(mpc, cache, &primal, &dual))
        {
            return mpc_fail(mpc);
        }
        mpc->iterations++;
        if (primal <= mpc->tolerance && dual <= mpc->tolerance)
        {
            mpc->converged = true;
            break;
        }
    }

    /* 5. 对 ADMM 结果执行严格可行性认证与必要回退 */
    if (!mpc_certify_prediction(mpc, cache))
    {
        return mpc_fail(mpc);
    }

    /* 6. 滚动时域控制：仅取第 0 步控制量作为本周期输出 */
    memcpy(mpc->out, mpc->projected_u[0], sizeof(float) * (size_t)nu);
    mpc->prediction_valid = true;

    /* 7. 热启动左移一拍：将 [1..N-1] 移至 [0..N-2]，末步 [N-1] 自然保持复用 */
    if (mpc->warm_start)
    {
        for (int step = 0; step + 1 < N; ++step)
        {
            memcpy(mpc->projected_u[step], mpc->projected_u[step + 1], sizeof(float) * (size_t)nu);
            memcpy(mpc->dual_u[step], mpc->dual_u[step + 1], sizeof(float) * (size_t)nu);
            memcpy(mpc->projected_x[step], mpc->projected_x[step + 1], sizeof(float) * (size_t)nx);
            memcpy(mpc->dual_x[step], mpc->dual_x[step + 1], sizeof(float) * (size_t)nx);
        }
    }
    return true;
}

/** @brief 读取最近一次成功求解的第 step 步预测状态（step = 1..horizon）。 */
bool ALG_MPC_GetPredictedState(const ALG_MPC_t *mpc, int step, float *state_out)
{
    if (mpc == NULL || state_out == NULL || !mpc->prediction_valid ||
        step < 1 || step > mpc->horizon)
    {
        return false;
    }
    memcpy(state_out, mpc->prediction[step - 1], sizeof(float) * (size_t)mpc->state_dim);
    return true;
}
