/**
 * @file alg_mpc.cpp
 * @brief 定长线性 MPC：缓存 Riccati 递推 + 状态/输入盒约束 ADMM 实现（纯 C++20）
 */

#include "alg_mpc.hpp"
#include "alg_common.hpp"

#include <cmath>
#include <limits>

namespace alg {

/**
 * @brief 检查双精度标量是否有限且不超出 float32 表示范围
 */
bool Mpc::fitsFloat(double value)
{
    return std::isfinite(value) && std::fabs(value) <= static_cast<double>(std::numeric_limits<float>::max());
}

/**
 * @brief 校验上下界向量全部有限且满足 lower[i] <= upper[i]
 */
bool Mpc::validBounds(const float *lower, const float *upper, int dim)
{
    for (int i = 0; i < dim; ++i)
    {
        if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i] > upper[i])
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 通过对角缩放后的双精度 Cholesky 分解校验权重矩阵对称正定（或半正定）
 * @param mat          行主序 dim × dim 权重矩阵
 * @param dim          矩阵维度
 * @param semidefinite true 允许半正定（如 Q/P），false 要求严格正定（如 R）
 */
bool Mpc::validWeight(const float *mat, int dim, bool semidefinite)
{
    std::array<std::array<double, kMaxStateDim>, kMaxStateDim> factor{};
    std::array<double, kMaxStateDim> scale{};

    for (int i = 0; i < dim; ++i)
    {
        const float diag = mat[i * dim + i];
        if (!std::isfinite(diag) || diag < 0.0f)
        {
            return false;
        }
        scale[static_cast<size_t>(i)] = std::sqrt(static_cast<double>(diag));
    }

    for (int i = 0; i < dim; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j <= i; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            const float entry = mat[i * dim + j];
            if (!std::isfinite(entry) || entry != mat[j * dim + i] ||
                ((scale[ii] == 0.0 || scale[jj] == 0.0) && entry != 0.0f))
            {
                return false;
            }
            double pivot = (entry == 0.0f) ? 0.0 : (static_cast<double>(entry) / (scale[ii] * scale[jj]));
            for (int k = 0; k < j; ++k)
            {
                const auto kk = static_cast<size_t>(k);
                pivot -= factor[ii][kk] * factor[jj][kk];
            }
            if (i == j)
            {
                if (semidefinite && std::fabs(pivot) <= 1e-12)
                {
                    factor[ii][ii] = 0.0;
                }
                else if (pivot > 0.0)
                {
                    factor[ii][ii] = std::sqrt(pivot);
                }
                else
                {
                    return false;
                }
            }
            else if (factor[jj][jj] != 0.0)
            {
                factor[ii][jj] = pivot / factor[jj][jj];
            }
            else if (std::fabs(pivot) > 1e-12)
            {
                return false;
            }
        }
    }
    return true;
}

/**
 * @brief 查询第 idx 维状态是否启用了盒式约束
 */
bool Mpc::stateBounded(int idx) const
{
    return (state_mask_ & (1U << static_cast<uint32_t>(idx))) != 0U;
}

/**
 * @brief 检查给定状态向量是否满足所有已启用的状态盒式约束
 */
bool Mpc::inStateBox(const float *state) const
{
    for (int i = 0; i < state_dim_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        if (stateBounded(i) && (state[i] < x_min_[ii] || state[i] > x_max_[ii]))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 使当前求解结果失效并将控制输出安全置零（限幅在 [u_min, u_max] 内）
 */
void Mpc::invalidateResult()
{
    converged_ = false;
    prediction_valid_ = false;
    for (int i = 0; i < control_dim_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        out_[ii] = constrain(0.0f, u_min_[ii], u_max_[ii]);
    }
}

/**
 * @brief 求解异常时的统一兜底：清空结果并关闭热启动缓存
 */
bool Mpc::fail()
{
    invalidateResult();
    seeded_ = false;
    previous_plan_valid_ = false;
    return false;
}

/**
 * @brief 初始化 ADMM 的投影变量 (z_u, z_x) 与缩放对偶变量 (y_u, y_x)
 */
void Mpc::resetIterates()
{
    CtrlVec init_u{};
    StateVec init_x{};

    for (int i = 0; i < control_dim_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        init_u[ii] = constrain(0.0f, u_min_[ii], u_max_[ii]);
    }
    for (int i = 0; i < state_dim_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        if (stateBounded(i))
        {
            init_x[ii] = constrain(0.0f, x_min_[ii], x_max_[ii]);
        }
    }
    for (int step = 0; step < horizon_; ++step)
    {
        const auto s = static_cast<size_t>(step);
        projected_u_[s] = init_u;
        dual_u_[s].fill(0.0f);
        projected_x_[s] = init_x;
        dual_x_[s].fill(0.0f);
    }
    seeded_ = true;
}

/**
 * @brief 单步双精度离散代数 Riccati 递推（含 ADMM 二次正则项 rho_x*I 与 rho_u*I）
 *
 * 计算：
 *   H = R + rho_u*I + B^T * P_{k+1} * B，c1 = H^{-1}
 *   K = H^{-1} * B^T * P_{k+1} * A
 *   P_k = Q + rho_x*I + A^T * P_{k+1} * A - (B^T * P_{k+1} * A)^T * K
 */
bool Mpc::riccatiStep(int nx, int nu,
                      const StateMat &a, const InputMat &b,
                      const StateMat &q, const CtrlMat &r,
                      double rho_x, double rho_u,
                      const std::array<std::array<double, kMaxStateDim>, kMaxStateDim> &next_p,
                      RiccatiWork &work)
{
    std::array<std::array<double, kMaxStateDim>, kMaxStateDim> pa{};
    std::array<std::array<double, kMaxCtrlDim>, kMaxStateDim> pb{};

    for (int i = 0; i < nx; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int k = 0; k < nx; ++k)
        {
            const auto kk = static_cast<size_t>(k);
            for (int j = 0; j < nx; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                pa[ii][jj] += next_p[ii][kk] * static_cast<double>(a[kk][jj]);
            }
            for (int j = 0; j < nu; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                pb[ii][jj] += next_p[ii][kk] * static_cast<double>(b[kk][jj]);
            }
        }
    }

    std::array<std::array<double, kMaxCtrlDim>, kMaxCtrlDim> hessian{};
    std::array<std::array<double, kMaxStateDim>, kMaxCtrlDim> gradient{};

    for (int i = 0; i < nu; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j < nu; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            hessian[ii][jj] = static_cast<double>(r[ii][jj]) + ((i == j) ? rho_u : 0.0);
            for (int k = 0; k < nx; ++k)
            {
                const auto kk = static_cast<size_t>(k);
                hessian[ii][jj] += static_cast<double>(b[kk][ii]) * pb[kk][jj];
            }
        }
        for (int k = 0; k < nx; ++k)
        {
            const auto kk = static_cast<size_t>(k);
            for (int j = 0; j < nx; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                gradient[ii][jj] += static_cast<double>(b[kk][ii]) * pa[kk][jj];
            }
        }
    }

    /* 解析求逆 H^{-1}（支持 1 维标量与 2 维对称正定矩阵 Schur 补求逆） */
    const double h00 = hessian[0][0];
    if (!std::isfinite(h00) || h00 <= 0.0)
    {
        return false;
    }
    work.c1[0][0] = 1.0 / h00;
    if (nu == 2)
    {
        const double cross = 0.5 * (hessian[0][1] + hessian[1][0]);
        const double ratio = cross / h00;
        const double pivot = hessian[1][1] - ratio * cross;
        if (!std::isfinite(pivot) || pivot <= 0.0)
        {
            return false;
        }
        work.c1[1][1] = 1.0 / pivot;
        work.c1[0][1] = work.c1[1][0] = -ratio * work.c1[1][1];
        work.c1[0][0] += ratio * ratio * work.c1[1][1];
    }

    for (int i = 0; i < nu; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j < nx; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            double value = 0.0;
            for (int k = 0; k < nu; ++k)
            {
                const auto kk = static_cast<size_t>(k);
                value += work.c1[ii][kk] * gradient[kk][jj];
            }
            work.k[ii][jj] = value;
        }
    }

    for (int i = 0; i < nx; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j <= i; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            double value = static_cast<double>(q[ii][jj]) + ((i == j) ? rho_x : 0.0);
            for (int k = 0; k < nx; ++k)
            {
                const auto kk = static_cast<size_t>(k);
                value += static_cast<double>(a[kk][ii]) * pa[kk][jj];
            }
            for (int k = 0; k < nu; ++k)
            {
                const auto kk = static_cast<size_t>(k);
                value -= gradient[kk][ii] * work.k[kk][jj];
            }
            if (!fitsFloat(value))
            {
                return false;
            }
            work.p[ii][jj] = work.p[jj][ii] = value;
        }
    }
    return true;
}

/**
 * @brief 将双精度 Riccati 单步结果 (H^{-1}, K) 校验并压缩存入 float32 缓存阶段
 */
bool Mpc::storeStage(int nx, int nu, const RiccatiWork &work, RiccatiStage &stage)
{
    for (int i = 0; i < nu; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j < nu; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            const double val = work.c1[ii][jj];
            if (!fitsFloat(val) || (i == j && static_cast<float>(val) <= 0.0f))
            {
                return false;
            }
            stage.c1[ii][jj] = static_cast<float>(val);
        }
        for (int j = 0; j < nx; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            const double val = work.k[ii][jj];
            if (!fitsFloat(val))
            {
                return false;
            }
            stage.k[ii][jj] = static_cast<float>(val);
        }
    }
    return true;
}

/**
 * @brief 离线预计算有限时域 Riccati 缓存：先迭代求稳态解 P_inf，再从终端权重反向递推并复用稳态前缀
 * @param split_state 是否对状态引入 ADMM 分裂正则项（cache_[0] 仅输入约束，cache_[1] 含状态约束）
 */
bool Mpc::buildCache(int nx, int nu, int horizon,
                     const StateMat &a, const InputMat &b,
                     const StateMat &q, const CtrlMat &r,
                     const StateMat &term_p,
                     float rho, bool split_state, RiccatiCache &cache)
{
    const double rho_x = split_state ? static_cast<double>(rho) : 0.0;
    const double rho_u = static_cast<double>(rho);
    std::array<std::array<double, kMaxStateDim>, kMaxStateDim> next_p{};

    /* 1. 迭代求解 DARE 稳态解 P_inf、稳态反馈增益与稳态闭环转移矩阵 (A - B*K)^T */
    RiccatiWork work{};
    bool converged = false;
    for (uint32_t iter = 0; iter < 32768U; ++iter)
    {
        if (!riccatiStep(nx, nu, a, b, q, r, rho_x, rho_u, next_p, work))
        {
            return false;
        }
        double change = 0.0;
        double scale = 0.0;
        for (int i = 0; i < nx; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            for (int j = 0; j < nx; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                change = std::fmax(change, std::fabs(work.p[ii][jj] - next_p[ii][jj]));
                scale = std::fmax(scale, std::fabs(work.p[ii][jj]));
                next_p[ii][jj] = work.p[ii][jj];
            }
        }
        if (change <= 1e-11 * scale)
        {
            converged = true;
            break;
        }
    }

    if (!converged ||
        !riccatiStep(nx, nu, a, b, q, r, rho_x, rho_u, next_p, work) ||
        !storeStage(nx, nu, work, cache.steady))
    {
        return false;
    }

    for (int i = 0; i < nx; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j < nx; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            cache.p_infinity[ii][jj] = static_cast<float>(next_p[ii][jj]);
            double closed_loop = static_cast<double>(a[jj][ii]);
            for (int k = 0; k < nu; ++k)
            {
                const auto kk = static_cast<size_t>(k);
                closed_loop -= static_cast<double>(b[jj][kk]) * work.k[kk][ii];
            }
            if (!fitsFloat(closed_loop))
            {
                return false;
            }
            cache.c2[ii][jj] = static_cast<float>(closed_loop);
            next_p[ii][jj] = static_cast<double>(term_p[ii][jj]) + ((i == j) ? rho_x : 0.0);
        }
    }

    /* 2. 从终端代价 P_N 反向递推时变 Riccati 增益；一旦逼近 P_inf 即记录稳态前缀提前结束 */
    cache.steady_prefix = 0;
    for (int step = horizon - 1; step >= 0; --step)
    {
        bool at_steady = true;
        for (int i = 0; i < nx; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            for (int j = 0; j < nx; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                const double steady = static_cast<double>(cache.p_infinity[ii][jj]);
                const double scale = std::fmax(std::fabs(steady), std::fabs(next_p[ii][jj]));
                if (std::fabs(next_p[ii][jj] - steady) > 1e-8 * scale)
                {
                    at_steady = false;
                }
            }
        }
        if (at_steady)
        {
            cache.steady_prefix = step + 1;
            break;
        }
        if (!riccatiStep(nx, nu, a, b, q, r, rho_x, rho_u, next_p, work) ||
            !storeStage(nx, nu, work, cache.stages[static_cast<size_t>(step)]))
        {
            return false;
        }
        next_p = work.p;
    }
    return true;
}

/**
 * @brief ADMM 线性子问题的反向扫描（Backward Riccati Sweep）：由终端向前递推协态向量 p 与前馈项 d_k
 */
bool Mpc::backward(const RiccatiCache &cache, const StateVec &ref_grad, const StateVec &term_grad)
{
    const int nx = state_dim_;
    const int nu = control_dim_;
    const int N = horizon_;
    const bool split_state = (state_mask_ != 0U);

    StateVec p{};
    for (int i = 0; i < nx; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        p[ii] = term_grad[ii];
        if (split_state)
        {
            const auto last = static_cast<size_t>(N - 1);
            p[ii] += (dual_x_[last][ii] - projected_x_[last][ii]) * rho_;
        }
    }
    if (!vecIsFinite(p.data(), nx))
    {
        return false;
    }

    for (int step = N - 1; step >= 0; --step)
    {
        const auto s = static_cast<size_t>(step);
        const bool steady = (step < cache.steady_prefix);
        const RiccatiStage &stage = steady ? cache.steady : cache.stages[s];

        CtrlVec input_grad{};
        CtrlVec rhs{};
        for (int i = 0; i < nu; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            input_grad[ii] = (dual_u_[s][ii] - projected_u_[s][ii]) * rho_;
            rhs[ii] = input_grad[ii];
            for (int j = 0; j < nx; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                rhs[ii] += b_[jj][ii] * p[jj];
            }
        }

        for (int i = 0; i < nu; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            float ff = 0.0f;
            for (int j = 0; j < nu; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                ff += stage.c1[ii][jj] * rhs[jj];
            }
            feedforward_[s][ii] = ff;
        }
        if (!vecIsFinite(feedforward_[s].data(), nu))
        {
            return false;
        }
        if (step == 0)
        {
            break;
        }

        StateVec previous{};
        const auto prev_step = static_cast<size_t>(step - 1);
        for (int i = 0; i < nx; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            previous[ii] = ref_grad[ii];
            if (split_state)
            {
                previous[ii] += (dual_x_[prev_step][ii] - projected_x_[prev_step][ii]) * rho_;
            }
            for (int j = 0; j < nx; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                previous[ii] += (steady ? cache.c2[ii][jj] : a_[jj][ii]) * p[jj];
            }
            for (int j = 0; j < nu; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                const float g = steady ? input_grad[jj] : rhs[jj];
                previous[ii] -= stage.k[jj][ii] * g;
            }
        }
        if (!vecIsFinite(previous.data(), nx))
        {
            return false;
        }
        p = previous;
    }
    return true;
}

/**
 * @brief ADMM 单分量盒式投影与缩放对偶变量更新，同时累计原始残差与对偶残差无穷范数
 */
bool Mpc::project(float value, float lower, float upper, bool bounded,
                  float &projected, float &scaled_dual, float &primal, float &dual) const
{
    /* 启用状态分裂时采用过松弛系数 alpha = 1.5 以加速 ADMM 收敛 */
    const float relaxed = (state_mask_ == 0U) ? value : (value + 0.5f * (value - projected));
    const float argument = relaxed + scaled_dual;
    if (!std::isfinite(argument))
    {
        return false;
    }
    const float next = bounded ? constrain(argument, lower, upper) : argument;
    const float diff = value - next;
    const float disp = rho_ * std::fabs(next - projected);
    if (!std::isfinite(diff) || !std::isfinite(disp))
    {
        return false;
    }
    primal = std::fmax(primal, std::fabs(diff));
    dual = std::fmax(dual, disp);
    projected = next;
    scaled_dual = argument - next;
    return std::isfinite(scaled_dual);
}

/**
 * @brief 线性离散动力学一步前推：x_next = A * x + B * u
 */
void Mpc::stepDynamics(const float *x, const float *u, float *x_next) const
{
    const int nx = state_dim_;
    const int nu = control_dim_;
    for (int i = 0; i < nx; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        float sum = 0.0f;
        for (int j = 0; j < nx; ++j)
        {
            sum += a_[ii][static_cast<size_t>(j)] * x[j];
        }
        for (int j = 0; j < nu; ++j)
        {
            sum += b_[ii][static_cast<size_t>(j)] * u[j];
        }
        x_next[i] = sum;
    }
}

/**
 * @brief ADMM 前向仿真滚动（Forward Rollout）：计算反馈+前馈控制序列并同步执行 z/y 投影更新
 */
bool Mpc::forward(const RiccatiCache &cache, float &primal, float &dual)
{
    const int nx = state_dim_;
    const int nu = control_dim_;

    StateVec state = x_now_;

    for (int step = 0; step < horizon_; ++step)
    {
        const auto s = static_cast<size_t>(step);
        const RiccatiStage &stage = (step < cache.steady_prefix) ? cache.steady : cache.stages[s];

        CtrlVec control{};
        for (int i = 0; i < nu; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            float u = feedforward_[s][ii];
            for (int j = 0; j < nx; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                u += stage.k[ii][jj] * state[jj];
            }
            control[ii] = -u;
        }

        StateVec next_state{};
        stepDynamics(state.data(), control.data(), next_state.data());
        state = next_state;

        if (!vecIsFinite(control.data(), nu) || !vecIsFinite(state.data(), nx))
        {
            return false;
        }
        for (int i = 0; i < nu; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            if (!project(control[ii], u_min_[ii], u_max_[ii], true,
                         projected_u_[s][ii], dual_u_[s][ii], primal, dual))
            {
                return false;
            }
        }
        if (state_mask_ != 0U)
        {
            for (int i = 0; i < nx; ++i)
            {
                const auto ii = static_cast<size_t>(i);
                if (!project(state[ii], x_min_[ii], x_max_[ii],
                             stateBounded(i),
                             projected_x_[s][ii], dual_x_[s][ii], primal, dual))
                {
                    return false;
                }
            }
        }
    }
    return true;
}

/**
 * @brief 单步输入几何修复器：将越界控制量投影到满足输入盒约束与下一步状态盒约束的凸多面体边界
 *
 * 针对 nu <= 2 的低维控制空间，枚举所有半平面约束（输入上下界 + 一步状态线性约束），
 * 求名义输入在可行多面体各边上的最近投影点；首次尝试附带微小安全裕度以抵消 float32 舍入误差。
 */
Mpc::PlanResult Mpc::repairInput(const float *base, const float *nominal,
                                 float *corrected, float *state_out) const
{
    const int nx = state_dim_;
    const int nu = control_dim_;
    constexpr float kInf = std::numeric_limits<float>::infinity();
    constexpr float kEps = std::numeric_limits<float>::epsilon();

    for (int attempt = 0; attempt < 2; ++attempt)
    {
        std::array<HalfPlane, 2 * (kMaxStateDim + kMaxCtrlDim)> planes{};
        int count = 0;

        for (int i = 0; i < nu; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            HalfPlane upper{};
            upper.normal[ii] = 1.0f;
            upper.bound = u_max_[ii];

            HalfPlane lower{};
            lower.normal[ii] = -1.0f;
            lower.bound = -u_min_[ii];

            planes[static_cast<size_t>(count++)] = upper;
            planes[static_cast<size_t>(count++)] = lower;
        }

        for (int i = 0; i < nx; ++i)
        {
            if (!stateBounded(i))
            {
                continue;
            }
            const auto ii = static_cast<size_t>(i);
            float lower = x_min_[ii] - base[i];
            float upper = x_max_[ii] - base[i];
            if (!std::isfinite(lower) || !std::isfinite(upper))
            {
                return PlanResult::Invalid;
            }
            if (attempt == 0)
            {
                const float margin = 8.0f * kEps *
                                     std::fmax(std::fabs(base[i]),
                                               std::fmax(std::fabs(x_min_[ii]), std::fabs(x_max_[ii])));
                if (lower + margin < upper - margin)
                {
                    lower += margin;
                    upper -= margin;
                }
            }
            HalfPlane lo{};
            lo.bound = -lower;
            HalfPlane hi{};
            hi.bound = upper;
            for (int j = 0; j < nu; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                lo.normal[jj] = -b_[ii][jj];
                hi.normal[jj] = b_[ii][jj];
            }
            planes[static_cast<size_t>(count++)] = lo;
            planes[static_cast<size_t>(count++)] = hi;
        }

        float best_distance = kInf;
        for (int i = 0; i < count; ++i)
        {
            const HalfPlane &edge = planes[static_cast<size_t>(i)];
            CtrlVec candidate{};
            for (int j = 0; j < nu; ++j)
            {
                candidate[static_cast<size_t>(j)] = nominal[j];
            }

            if (nu == 1)
            {
                if (edge.normal[0] == 0.0f)
                {
                    continue;
                }
                candidate[0] = edge.bound / edge.normal[0];
            }
            else
            {
                const float scale = std::fmax(std::fabs(edge.normal[0]), std::fabs(edge.normal[1]));
                if (scale == 0.0f)
                {
                    continue;
                }
                const float n0 = edge.normal[0] / scale;
                const float n1 = edge.normal[1] / scale;
                const float norm = n0 * n0 + n1 * n1;
                const float corr = (edge.bound / scale - n0 * nominal[0] - n1 * nominal[1]) / norm;
                candidate[0] += n0 * corr;
                candidate[1] += n1 * corr;
                if (!vecIsFinite(candidate.data(), nu))
                {
                    return PlanResult::Invalid;
                }

                float t_min = -kInf;
                float t_max = kInf;
                bool feasible_edge = true;
                for (int j = 0; j < count; ++j)
                {
                    if (j == i)
                    {
                        continue;
                    }
                    const HalfPlane &limit = planes[static_cast<size_t>(j)];
                    const float divisor = limit.normal[1] * n0 - limit.normal[0] * n1;
                    const float remainder = limit.bound - limit.normal[0] * candidate[0] -
                                            limit.normal[1] * candidate[1];
                    if (!std::isfinite(divisor) || !std::isfinite(remainder))
                    {
                        return PlanResult::Invalid;
                    }
                    if (divisor != 0.0f)
                    {
                        const float bound = remainder / divisor;
                        if (!std::isfinite(bound))
                        {
                            return PlanResult::Invalid;
                        }
                        if (divisor > 0.0f)
                        {
                            t_max = std::fmin(t_max, bound);
                        }
                        else
                        {
                            t_min = std::fmax(t_min, bound);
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
                const float tangent = constrain(0.0f, t_min, t_max);
                candidate[0] -= n1 * tangent;
                candidate[1] += n0 * tangent;
            }

            if (!vecIsFinite(candidate.data(), nu))
            {
                return PlanResult::Invalid;
            }

            float distance = 0.0f;
            for (int j = 0; j < nu; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                candidate[jj] = constrain(candidate[jj], u_min_[jj], u_max_[jj]);
                distance = std::hypot(distance, candidate[jj] - nominal[j]);
            }

            StateVec next{};
            for (int r = 0; r < nx; ++r)
            {
                const auto rr = static_cast<size_t>(r);
                float s = base[r];
                for (int c = 0; c < nu; ++c)
                {
                    const auto cc = static_cast<size_t>(c);
                    s += b_[rr][cc] * candidate[cc];
                }
                next[rr] = s;
            }
            if (!std::isfinite(distance) || !vecIsFinite(next.data(), nx))
            {
                return PlanResult::Invalid;
            }
            if (distance < best_distance && inStateBox(next.data()))
            {
                for (int j = 0; j < nu; ++j)
                {
                    corrected[j] = candidate[static_cast<size_t>(j)];
                }
                for (int r = 0; r < nx; ++r)
                {
                    state_out[r] = next[static_cast<size_t>(r)];
                }
                best_distance = distance;
            }
        }
        if (std::isfinite(best_distance))
        {
            return PlanResult::Valid;
        }
    }
    return PlanResult::Infeasible;
}

/**
 * @brief 按指定候选来源（ADMM 解 / 上一拍移位计划 / 稳态反馈）前推整条预测轨迹并在必要时逐拍修复
 */
Mpc::PlanResult Mpc::buildPlan(const RiccatiCache &cache, PlanSource plan)
{
    const int nx = state_dim_;
    const int nu = control_dim_;
    const int N = horizon_;

    StateVec state = x_now_;
    StateVec center{};

    if (plan == PlanSource::Feedback)
    {
        for (int i = 0; i < nx; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            if (stateBounded(i) && (x_min_[ii] >= 0.0f || x_max_[ii] <= 0.0f))
            {
                center[ii] = 0.5f * x_min_[ii] + 0.5f * x_max_[ii];
            }
        }
    }

    for (int step = 0; step < N; ++step)
    {
        const auto s = static_cast<size_t>(step);
        CtrlVec control{};
        if (plan == PlanSource::Admm)
        {
            control = projected_u_[s];
        }
        else if (plan == PlanSource::Shifted)
        {
            const auto src = static_cast<size_t>((step + 1 < N) ? (step + 1) : step);
            control = previous_plan_[src];
        }
        else
        {
            for (int i = 0; i < nu; ++i)
            {
                const auto ii = static_cast<size_t>(i);
                float u = 0.0f;
                for (int j = 0; j < nx; ++j)
                {
                    const auto jj = static_cast<size_t>(j);
                    u += cache.steady.k[ii][jj] * (center[jj] - state[jj]);
                }
                control[ii] = u;
            }
            if (!vecIsFinite(control.data(), nu))
            {
                return PlanResult::Invalid;
            }
            for (int i = 0; i < nu; ++i)
            {
                const auto ii = static_cast<size_t>(i);
                control[ii] = constrain(control[ii], u_min_[ii], u_max_[ii]);
            }
        }

        StateVec base{};
        StateVec next_state{};
        for (int i = 0; i < nx; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            float val = 0.0f;
            for (int j = 0; j < nx; ++j)
            {
                val += a_[ii][static_cast<size_t>(j)] * state[static_cast<size_t>(j)];
            }
            base[ii] = val;
            for (int j = 0; j < nu; ++j)
            {
                val += b_[ii][static_cast<size_t>(j)] * control[static_cast<size_t>(j)];
            }
            next_state[ii] = val;
        }
        state = next_state;
        if (!vecIsFinite(state.data(), nx))
        {
            return PlanResult::Invalid;
        }

        if (!inStateBox(state.data()))
        {
            const CtrlVec nominal = control;
            const PlanResult repair = repairInput(base.data(), nominal.data(), control.data(), state.data());
            if (repair != PlanResult::Valid)
            {
                return repair;
            }
            for (int i = 0; i < nu; ++i)
            {
                const auto ii = static_cast<size_t>(i);
                if (std::fabs(control[ii] - nominal[ii]) > tolerance_)
                {
                    converged_ = false;
                }
            }
        }

        feedforward_[s] = control;
        prediction_[s] = state;
    }
    return PlanResult::Valid;
}

/**
 * @brief 将可行基线计划 feedforward_ 与 ADMM 计划 projected_u_ 按比例 fraction 凸组合
 */
void Mpc::blendInput(int step, float fraction, float *out_u) const
{
    const auto s = static_cast<size_t>(step);
    for (int i = 0; i < control_dim_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        const float u = feedforward_[s][ii] +
                        (projected_u_[s][ii] - feedforward_[s][ii]) * fraction;
        out_u[i] = constrain(u, u_min_[ii], u_max_[ii]);
    }
}

/**
 * @brief 在已验证可行的备用计划与 ADMM 计划之间求最大可行凸组合步长，尽量贴近 ADMM 最优解
 */
bool Mpc::approachAdmmPlan()
{
    const int nx = state_dim_;
    const int nu = control_dim_;
    const int N = horizon_;

    float fraction = 1.0f;
    StateVec diff{};

    for (int step = 0; step < N; ++step)
    {
        const auto s = static_cast<size_t>(step);
        CtrlVec delta{};
        for (int i = 0; i < nu; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            delta[ii] = projected_u_[s][ii] - feedforward_[s][ii];
        }
        StateVec next_diff{};
        stepDynamics(diff.data(), delta.data(), next_diff.data());
        diff = next_diff;
        if (!vecIsFinite(diff.data(), nx))
        {
            return false;
        }
        for (int i = 0; i < nx; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            if (!stateBounded(i) || diff[ii] == 0.0f)
            {
                continue;
            }
            const float base = prediction_[s][ii];
            const float change = diff[ii];
            const float proposed = base + fraction * change;
            if (!std::isfinite(proposed))
            {
                return false;
            }
            if (proposed < x_min_[ii] || proposed > x_max_[ii])
            {
                const float boundary = (change > 0.0f) ? x_max_[ii] : x_min_[ii];
                fraction = std::fmax(0.0f, (boundary - base) / change);
            }
        }
    }

    fraction *= 0.99999f;
    for (int attempt = 0; attempt < 3 && fraction > 0.0f; ++attempt)
    {
        StateVec state = x_now_;
        bool feasible = true;

        for (int step = 0; step < N; ++step)
        {
            CtrlVec blended{};
            StateVec next_state{};
            blendInput(step, fraction, blended.data());
            stepDynamics(state.data(), blended.data(), next_state.data());
            state = next_state;
            if (!vecIsFinite(state.data(), nx))
            {
                return false;
            }
            if (!inStateBox(state.data()))
            {
                feasible = false;
                break;
            }
        }
        if (feasible)
        {
            state = x_now_;
            for (int step = 0; step < N; ++step)
            {
                const auto s = static_cast<size_t>(step);
                StateVec next_state{};
                blendInput(step, fraction, feedforward_[s].data());
                stepDynamics(state.data(), feedforward_[s].data(), next_state.data());
                state = next_state;
                prediction_[s] = state;
            }
            break;
        }
        fraction *= 0.5f;
    }
    return true;
}

/**
 * @brief 预测轨迹可行性认证：按 ADMM -> 上拍移位计划 -> 稳态反馈 的优先级确保最终轨迹严格满足约束
 */
bool Mpc::certifyPrediction(const RiccatiCache &cache)
{
    PlanResult result = buildPlan(cache, PlanSource::Admm);
    const bool repaired_plan = (result == PlanResult::Infeasible);
    if (result == PlanResult::Infeasible && previous_plan_valid_)
    {
        converged_ = false;
        result = buildPlan(cache, PlanSource::Shifted);
    }
    if (result == PlanResult::Infeasible)
    {
        converged_ = false;
        result = buildPlan(cache, PlanSource::Feedback);
    }
    if (result != PlanResult::Valid)
    {
        return false;
    }
    if (repaired_plan && !approachAdmmPlan())
    {
        return false;
    }
    for (int step = 0; step < horizon_; ++step)
    {
        const auto s = static_cast<size_t>(step);
        projected_u_[s] = feedforward_[s];
        projected_x_[s] = prediction_[s];
        previous_plan_[s] = feedforward_[s];
    }
    previous_plan_valid_ = true;
    return true;
}

/**
 * @brief 构造定长线性 MPC 控制器并构建离线 Riccati 缓存
 */
Mpc::Mpc(const Config &cfg)
{
    init(cfg);
}

/**
 * @brief 初始化 MPC 模型矩阵 (A, B)、权重矩阵 (Q, R, P)、输入限幅及双套 Riccati 缓存
 * @return 参数全部合法且 Riccati 迭代收敛返回 true
 */
bool Mpc::init(const Config &cfg)
{
    if (cfg.a == nullptr || cfg.b == nullptr || cfg.q == nullptr || cfg.r == nullptr ||
        cfg.terminal_weight == nullptr || cfg.u_min == nullptr || cfg.u_max == nullptr)
    {
        return false;
    }

    const int nx = cfg.state_dim;
    const int nu = cfg.control_dim;
    const int N = cfg.horizon;

    if (nx < 1 || nx > kMaxStateDim ||
        nu < 1 || nu > kMaxCtrlDim ||
        N < 1 || N > kMaxHorizon)
    {
        return false;
    }

    if (!vecIsFinite(cfg.a, nx * nx) ||
        !vecIsFinite(cfg.b, nx * nu) ||
        !validBounds(cfg.u_min, cfg.u_max, nu) ||
        !std::isfinite(cfg.rho) || cfg.rho <= 0.0f ||
        !std::isfinite(cfg.tolerance) || cfg.tolerance <= 0.0f ||
        cfg.max_iterations == 0U || cfg.max_iterations > kMaxIterations ||
        !validWeight(cfg.q, nx, true) ||
        !validWeight(cfg.terminal_weight, nx, true) ||
        !validWeight(cfg.r, nu, false))
    {
        return false;
    }

    *this = Mpc{};
    state_dim_ = nx;
    control_dim_ = nu;
    horizon_ = N;

    CtrlMat r_mat{};
    for (int i = 0; i < nx; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j < nx; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            a_[ii][jj] = cfg.a[i * nx + j];
            q_[ii][jj] = cfg.q[i * nx + j];
            p_[ii][jj] = cfg.terminal_weight[i * nx + j];
        }
        for (int j = 0; j < nu; ++j)
        {
            b_[ii][static_cast<size_t>(j)] = cfg.b[i * nu + j];
        }
    }
    for (int i = 0; i < nu; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j < nu; ++j)
        {
            r_mat[ii][static_cast<size_t>(j)] = cfg.r[i * nu + j];
        }
        u_min_[ii] = cfg.u_min[i];
        u_max_[ii] = cfg.u_max[i];
    }

    /* 预计算两套缓存：cache_[0] 仅含输入分裂（无状态约束），cache_[1] 同时含状态与输入分裂 */
    if (!buildCache(nx, nu, N, a_, b_, q_, r_mat, p_, cfg.rho, false, cache_[0]) ||
        !buildCache(nx, nu, N, a_, b_, q_, r_mat, p_, cfg.rho, true, cache_[1]))
    {
        initialized_ = false;
        return false;
    }

    state_mask_ = 0U;
    rho_ = cfg.rho;
    tolerance_ = cfg.tolerance;
    iteration_limit_ = cfg.max_iterations;
    warm_start_ = cfg.warm_start;
    initialized_ = true;
    resetWarmStart();
    return true;
}

/**
 * @brief 运行时更新控制输入盒式约束 [u_min, u_max] 并重置热启动
 */
bool Mpc::setInputBounds(const float *u_min, const float *u_max)
{
    if (!initialized_ || u_min == nullptr || u_max == nullptr ||
        !validBounds(u_min, u_max, control_dim_))
    {
        return false;
    }
    for (int i = 0; i < control_dim_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        u_min_[ii] = u_min[i];
        u_max_[ii] = u_max[i];
    }
    resetWarmStart();
    return true;
}

/**
 * @brief 运行时配置状态盒式约束 [x_min, x_max] 及启用掩码 mask（bit i 对应第 i 维状态）
 */
bool Mpc::setStateBounds(const float *x_min, const float *x_max, uint32_t mask)
{
    if (!initialized_ || x_min == nullptr || x_max == nullptr)
    {
        return false;
    }
    const uint32_t all_states = (1U << static_cast<uint32_t>(state_dim_)) - 1U;
    if ((mask & ~all_states) != 0U || !validBounds(x_min, x_max, state_dim_))
    {
        return false;
    }
    for (int i = 0; i < state_dim_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        x_min_[ii] = x_min[i];
        x_max_[ii] = x_max[i];
    }
    state_mask_ = mask;
    resetWarmStart();
    return true;
}

/**
 * @brief 设置当前系统状态测量值 x_now
 */
void Mpc::setNow(const float *x_now)
{
    if (!initialized_ || x_now == nullptr)
    {
        return;
    }
    for (int i = 0; i < state_dim_; ++i)
    {
        x_now_[static_cast<size_t>(i)] = x_now[i];
    }
}

/**
 * @brief 设置目标参考状态向量 x_ref
 */
void Mpc::setRef(const float *x_ref)
{
    if (!initialized_ || x_ref == nullptr)
    {
        return;
    }
    for (int i = 0; i < state_dim_; ++i)
    {
        x_ref_[static_cast<size_t>(i)] = x_ref[i];
    }
}

/**
 * @brief 清除热启动缓存与上一次求解结果
 */
void Mpc::resetWarmStart()
{
    invalidateResult();
    iterations_ = 0U;
    seeded_ = false;
    previous_plan_valid_ = false;
}

/**
 * @brief 执行一拍在线 MPC 滚动时域优化求解
 *
 * 求解步骤：
 *   1. 计算参考跟踪线性项 -Q*x_ref 与 -P*x_ref；
 *   2. 交替执行 Riccati 反向扫描与前向滚动投影（ADMM 主循环）直至残差收敛或达迭代上限；
 *   3. 调用 certifyPrediction() 认证整条预测轨迹满足硬约束，取首拍控制量输出；
 *   4. 若开启热启动，将优化序列左移一拍作为下一控制周期初值。
 */
bool Mpc::calculate()
{
    converged_ = false;
    prediction_valid_ = false;
    iterations_ = 0U;

    const int nx = state_dim_;
    const int N = horizon_;

    if (!initialized_ ||
        !vecIsFinite(x_now_.data(), nx) ||
        !vecIsFinite(x_ref_.data(), nx))
    {
        return fail();
    }

    StateVec ref_grad{};
    StateVec term_grad{};
    for (int i = 0; i < nx; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        float rq = 0.0f;
        float rp = 0.0f;
        for (int j = 0; j < nx; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            rq += q_[ii][jj] * x_ref_[jj];
            rp += p_[ii][jj] * x_ref_[jj];
        }
        ref_grad[ii] = -rq;
        term_grad[ii] = -rp;
    }
    if (!vecIsFinite(ref_grad.data(), nx) || !vecIsFinite(term_grad.data(), nx))
    {
        return fail();
    }

    if (!warm_start_ || !seeded_)
    {
        resetIterates();
    }

    const RiccatiCache &cache = cache_[(state_mask_ == 0U) ? 0U : 1U];
    while (iterations_ < iteration_limit_)
    {
        float primal = 0.0f;
        float dual = 0.0f;
        if (!backward(cache, ref_grad, term_grad) ||
            !forward(cache, primal, dual))
        {
            return fail();
        }
        iterations_++;
        if (primal <= tolerance_ && dual <= tolerance_)
        {
            converged_ = true;
            break;
        }
    }

    if (!certifyPrediction(cache))
    {
        return fail();
    }

    out_ = projected_u_[0];
    prediction_valid_ = true;

    if (warm_start_)
    {
        for (int step = 0; step + 1 < N; ++step)
        {
            const auto s = static_cast<size_t>(step);
            const auto next_s = static_cast<size_t>(step + 1);
            projected_u_[s] = projected_u_[next_s];
            dual_u_[s] = dual_u_[next_s];
            projected_x_[s] = projected_x_[next_s];
            dual_x_[s] = dual_x_[next_s];
        }
    }
    return true;
}

/**
 * @brief 读取最近一次成功求解的第 step 步（1 <= step <= horizon）预测状态向量
 */
bool Mpc::getPredictedState(int step, float *state_out) const
{
    if (state_out == nullptr || !prediction_valid_ || step < 1 || step > horizon_)
    {
        return false;
    }
    const auto s = static_cast<size_t>(step - 1);
    for (int i = 0; i < state_dim_; ++i)
    {
        state_out[i] = prediction_[s][static_cast<size_t>(i)];
    }
    return true;
}

} // namespace alg
