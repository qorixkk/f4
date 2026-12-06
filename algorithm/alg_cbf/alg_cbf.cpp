/**
 * @file alg_cbf.cpp
 * @brief 控制障碍函数安全滤波器实现（纯 C++20）
 */

#include "alg_cbf.hpp"
#include "alg_common.hpp"

#include <cmath>
#include <limits>

namespace alg {

/* ======================= 标量解析 CBF ======================= */

/**
 * @brief 校验状态安全区间上下界是否有限且严格满足 lower < upper
 */
bool CbfScalar::validStateBounds(float lower, float upper)
{
    return std::isfinite(lower) && std::isfinite(upper) && lower < upper;
}

/**
 * @brief 校验控制输入限幅上下界是否有限且满足 lower <= upper
 */
bool CbfScalar::validInputBounds(float lower, float upper)
{
    return std::isfinite(lower) && std::isfinite(upper) && lower <= upper;
}

/**
 * @brief 一阶/二阶标量 CBF 的公共初始化逻辑
 * @param mode      CBF 阶数模式（一阶或二阶）
 * @param x_min     状态安全下界
 * @param x_max     状态安全上界
 * @param rate      速度阻尼系数（一阶为 0，二阶为 alpha1 + alpha2）
 * @param stiffness 位置刚度系数（一阶为 alpha，二阶为 alpha1 * alpha2）
 * @param b0        控制输入增益（非零）
 * @param u_min     控制输入下限
 * @param u_max     控制输入上限
 * @return 参数全部合法返回 true
 */
bool CbfScalar::initCommon(Mode mode, float x_min, float x_max, float rate, float stiffness,
                           float b0, float u_min, float u_max)
{
    /* 参数合法性与非退化性检查 */
    if (!validStateBounds(x_min, x_max) || !validInputBounds(u_min, u_max) ||
        !std::isfinite(rate) || !std::isfinite(stiffness) || stiffness <= 0.0f ||
        !std::isfinite(b0) || b0 == 0.0f)
    {
        return false;
    }

    x_min_ = x_min;
    x_max_ = x_max;
    u_min_ = u_min;
    u_max_ = u_max;
    rate_ = rate;
    stiffness_ = stiffness;
    input_gain_ = b0;
    mode_ = mode;
    out_ = constrain(0.0f, u_min, u_max);
    active_ = false;
    return true;
}

/**
 * @brief 初始化一阶标量 CBF：针对 x_dot = f0 + b0 * u，约束 x ∈ [x_min, x_max]
 */
bool CbfScalar::initFirstOrder(float x_min, float x_max, float alpha, float b0,
                               float u_min, float u_max)
{
    return initCommon(Mode::FirstOrder, x_min, x_max, 0.0f, alpha, b0, u_min, u_max);
}

/**
 * @brief 初始化二阶指数型标量 CBF (ECBF)：针对 x_ddot = f0 + b0 * u，以极点 alpha1, alpha2 约束 x ∈ [x_min, x_max]
 */
bool CbfScalar::initSecondOrder(float x_min, float x_max, float alpha1, float alpha2, float b0,
                                float u_min, float u_max)
{
    if (!std::isfinite(alpha1) || !std::isfinite(alpha2) || alpha1 <= 0.0f || alpha2 <= 0.0f)
    {
        return false;
    }
    /* ECBF 展开式：h_ddot + (a1 + a2)*h_dot + (a1 * a2)*h >= 0 */
    return initCommon(Mode::SecondOrder, x_min, x_max, alpha1 + alpha2, alpha1 * alpha2,
                      b0, u_min, u_max);
}

/**
 * @brief 运行时动态更新状态安全边界 [x_min, x_max]
 */
bool CbfScalar::setStateBounds(float x_min, float x_max)
{
    if (!validStateBounds(x_min, x_max))
    {
        return false;
    }
    x_min_ = x_min;
    x_max_ = x_max;
    return true;
}

/**
 * @brief 运行时动态更新控制输入饱和边界 [u_min, u_max]
 */
bool CbfScalar::setInputBounds(float u_min, float u_max)
{
    if (!validInputBounds(u_min, u_max))
    {
        return false;
    }
    u_min_ = u_min;
    u_max_ = u_max;
    out_ = constrain(out_, u_min, u_max);
    return true;
}

/**
 * @brief 一阶/二阶标量 CBF 的公共解析投影求解
 *
 * 将上下界障碍约束化为关于 u 的闭区间 [safe_lower, safe_upper]，再与输入限幅 [u_min, u_max] 求交，
 * 最后将名义控制量 nominal 投影到交集区间；若交集为空则饱和到最接近安全域的边界并返回 false。
 */
bool CbfScalar::filterCommon(Mode mode, float nominal, float x, float v, float drift)
{
    /* 模式匹配与输入有限性保护，异常时退回安全零输出 */
    if (mode_ != mode || !std::isfinite(nominal) || !std::isfinite(x) ||
        !std::isfinite(v) || !std::isfinite(drift))
    {
        out_ = constrain(0.0f, u_min_, u_max_);
        active_ = true;
        return false;
    }

    /* 计算上下障碍函数对控制输入 u 的线性约束边界：b0*u >= stiffness*(x_min - x) - rate*v - drift */
    const float offset = -rate_ * v - drift;
    const float from_lower = (stiffness_ * (x_min_ - x) + offset) / input_gain_;
    const float from_upper = (stiffness_ * (x_max_ - x) + offset) / input_gain_;
    if (std::isnan(from_lower) || std::isnan(from_upper))
    {
        out_ = constrain(0.0f, u_min_, u_max_);
        active_ = true;
        return false;
    }

    /* b0 为负时不等号方向翻转，需交换上下安全界 */
    const float safe_lower = (input_gain_ > 0.0f) ? from_lower : from_upper;
    const float safe_upper = (input_gain_ > 0.0f) ? from_upper : from_lower;
    /* 与执行器物理限幅 [u_min, u_max] 求交集 */
    const float lower = std::fmax(safe_lower, u_min_);
    const float upper = std::fmin(safe_upper, u_max_);

    if (lower > upper)
    {
        /* 约束冲突（可行域为空）：取离安全区间最近的执行器饱和边界 */
        out_ = (safe_upper < u_min_) ? u_min_ : u_max_;
        active_ = true;
        return false;
    }

    /* 解析 QP 投影：标量二次规划 min 0.5*(u - u_nom)^2 等价于区间限幅 */
    out_ = constrain(nominal, lower, upper);
    active_ = (out_ != nominal);
    return true;
}

/**
 * @brief 执行一阶标量 CBF 安全滤波
 * @param u_nom    名义控制输入
 * @param x        当前状态值
 * @param drift_f0 已知漂移项 f0
 * @return 可行域非空且滤波成功返回 true
 */
bool CbfScalar::filterFirstOrder(float u_nom, float x, float drift_f0)
{
    return filterCommon(Mode::FirstOrder, u_nom, x, 0.0f, drift_f0);
}

/**
 * @brief 执行二阶标量 CBF 安全滤波
 * @param u_nom    名义控制输入
 * @param x        当前位置状态
 * @param v        当前速度状态
 * @param drift_f0 已知加速度漂移项 f0
 * @return 可行域非空且滤波成功返回 true
 */
bool CbfScalar::filterSecondOrder(float u_nom, float x, float v, float drift_f0)
{
    return filterCommon(Mode::SecondOrder, u_nom, x, v, drift_f0);
}

/* ======================= 多约束软松弛 CBF-QP ======================= */

/**
 * @brief 计算两个 dim 维向量的内积
 */
float CbfQp::dot(const float *a, const float *b, int dim)
{
    float value = 0.0f;
    for (int i = 0; i < dim; ++i)
    {
        value += a[i] * b[i];
    }
    return value;
}

/**
 * @brief 将输出向量安全置零（并投影到控制输入上下界 [u_min, u_max] 内）
 */
void CbfQp::setZeroOut()
{
    for (int i = 0; i < control_dim_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        out_[ii] = constrain(0.0f, u_min_[ii], u_max_[ii]);
    }
}

/**
 * @brief 求解失败时的安全兜底处理：输出置零并标记未收敛
 */
bool CbfQp::fail()
{
    setZeroOut();
    active_ = true;
    converged_ = false;
    return false;
}

/**
 * @brief 由对偶变量 dual 恢复原变量 candidate，并计算对偶梯度残差 residual
 *
 * 对应 KKT 条件：
 *   u(lambda) = proj_{[u_min, u_max]}(u_nom + A^T * lambda)
 *   residual_i = b_i - a_i^T * u(lambda) - (1 / slack_weight) * lambda_i
 */
bool CbfQp::evaluate(const float *nominal, const float *dual,
                     float *candidate, float *residual) const
{
    const int n = control_dim_;
    for (int j = 0; j < n; ++j)
    {
        candidate[j] = nominal[j];
    }
    for (int i = 0; i < count_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j < n; ++j)
        {
            candidate[j] += rows_[ii].normal[static_cast<size_t>(j)] * dual[i];
        }
    }
    if (!vecIsFinite(candidate, n))
    {
        return false;
    }
    /* 将原变量投影到盒式约束 [u_min, u_max] */
    for (int i = 0; i < n; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        candidate[i] = constrain(candidate[i], u_min_[ii], u_max_[ii]);
    }
    /* 计算各约束的对偶梯度（含软松弛正则项） */
    for (int i = 0; i < count_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        residual[i] = rows_[ii].bound - dot(rows_[ii].normal.data(), candidate, n) -
                      dual[i] * inverse_weight_;
        if (!std::isfinite(residual[i]))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 计算对偶 KKT 互补松弛残差的无穷范数（活跃约束取绝对值，非活跃约束仅计正违背）
 */
float CbfQp::residualNorm(const float *dual, const float *residual) const
{
    float largest = 0.0f;
    for (int i = 0; i < count_; ++i)
    {
        const float value = (dual[i] > 0.0f) ? std::fabs(residual[i]) : residual[i];
        largest = std::fmax(largest, value);
    }
    return largest;
}

/**
 * @brief 计算原问题软松弛惩罚目标函数值，并输出各约束的非负违背量 violation
 *
 * 目标函数（按 1/w 缩放）：(1/w) * ||u - u_nom||^2 + sum(max(0, b_i - a_i^T u)^2)
 */
float CbfQp::merit(const float *candidate, const float *nominal, float *violation) const
{
    const int n = control_dim_;
    float change_sq = 0.0f;
    for (int i = 0; i < n; ++i)
    {
        const float d = candidate[i] - nominal[i];
        change_sq += d * d;
    }
    float total = inverse_weight_ * change_sq;
    for (int i = 0; i < count_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        const float gap = rows_[ii].bound - dot(rows_[ii].normal.data(), candidate, n);
        if (!std::isfinite(gap))
        {
            return std::numeric_limits<float>::infinity();
        }
        violation[i] = std::fmax(0.0f, gap);
        total += violation[i] * violation[i];
    }
    return total;
}

/**
 * @brief 利用原地 Cholesky 分解 (L * L^T = H) 求解牛顿搜索方向 H * d = rhs
 */
bool CbfQp::solveDirection(std::array<std::array<float, kMaxCtrlDim>, kMaxCtrlDim> &factor,
                           float *direction, int n)
{
    /* Cholesky 分解与前代同步进行：L * y = rhs */
    for (int i = 0; i < n; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = 0; j <= i; ++j)
        {
            const auto jj = static_cast<size_t>(j);
            float value = factor[ii][jj];
            for (int k = 0; k < j; ++k)
            {
                const auto kk = static_cast<size_t>(k);
                value -= factor[ii][kk] * factor[jj][kk];
            }
            if (i == j && !(value > 0.0f))
            {
                return false;
            }
            factor[ii][jj] = (i == j) ? std::sqrt(value) : (value / factor[jj][jj]);
        }
        for (int j = 0; j < i; ++j)
        {
            direction[i] -= factor[ii][static_cast<size_t>(j)] * direction[j];
        }
        direction[i] /= factor[ii][ii];
    }
    /* 回代求解：L^T * d = y */
    for (int i = n - 1; i >= 0; --i)
    {
        const auto ii = static_cast<size_t>(i);
        for (int j = i + 1; j < n; ++j)
        {
            direction[i] -= factor[static_cast<size_t>(j)][ii] * direction[j];
        }
        direction[i] /= factor[ii][ii];
    }
    return vecIsFinite(direction, n);
}

/**
 * @brief 阶段二精修（Projected Semi-smooth Newton Polish）：当一阶 FISTA 未达精度时进一步收敛
 *
 * 在原空间对活动盒式约束进行锁定，对活跃不等式约束组装半光滑牛顿 Hessian 并做回溯线搜索，
 * 保证目标函数单调不增。
 */
bool CbfQp::polish(const float *nominal, float *candidate, uint32_t limit)
{
    const int n = control_dim_;
    for (uint32_t iteration = 0; iteration <= limit; ++iteration)
    {
        std::array<float, kMaxConstraints> violation{};
        const float current_merit = merit(candidate, nominal, violation.data());
        if (!std::isfinite(current_merit))
        {
            return false;
        }

        /* 1. 计算负梯度方向：-grad = (u_nom - u)/w + sum(violation_i * a_i) */
        std::array<float, kMaxCtrlDim> direction{};
        for (int i = 0; i < n; ++i)
        {
            direction[static_cast<size_t>(i)] = (nominal[i] - candidate[i]) * inverse_weight_;
        }
        for (int i = 0; i < count_; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            for (int j = 0; j < n; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                direction[jj] += rows_[ii].normal[jj] * violation[ii];
            }
        }
        if (!vecIsFinite(direction.data(), n))
        {
            return false;
        }

        /* 2. 识别被盒式约束锁定的分量并检验投影梯度收敛条件 */
        std::array<bool, kMaxCtrlDim> locked{};
        float projected_residual = 0.0f;
        for (int i = 0; i < n; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            const float at = candidate[i];
            const float descent = direction[ii];
            locked[ii] = (at <= u_min_[ii] && descent <= 0.0f) ||
                         (at >= u_max_[ii] && descent >= 0.0f);
            projected_residual = std::fmax(projected_residual, locked[ii] ? 0.0f : std::fabs(descent));
        }
        if (projected_residual <= tolerance_ * inverse_weight_)
        {
            converged_ = true;
            return true;
        }
        if (iteration == limit)
        {
            break;
        }

        /* 3. 在自由变量子空间组装广义 Hessian：H = (1/w)*I + sum_{viol>0}(a_k * a_k^T) */
        std::array<std::array<float, kMaxCtrlDim>, kMaxCtrlDim> factor{};
        for (int i = 0; i < n; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            if (locked[ii])
            {
                factor[ii][ii] = 1.0f;
                direction[ii] = 0.0f;
                continue;
            }
            factor[ii][ii] = inverse_weight_;
            for (int j = 0; j <= i; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                if (!locked[jj])
                {
                    for (int k = 0; k < count_; ++k)
                    {
                        const auto kk = static_cast<size_t>(k);
                        if (violation[kk] > 0.0f)
                        {
                            factor[ii][jj] += rows_[kk].normal[ii] * rows_[kk].normal[jj];
                        }
                    }
                }
            }
        }
        for (int i = 0; i < n; ++i)
        {
            if (!vecIsFinite(factor[static_cast<size_t>(i)].data(), n))
            {
                return false;
            }
        }
        if (!solveDirection(factor, direction.data(), n))
        {
            break;
        }

        /* 4. 投影回溯线搜索（步长从 1 折半至 1/128），接受不增大目标函数的首个步长 */
        for (float step = 1.0f; step >= 0.0078125f; step *= 0.5f)
        {
            std::array<float, kMaxCtrlDim> trial{};
            for (int i = 0; i < n; ++i)
            {
                const auto ii = static_cast<size_t>(i);
                trial[ii] = candidate[i] + direction[ii] * step;
            }
            if (!vecIsFinite(trial.data(), n))
            {
                return false;
            }
            for (int i = 0; i < n; ++i)
            {
                const auto ii = static_cast<size_t>(i);
                trial[ii] = constrain(trial[ii], u_min_[ii], u_max_[ii]);
            }
            const float trial_merit = merit(trial.data(), nominal, violation.data());
            if (!std::isfinite(trial_merit))
            {
                return false;
            }
            if (trial_merit <= current_merit)
            {
                for (int i = 0; i < n; ++i)
                {
                    candidate[i] = trial[static_cast<size_t>(i)];
                }
                break;
            }
        }
    }
    return true;
}

/**
 * @brief 构造多约束软松弛 CBF-QP 求解器并初始化参数
 */
CbfQp::CbfQp(int control_dim, int max_constraints,
             const float *u_min, const float *u_max,
             float slack_weight, uint32_t max_iterations, float tolerance)
{
    init(control_dim, max_constraints, u_min, u_max, slack_weight, max_iterations, tolerance);
}

/**
 * @brief 初始化 CBF-QP 求解器维度、盒式输入约束、软松弛惩罚权重及收敛参数
 * @return 全部参数合法返回 true
 */
bool CbfQp::init(int control_dim, int max_constraints,
                 const float *u_min, const float *u_max,
                 float slack_weight, uint32_t max_iterations, float tolerance)
{
    /* 维度、指针、权重与迭代上限合法性校验 */
    if (u_min == nullptr || u_max == nullptr ||
        control_dim < 1 || control_dim > kMaxCtrlDim ||
        max_constraints < 1 || max_constraints > kMaxConstraints ||
        !vecIsFinite(u_min, control_dim) || !vecIsFinite(u_max, control_dim) ||
        !std::isfinite(slack_weight) || slack_weight <= 0.0f ||
        !std::isfinite(tolerance) || tolerance <= 0.0f ||
        max_iterations == 0U || max_iterations > kMaxIterations)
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

    const float inverse_weight = 1.0f / slack_weight;
    if (!std::isfinite(inverse_weight) || inverse_weight <= 0.0f)
    {
        return false;
    }

    *this = CbfQp{};
    control_dim_ = control_dim;
    max_constraints_ = max_constraints;
    for (int i = 0; i < control_dim; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        u_min_[ii] = u_min[i];
        u_max_[ii] = u_max[i];
    }
    inverse_weight_ = inverse_weight;
    iteration_limit_ = max_iterations;
    tolerance_ = tolerance;
    initialized_ = true;
    count_ = 0;
    active_ = false;
    converged_ = false;
    setZeroOut();
    return true;
}

/**
 * @brief 清空当前周期已添加的全部线性障碍约束
 */
void CbfQp::clearConstraints()
{
    count_ = 0;
    converged_ = false;
}

/**
 * @brief 追加一条线性安全约束 a^T * u >= b
 * @param a 约束法向量（长度为 control_dim_）
 * @param b 约束右端阈值
 * @return 添加成功返回 true，越界或含非法浮点时安全失败返回 false
 */
bool CbfQp::addConstraint(const float *a, float b)
{
    if (!initialized_ || a == nullptr ||
        count_ >= max_constraints_ ||
        !vecIsFinite(a, control_dim_) || !std::isfinite(b))
    {
        return fail();
    }

    const auto idx = static_cast<size_t>(count_);
    for (int i = 0; i < control_dim_; ++i)
    {
        rows_[idx].normal[static_cast<size_t>(i)] = a[i];
    }
    rows_[idx].bound = b;
    count_++;
    converged_ = false;
    return true;
}

/**
 * @brief 求解多约束软松弛 CBF-QP：min 0.5*||u - u_nom||^2 + 0.5*w*||s||^2, s.t. A*u + s >= b, u ∈ [u_min, u_max]
 *
 * 求解流程：
 *   1. 快速路径：检查 lambda = 0 对应的投影名义输入是否已满足全部安全约束；
 *   2. 阶段一：利用盖尔圆定理估计对偶梯度 Lipschitz 常数 L，执行带 Nesterov 动量的对偶投影梯度（FISTA）；
 *   3. 阶段二：若一阶迭代尚未达标，进入投影半光滑牛顿精修（polish）加速局部收敛。
 */
bool CbfQp::solve(const float *u_nom)
{
    if (!initialized_ || u_nom == nullptr || !vecIsFinite(u_nom, control_dim_))
    {
        return fail();
    }

    const int n = control_dim_;
    converged_ = false;

    std::array<float, kMaxConstraints> previous{};
    std::array<float, kMaxConstraints> dual{};
    std::array<float, kMaxConstraints> accelerated{};
    std::array<float, kMaxConstraints> residual{};
    std::array<float, kMaxCtrlDim> candidate{};

    /* 1. 快速路径：评估零对偶变量对应的盒式投影输入 */
    if (!evaluate(u_nom, dual.data(), candidate.data(), residual.data()))
    {
        return fail();
    }

    if (residualNorm(dual.data(), residual.data()) <= tolerance_)
    {
        for (int i = 0; i < n; ++i)
        {
            out_[static_cast<size_t>(i)] = candidate[static_cast<size_t>(i)];
        }
        converged_ = true;
    }
    else
    {
        /* 2. 用盖尔圆（Gershgorin）行和上界估计对偶 Gram 矩阵 (A*A^T + I/w) 的最大特征值 L */
        float lipschitz = 0.0f;
        for (int i = 0; i < count_; ++i)
        {
            const auto ii = static_cast<size_t>(i);
            float row_sum = inverse_weight_;
            for (int j = 0; j < count_; ++j)
            {
                const auto jj = static_cast<size_t>(j);
                row_sum += std::fabs(dot(rows_[ii].normal.data(), rows_[jj].normal.data(), n));
            }
            if (!std::isfinite(row_sum))
            {
                return fail();
            }
            lipschitz = std::fmax(lipschitz, row_sum);
        }

        const float step = 1.0f / lipschitz;
        if (!std::isfinite(step) || step <= 0.0f)
        {
            return fail();
        }

        /* 3. 阶段一：对偶加速投影梯度法（FISTA），预留不超过 4 次迭代给阶段二牛顿精修 */
        const uint32_t polish_limit = (iteration_limit_ / 4U < 4U) ? (iteration_limit_ / 4U) : 4U;
        for (uint32_t iteration = 0; iteration < iteration_limit_ - polish_limit; ++iteration)
        {
            if (iteration != 0U && !evaluate(u_nom, accelerated.data(), candidate.data(), residual.data()))
            {
                return fail();
            }
            const float momentum = static_cast<float>(iteration) / (static_cast<float>(iteration) + 3.0f);
            for (int i = 0; i < count_; ++i)
            {
                const auto ii = static_cast<size_t>(i);
                const float next = accelerated[ii] + step * residual[ii];
                if (!std::isfinite(next))
                {
                    return fail();
                }
                /* 对偶变量非负投影 lambda >= 0，随后执行 Nesterov 外推 */
                dual[ii] = std::fmax(0.0f, next);
                accelerated[ii] = dual[ii] + momentum * (dual[ii] - previous[ii]);
                previous[ii] = dual[ii];
            }
            if (!evaluate(u_nom, dual.data(), candidate.data(), residual.data()))
            {
                return fail();
            }
            if (residualNorm(dual.data(), residual.data()) <= tolerance_)
            {
                converged_ = true;
                break;
            }
        }

        /* 4. 阶段二：若未收敛则调用原空间半光滑牛顿法精修 */
        if (!converged_ && !polish(u_nom, candidate.data(), polish_limit))
        {
            return fail();
        }
        for (int i = 0; i < n; ++i)
        {
            out_[static_cast<size_t>(i)] = candidate[static_cast<size_t>(i)];
        }
    }

    /* 判断安全滤波器是否实际介入修改了名义控制量 */
    active_ = false;
    for (int i = 0; i < n; ++i)
    {
        if (out_[static_cast<size_t>(i)] != u_nom[i])
        {
            active_ = true;
            break;
        }
    }
    return true;
}

} // namespace alg
