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

bool CbfScalar::validStateBounds(float lower, float upper)
{
    return std::isfinite(lower) && std::isfinite(upper) && lower < upper;
}

bool CbfScalar::validInputBounds(float lower, float upper)
{
    return std::isfinite(lower) && std::isfinite(upper) && lower <= upper;
}

bool CbfScalar::initCommon(Mode mode, float x_min, float x_max, float rate, float stiffness,
                           float b0, float u_min, float u_max)
{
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

bool CbfScalar::initFirstOrder(float x_min, float x_max, float alpha, float b0,
                               float u_min, float u_max)
{
    return initCommon(Mode::FirstOrder, x_min, x_max, 0.0f, alpha, b0, u_min, u_max);
}

bool CbfScalar::initSecondOrder(float x_min, float x_max, float alpha1, float alpha2, float b0,
                                float u_min, float u_max)
{
    if (!std::isfinite(alpha1) || !std::isfinite(alpha2) || alpha1 <= 0.0f || alpha2 <= 0.0f)
    {
        return false;
    }
    return initCommon(Mode::SecondOrder, x_min, x_max, alpha1 + alpha2, alpha1 * alpha2,
                      b0, u_min, u_max);
}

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

bool CbfScalar::filterCommon(Mode mode, float nominal, float x, float v, float drift)
{
    if (mode_ != mode || !std::isfinite(nominal) || !std::isfinite(x) ||
        !std::isfinite(v) || !std::isfinite(drift))
    {
        out_ = constrain(0.0f, u_min_, u_max_);
        active_ = true;
        return false;
    }

    const float offset = -rate_ * v - drift;
    const float from_lower = (stiffness_ * (x_min_ - x) + offset) / input_gain_;
    const float from_upper = (stiffness_ * (x_max_ - x) + offset) / input_gain_;
    if (std::isnan(from_lower) || std::isnan(from_upper))
    {
        out_ = constrain(0.0f, u_min_, u_max_);
        active_ = true;
        return false;
    }

    const float safe_lower = (input_gain_ > 0.0f) ? from_lower : from_upper;
    const float safe_upper = (input_gain_ > 0.0f) ? from_upper : from_lower;
    const float lower = std::fmax(safe_lower, u_min_);
    const float upper = std::fmin(safe_upper, u_max_);

    if (lower > upper)
    {
        out_ = (safe_upper < u_min_) ? u_min_ : u_max_;
        active_ = true;
        return false;
    }

    out_ = constrain(nominal, lower, upper);
    active_ = (out_ != nominal);
    return true;
}

bool CbfScalar::filterFirstOrder(float u_nom, float x, float drift_f0)
{
    return filterCommon(Mode::FirstOrder, u_nom, x, 0.0f, drift_f0);
}

bool CbfScalar::filterSecondOrder(float u_nom, float x, float v, float drift_f0)
{
    return filterCommon(Mode::SecondOrder, u_nom, x, v, drift_f0);
}

/* ======================= 多约束软松弛 CBF-QP ======================= */

float CbfQp::dot(const float *a, const float *b, int dim)
{
    float value = 0.0f;
    for (int i = 0; i < dim; ++i)
    {
        value += a[i] * b[i];
    }
    return value;
}

void CbfQp::setZeroOut()
{
    for (int i = 0; i < control_dim_; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        out_[ii] = constrain(0.0f, u_min_[ii], u_max_[ii]);
    }
}

bool CbfQp::fail()
{
    setZeroOut();
    active_ = true;
    converged_ = false;
    return false;
}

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
    for (int i = 0; i < n; ++i)
    {
        const auto ii = static_cast<size_t>(i);
        candidate[i] = constrain(candidate[i], u_min_[ii], u_max_[ii]);
    }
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

bool CbfQp::solveDirection(std::array<std::array<float, kMaxCtrlDim>, kMaxCtrlDim> &factor,
                           float *direction, int n)
{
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

CbfQp::CbfQp(int control_dim, int max_constraints,
             const float *u_min, const float *u_max,
             float slack_weight, uint32_t max_iterations, float tolerance)
{
    init(control_dim, max_constraints, u_min, u_max, slack_weight, max_iterations, tolerance);
}

bool CbfQp::init(int control_dim, int max_constraints,
                 const float *u_min, const float *u_max,
                 float slack_weight, uint32_t max_iterations, float tolerance)
{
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

void CbfQp::clearConstraints()
{
    count_ = 0;
    converged_ = false;
}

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

        if (!converged_ && !polish(u_nom, candidate.data(), polish_limit))
        {
            return fail();
        }
        for (int i = 0; i < n; ++i)
        {
            out_[static_cast<size_t>(i)] = candidate[static_cast<size_t>(i)];
        }
    }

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
