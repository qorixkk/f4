/**
 * @file alg_trajectory.cpp
 * @brief 单轴三阶 S 曲线在线轨迹生成器实现（纯 C++20）
 */

#include "alg_trajectory.hpp"
#include "alg_common.hpp"

#include <cmath>

namespace alg {

/**
 * @brief 恒定加加速度（jerk）下的精确三阶运动学解析积分
 */
Trajectory::State Trajectory::integrate(const State &state, double jerk, double time)
{
    State out{};
    out.position = state.position +
                   time * (state.velocity +
                           time * (state.acceleration / 2.0 + time * jerk / 6.0));
    out.velocity = state.velocity +
                   time * (state.acceleration + time * jerk / 2.0);
    out.acceleration = state.acceleration + time * jerk;
    return out;
}

/**
 * @brief 从任意合法 (v, a) 过渡到目标速度且加速度归零，最多 3 个恒 jerk 段
 */
void Trajectory::buildVelocity(double velocity, double acceleration, double target,
                               Segment *segments) const
{
    /* 比较目标速度增量与仅将当前加速度归零产生的自然速度增量，确定加速方向 */
    const double delta = target - velocity;
    const double natural_delta = acceleration * std::fabs(acceleration) / (2.0 * jerk_max_);
    const double direction = (delta >= natural_delta) ? 1.0 : -1.0;
    const double oriented_acc = direction * acceleration;
    /* 三角形加速度剖面峰值；若超过 acceleration_max_ 则截断为梯形并插入恒加速度保持段 */
    const double peak_squared = direction * jerk_max_ * delta + acceleration * acceleration / 2.0;
    double peak = std::sqrt(std::fmax(0.0, peak_squared));
    double hold_time = 0.0;
    if (peak > acceleration_max_)
    {
        peak = acceleration_max_;
        hold_time = (direction * delta -
                     (peak * peak - acceleration * acceleration / 2.0) / jerk_max_) /
                    peak;
    }

    segments[0].duration = std::fmax(0.0, (peak - oriented_acc) / jerk_max_);
    segments[0].jerk = direction * jerk_max_;
    segments[1].duration = std::fmax(0.0, hold_time);
    segments[1].jerk = 0.0;
    segments[2].duration = peak / jerk_max_;
    segments[2].jerk = -direction * jerk_max_;
}

/**
 * @brief 构造 7 段位置 S 曲线（加速 3 段 + 匀速巡航 1 段 + 减速至零 3 段）并返回总位移
 */
double Trajectory::buildPosition(double middle_velocity, double cruise_time, Profile &profile) const
{
    buildVelocity(state_.velocity, state_.acceleration, middle_velocity, profile.segment.data());
    profile.segment[3].duration = cruise_time;
    profile.segment[3].jerk = 0.0;
    buildVelocity(middle_velocity, 0.0, 0.0, &profile.segment[4]);
    profile.length = 7U;
    profile.end_velocity = 0.0;

    State state{0.0, state_.velocity, state_.acceleration};
    for (uint8_t i = 0U; i < profile.length; ++i)
    {
        if (i == 3U)
        {
            /* 第一段速度过渡终态 a = 0，消除长匀速段上的舍入残差累积 */
            state.acceleration = 0.0;
        }
        state = integrate(state, profile.segment[i].jerk, profile.segment[i].duration);
    }
    return state.position;
}

/**
 * @brief 全面校验候选轨迹剖面的时长、加加速度、段内速度极值、加速度边界及终态精度
 */
bool Trajectory::checkProfile(const Profile &profile, double distance) const
{
    State state{0.0, state_.velocity, state_.acceleration};
    const double vel_tol = 1.0e-10 * velocity_max_;
    const double acc_tol = 1.0e-10 * acceleration_max_;

    for (uint8_t i = 0U; i < profile.length; ++i)
    {
        const double time = profile.segment[i].duration;
        const double jerk = profile.segment[i].jerk;
        if (profile.length == 7U && i == 3U)
        {
            if (std::fabs(state.acceleration) > acc_tol)
            {
                return false;
            }
            state.acceleration = 0.0;
        }
        if (!std::isfinite(time) || time < 0.0 || !std::isfinite(jerk) || std::fabs(jerk) > jerk_max_)
        {
            return false;
        }
        /* 检查恒 jerk 段内部是否出现加速度过零点（速度极值点）并验证未超速 */
        if (jerk != 0.0)
        {
            const double extremum_time = -state.acceleration / jerk;
            if (extremum_time > 0.0 && extremum_time < time)
            {
                const State extremum = integrate(state, jerk, extremum_time);
                if (std::fabs(extremum.velocity) > velocity_max_ + vel_tol)
                {
                    return false;
                }
            }
        }
        state = integrate(state, jerk, time);
        if (!std::isfinite(state.position) || !std::isfinite(state.velocity) || !std::isfinite(state.acceleration) ||
            std::fabs(state.velocity) > velocity_max_ + vel_tol ||
            std::fabs(state.acceleration) > acceleration_max_ + acc_tol)
        {
            return false;
        }
    }

    return (std::fabs(state.position - distance) <= 1.0e-9 * (1.0 + std::fabs(distance)) &&
            std::fabs(state.velocity - profile.end_velocity) <= vel_tol &&
            std::fabs(state.acceleration) <= acc_tol);
}

/**
 * @brief 规划位置目标 7 段 S 曲线：先判正负满速巡航，否则在 [0, ±v_max] 内二分求解峰值速度
 */
bool Trajectory::planPosition(Profile &profile) const
{
    const double distance = target_ - state_.position;
    double lower = -velocity_max_;
    double upper = velocity_max_;
    const double upper_distance = buildPosition(upper, 0.0, profile);

    if (distance >= upper_distance)
    {
        (void)buildPosition(upper, (distance - upper_distance) / velocity_max_, profile);
    }
    else
    {
        const double lower_distance = buildPosition(lower, 0.0, profile);
        if (distance <= lower_distance)
        {
            (void)buildPosition(lower, (lower_distance - distance) / velocity_max_, profile);
        }
        else
        {
            const double stop_distance = buildPosition(0.0, 0.0, profile);
            if (distance != stop_distance)
            {
                if (distance > stop_distance)
                {
                    lower = 0.0;
                }
                else
                {
                    upper = 0.0;
                }

                for (uint8_t i = 0U; i < 64U; ++i)
                {
                    double middle = (lower + upper) / 2.0;
                    double trial_distance = buildPosition(middle, 0.0, profile);
                    if (trial_distance == distance)
                    {
                        break;
                    }
                    if (middle == lower || middle == upper || i == 63U)
                    {
                        /* 中间速度达到浮点精度极限时，从位移不足一侧用匀速段补齐 */
                        middle = (distance > stop_distance) ? lower : upper;
                        trial_distance = buildPosition(middle, 0.0, profile);
                        if (middle != 0.0)
                        {
                            (void)buildPosition(middle, (distance - trial_distance) / middle, profile);
                        }
                        break;
                    }
                    if (trial_distance < distance)
                    {
                        lower = middle;
                    }
                    else
                    {
                        upper = middle;
                    }
                }
            }
        }
    }

    profile.end_position = target_;
    return checkProfile(profile, distance);
}

/**
 * @brief 规划速度目标 3 段 S 曲线：平滑过渡到目标速度并使末端加速度归零
 */
bool Trajectory::planVelocity(Profile &profile) const
{
    buildVelocity(state_.velocity, state_.acceleration, target_, profile.segment.data());
    profile.length = 3U;
    profile.end_velocity = target_;

    State state{0.0, state_.velocity, state_.acceleration};
    for (uint8_t i = 0U; i < profile.length; ++i)
    {
        state = integrate(state, profile.segment[i].jerk, profile.segment[i].duration);
    }
    profile.end_position = state_.position + state.position;
    return checkProfile(profile, state.position);
}

/**
 * @brief 沿当前已规划轨迹向前推进一个控制周期 d_t_（支持跨多段无缝衔接与末端匀速保持）
 */
void Trajectory::advance()
{
    double remaining = d_t_;
    while (segment_index_ < profile_.length)
    {
        const Segment &seg = profile_.segment[segment_index_];
        const double available = seg.duration - segment_time_;
        if (remaining < available)
        {
            segment_time_ += remaining;
            state_ = integrate(segment_start_, seg.jerk, segment_time_);
            return;
        }
        remaining -= available;
        state_ = integrate(segment_start_, seg.jerk, seg.duration);
        segment_time_ = 0.0;
        ++segment_index_;
        if (profile_.length == 7U && segment_index_ == 3U)
        {
            state_.acceleration = 0.0;
        }
        segment_start_ = state_;
        if (segment_index_ == profile_.length)
        {
            state_.position = profile_.end_position;
            state_.velocity = profile_.end_velocity;
            state_.acceleration = 0.0;
        }
    }
    state_.position += state_.velocity * remaining;
}

/**
 * @brief 构造单轴三阶 S 曲线轨迹生成器并初始化运动学约束
 * @param velocity_max     最大速度幅值（> 0）
 * @param acceleration_max 最大加速度幅值（> 0）
 * @param jerk_max         最大加加速度幅值（> 0）
 * @param d_t              离散更新周期（s，> 0）
 */
Trajectory::Trajectory(float velocity_max, float acceleration_max, float jerk_max, float d_t)
{
    (void)init(velocity_max, acceleration_max, jerk_max, d_t);
}

/**
 * @brief 初始化轨迹生成器约束参数并复位至静止零点
 */
bool Trajectory::init(float velocity_max, float acceleration_max, float jerk_max, float d_t)
{
    if (isInvalidFloat(velocity_max) || velocity_max <= 0.0f ||
        isInvalidFloat(acceleration_max) || acceleration_max <= 0.0f ||
        isInvalidFloat(jerk_max) || jerk_max <= 0.0f ||
        isInvalidFloat(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    state_ = State{};
    segment_start_ = State{};
    profile_ = Profile{};
    segment_time_ = 0.0;
    segment_index_ = 0U;
    target_ = 0.0;
    target_type_ = TargetType::Position;
    target_changed_ = false;

    velocity_max_ = static_cast<double>(velocity_max);
    acceleration_max_ = static_cast<double>(acceleration_max);
    jerk_max_ = static_cast<double>(jerk_max);
    d_t_ = static_cast<double>(d_t);
    status_ = Status::Finished;
    return reset(0.0f, 0.0f, 0.0f);
}

/**
 * @brief 复位当前位置、速度、加速度状态，并验证即使立即刹停也不会因初加速度导致速度越界
 */
bool Trajectory::reset(float position, float velocity, float acceleration)
{
    if (status_ == Status::Uninitialized ||
        isInvalidFloat(position) ||
        isInvalidFloat(velocity) ||
        isInvalidFloat(acceleration) ||
        static_cast<double>(std::fabs(velocity)) > velocity_max_ ||
        static_cast<double>(std::fabs(acceleration)) > acceleration_max_)
    {
        return false;
    }

    const double init_acc = static_cast<double>(acceleration);
    const double peak_vel = static_cast<double>(velocity) +
                            init_acc * std::fabs(init_acc) / (2.0 * jerk_max_);
    if (std::fabs(peak_vel) > velocity_max_)
    {
        return false;
    }

    const State previous = state_;
    state_.position = static_cast<double>(position);
    state_.velocity = static_cast<double>(velocity);
    state_.acceleration = static_cast<double>(acceleration);

    Profile candidate{};
    buildVelocity(state_.velocity, state_.acceleration, state_.velocity, candidate.segment.data());
    candidate.length = 3U;
    candidate.end_velocity = state_.velocity;

    State end{0.0, state_.velocity, state_.acceleration};
    for (uint8_t i = 0U; i < candidate.length; ++i)
    {
        end = integrate(end, candidate.segment[i].jerk, candidate.segment[i].duration);
    }
    candidate.end_position = state_.position + end.position;

    if (!checkProfile(candidate, end.position))
    {
        state_ = previous;
        return false;
    }

    segment_start_ = state_;
    profile_ = candidate;
    segment_time_ = 0.0;
    segment_index_ = 0U;
    target_type_ = TargetType::Velocity;
    target_ = static_cast<double>(velocity);
    target_changed_ = false;
    status_ = (acceleration == 0.0f) ? Status::Finished : Status::Running;
    return true;
}

/**
 * @brief 设定新的位置目标（目标变化时标记重规划，在下次 calculate() 时生效）
 */
bool Trajectory::setTargetPosition(float position)
{
    if (status_ == Status::Uninitialized || isInvalidFloat(position))
    {
        return false;
    }

    if (target_type_ != TargetType::Position ||
        target_ != static_cast<double>(position) ||
        status_ == Status::Error)
    {
        target_type_ = TargetType::Position;
        target_ = static_cast<double>(position);
        target_changed_ = true;
        status_ = Status::Running;
    }
    return true;
}

/**
 * @brief 设定新的速度目标（需满足 |velocity| <= velocity_max_）
 */
bool Trajectory::setTargetVelocity(float velocity)
{
    if (status_ == Status::Uninitialized ||
        isInvalidFloat(velocity) ||
        static_cast<double>(std::fabs(velocity)) > velocity_max_)
    {
        return false;
    }

    if (target_type_ != TargetType::Velocity ||
        target_ != static_cast<double>(velocity) ||
        status_ == Status::Error)
    {
        target_type_ = TargetType::Velocity;
        target_ = static_cast<double>(velocity);
        target_changed_ = true;
        status_ = Status::Running;
    }
    return true;
}

/**
 * @brief 执行一拍在线轨迹重规划（如有新目标）与时间推进，返回当前运行状态
 */
Trajectory::Status Trajectory::calculate()
{
    if (status_ == Status::Uninitialized)
    {
        return status_;
    }

    if (target_changed_)
    {
        Profile candidate{};
        const bool valid = (target_type_ == TargetType::Position)
                               ? planPosition(candidate)
                               : planVelocity(candidate);
        target_changed_ = false;
        if (valid)
        {
            profile_ = candidate;
            segment_start_ = state_;
            segment_time_ = 0.0;
            segment_index_ = 0U;
            status_ = Status::Running;
        }
        else
        {
            status_ = Status::Error;
        }
    }

    /* 规划失败时沿已有轨迹继续推进，Error 保持至下一次有效新目标或 reset */
    advance();
    if (status_ != Status::Error)
    {
        status_ = (segment_index_ == profile_.length)
                      ? Status::Finished
                      : Status::Running;
    }
    return status_;
}

} // namespace alg
