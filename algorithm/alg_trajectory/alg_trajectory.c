/**
 * @file alg_trajectory.c
 * @brief 单轴三阶 S 曲线在线轨迹生成器实现（纯 C11 移植自 MermaidFAR/H7_BSP）
 */

#include "alg_trajectory.h"

static ALG_TrajState_t traj_integrate(const ALG_TrajState_t *state, double jerk, double time)
{
    ALG_TrajState_t out;
    out.position = state->position +
                   time * (state->velocity +
                           time * (state->acceleration / 2.0 + time * jerk / 6.0));
    out.velocity = state->velocity +
                   time * (state->acceleration + time * jerk / 2.0);
    out.acceleration = state->acceleration + time * jerk;
    return out;
}

/**
 * @brief 从任意合法 (v, a) 过渡到目标速度且加速度归零，最多 3 个恒 jerk 段
 */
static void traj_build_velocity(const ALG_Trajectory_t *traj, double velocity,
                                double acceleration, double target,
                                ALG_TrajSegment_t segment[3])
{
    const double delta = target - velocity;
    const double natural_delta = acceleration * fabs(acceleration) / (2.0 * traj->jerk_max);
    const double direction = (delta >= natural_delta) ? 1.0 : -1.0;
    const double oriented_acc = direction * acceleration;
    const double peak_squared = direction * traj->jerk_max * delta + acceleration * acceleration / 2.0;
    double peak = sqrt(fmax(0.0, peak_squared));
    double hold_time = 0.0;
    if (peak > traj->acceleration_max)
    {
        peak = traj->acceleration_max;
        hold_time = (direction * delta -
                     (peak * peak - acceleration * acceleration / 2.0) / traj->jerk_max) /
                    peak;
    }

    segment[0].duration = fmax(0.0, (peak - oriented_acc) / traj->jerk_max);
    segment[0].jerk = direction * traj->jerk_max;
    segment[1].duration = fmax(0.0, hold_time);
    segment[1].jerk = 0.0;
    segment[2].duration = peak / traj->jerk_max;
    segment[2].jerk = -direction * traj->jerk_max;
}

static double traj_build_position(const ALG_Trajectory_t *traj, double middle_velocity,
                                  double cruise_time, ALG_TrajProfile_t *profile)
{
    traj_build_velocity(traj, traj->state.velocity, traj->state.acceleration,
                        middle_velocity, profile->segment);
    profile->segment[3].duration = cruise_time;
    profile->segment[3].jerk = 0.0;
    traj_build_velocity(traj, middle_velocity, 0.0, 0.0, &profile->segment[4]);
    profile->length = 7U;
    profile->end_velocity = 0.0;

    ALG_TrajState_t state = {0.0, traj->state.velocity, traj->state.acceleration};
    for (uint8_t i = 0; i < profile->length; i++)
    {
        if (i == 3U)
        {
            /* 第一段速度过渡终态 a = 0，消除长匀速段上的舍入残差累积 */
            state.acceleration = 0.0;
        }
        state = traj_integrate(&state, profile->segment[i].jerk, profile->segment[i].duration);
    }
    return state.position;
}

static bool traj_check_profile(const ALG_Trajectory_t *traj,
                               const ALG_TrajProfile_t *profile, double distance)
{
    ALG_TrajState_t state = {0.0, traj->state.velocity, traj->state.acceleration};
    const double vel_tol = 1.0e-10 * traj->velocity_max;
    const double acc_tol = 1.0e-10 * traj->acceleration_max;

    for (uint8_t i = 0; i < profile->length; i++)
    {
        const double time = profile->segment[i].duration;
        const double jerk = profile->segment[i].jerk;
        if (profile->length == 7U && i == 3U)
        {
            if (fabs(state.acceleration) > acc_tol)
            {
                return false;
            }
            state.acceleration = 0.0;
        }
        if (!isfinite(time) || time < 0.0 || !isfinite(jerk) || fabs(jerk) > traj->jerk_max)
        {
            return false;
        }
        if (jerk != 0.0)
        {
            const double extremum_time = -state.acceleration / jerk;
            if (extremum_time > 0.0 && extremum_time < time)
            {
                const ALG_TrajState_t extremum = traj_integrate(&state, jerk, extremum_time);
                if (fabs(extremum.velocity) > traj->velocity_max + vel_tol)
                {
                    return false;
                }
            }
        }
        state = traj_integrate(&state, jerk, time);
        if (!isfinite(state.position) || !isfinite(state.velocity) || !isfinite(state.acceleration) ||
            fabs(state.velocity) > traj->velocity_max + vel_tol ||
            fabs(state.acceleration) > traj->acceleration_max + acc_tol)
        {
            return false;
        }
    }

    return (fabs(state.position - distance) <= 1.0e-9 * (1.0 + fabs(distance)) &&
            fabs(state.velocity - profile->end_velocity) <= vel_tol &&
            fabs(state.acceleration) <= acc_tol);
}

static bool traj_plan_position(const ALG_Trajectory_t *traj, ALG_TrajProfile_t *profile)
{
    const double distance = traj->target - traj->state.position;
    double lower = -traj->velocity_max;
    double upper = traj->velocity_max;
    const double upper_distance = traj_build_position(traj, upper, 0.0, profile);

    if (distance >= upper_distance)
    {
        (void)traj_build_position(traj, upper, (distance - upper_distance) / traj->velocity_max, profile);
    }
    else
    {
        const double lower_distance = traj_build_position(traj, lower, 0.0, profile);
        if (distance <= lower_distance)
        {
            (void)traj_build_position(traj, lower, (lower_distance - distance) / traj->velocity_max, profile);
        }
        else
        {
            const double stop_distance = traj_build_position(traj, 0.0, 0.0, profile);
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

                for (uint8_t i = 0; i < 64U; i++)
                {
                    double middle = (lower + upper) / 2.0;
                    double trial_distance = traj_build_position(traj, middle, 0.0, profile);
                    if (trial_distance == distance)
                    {
                        break;
                    }
                    if (middle == lower || middle == upper || i == 63U)
                    {
                        /* 中间速度达到浮点精度极限时，从位移不足一侧用匀速段补齐 */
                        middle = (distance > stop_distance) ? lower : upper;
                        trial_distance = traj_build_position(traj, middle, 0.0, profile);
                        if (middle != 0.0)
                        {
                            (void)traj_build_position(traj, middle, (distance - trial_distance) / middle, profile);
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

    profile->end_position = traj->target;
    return traj_check_profile(traj, profile, distance);
}

static bool traj_plan_velocity(const ALG_Trajectory_t *traj, ALG_TrajProfile_t *profile)
{
    traj_build_velocity(traj, traj->state.velocity, traj->state.acceleration,
                        traj->target, profile->segment);
    profile->length = 3U;
    profile->end_velocity = traj->target;

    ALG_TrajState_t state = {0.0, traj->state.velocity, traj->state.acceleration};
    for (uint8_t i = 0; i < profile->length; i++)
    {
        state = traj_integrate(&state, profile->segment[i].jerk, profile->segment[i].duration);
    }
    profile->end_position = traj->state.position + state.position;
    return traj_check_profile(traj, profile, state.position);
}

static void traj_advance(ALG_Trajectory_t *traj)
{
    double remaining = traj->d_t;
    while (traj->segment_index < traj->profile.length)
    {
        const ALG_TrajSegment_t *seg = &traj->profile.segment[traj->segment_index];
        const double available = seg->duration - traj->segment_time;
        if (remaining < available)
        {
            traj->segment_time += remaining;
            traj->state = traj_integrate(&traj->segment_start, seg->jerk, traj->segment_time);
            return;
        }
        remaining -= available;
        traj->state = traj_integrate(&traj->segment_start, seg->jerk, seg->duration);
        traj->segment_time = 0.0;
        traj->segment_index++;
        if (traj->profile.length == 7U && traj->segment_index == 3U)
        {
            traj->state.acceleration = 0.0;
        }
        traj->segment_start = traj->state;
        if (traj->segment_index == traj->profile.length)
        {
            traj->state.position = traj->profile.end_position;
            traj->state.velocity = traj->profile.end_velocity;
            traj->state.acceleration = 0.0;
        }
    }
    traj->state.position += traj->state.velocity * remaining;
}

bool ALG_Trajectory_Init(ALG_Trajectory_t *traj, float velocity_max,
                         float acceleration_max, float jerk_max, float d_t)
{
    if (traj == NULL ||
        alg_is_invalid_float(velocity_max) || velocity_max <= 0.0f ||
        alg_is_invalid_float(acceleration_max) || acceleration_max <= 0.0f ||
        alg_is_invalid_float(jerk_max) || jerk_max <= 0.0f ||
        alg_is_invalid_float(d_t) || d_t <= 0.0f)
    {
        return false;
    }

    memset(traj, 0, sizeof(*traj));
    traj->velocity_max = (double)velocity_max;
    traj->acceleration_max = (double)acceleration_max;
    traj->jerk_max = (double)jerk_max;
    traj->d_t = (double)d_t;
    traj->status = ALG_TRAJ_FINISHED;
    return ALG_Trajectory_Reset(traj, 0.0f, 0.0f, 0.0f);
}

bool ALG_Trajectory_Reset(ALG_Trajectory_t *traj, float position,
                          float velocity, float acceleration)
{
    if (traj == NULL || traj->status == ALG_TRAJ_UNINITIALIZED ||
        alg_is_invalid_float(position) ||
        alg_is_invalid_float(velocity) ||
        alg_is_invalid_float(acceleration) ||
        (double)fabsf(velocity) > traj->velocity_max ||
        (double)fabsf(acceleration) > traj->acceleration_max)
    {
        return false;
    }

    const double init_acc = (double)acceleration;
    const double peak_vel = (double)velocity + init_acc * fabs(init_acc) / (2.0 * traj->jerk_max);
    if (fabs(peak_vel) > traj->velocity_max)
    {
        return false;
    }

    const ALG_TrajState_t previous = traj->state;
    traj->state.position = (double)position;
    traj->state.velocity = (double)velocity;
    traj->state.acceleration = (double)acceleration;

    ALG_TrajProfile_t candidate;
    memset(&candidate, 0, sizeof(candidate));
    traj_build_velocity(traj, traj->state.velocity, traj->state.acceleration,
                        traj->state.velocity, candidate.segment);
    candidate.length = 3U;
    candidate.end_velocity = traj->state.velocity;

    ALG_TrajState_t end = {0.0, traj->state.velocity, traj->state.acceleration};
    for (uint8_t i = 0; i < candidate.length; i++)
    {
        end = traj_integrate(&end, candidate.segment[i].jerk, candidate.segment[i].duration);
    }
    candidate.end_position = traj->state.position + end.position;

    if (!traj_check_profile(traj, &candidate, end.position))
    {
        traj->state = previous;
        return false;
    }

    traj->segment_start = traj->state;
    traj->profile = candidate;
    traj->segment_time = 0.0;
    traj->segment_index = 0U;
    traj->target_type = ALG_TRAJ_TARGET_VELOCITY;
    traj->target = (double)velocity;
    traj->target_changed = false;
    traj->status = (acceleration == 0.0f) ? ALG_TRAJ_FINISHED : ALG_TRAJ_RUNNING;
    return true;
}

bool ALG_Trajectory_SetTargetPosition(ALG_Trajectory_t *traj, float position)
{
    if (traj == NULL || traj->status == ALG_TRAJ_UNINITIALIZED ||
        alg_is_invalid_float(position))
    {
        return false;
    }

    if (traj->target_type != ALG_TRAJ_TARGET_POSITION ||
        traj->target != (double)position ||
        traj->status == ALG_TRAJ_ERROR)
    {
        traj->target_type = ALG_TRAJ_TARGET_POSITION;
        traj->target = (double)position;
        traj->target_changed = true;
        traj->status = ALG_TRAJ_RUNNING;
    }
    return true;
}

bool ALG_Trajectory_SetTargetVelocity(ALG_Trajectory_t *traj, float velocity)
{
    if (traj == NULL || traj->status == ALG_TRAJ_UNINITIALIZED ||
        alg_is_invalid_float(velocity) ||
        (double)fabsf(velocity) > traj->velocity_max)
    {
        return false;
    }

    if (traj->target_type != ALG_TRAJ_TARGET_VELOCITY ||
        traj->target != (double)velocity ||
        traj->status == ALG_TRAJ_ERROR)
    {
        traj->target_type = ALG_TRAJ_TARGET_VELOCITY;
        traj->target = (double)velocity;
        traj->target_changed = true;
        traj->status = ALG_TRAJ_RUNNING;
    }
    return true;
}

ALG_TrajStatus_e ALG_Trajectory_Calculate(ALG_Trajectory_t *traj)
{
    if (traj == NULL)
    {
        return ALG_TRAJ_UNINITIALIZED;
    }
    if (traj->status == ALG_TRAJ_UNINITIALIZED)
    {
        return traj->status;
    }

    if (traj->target_changed)
    {
        ALG_TrajProfile_t candidate;
        memset(&candidate, 0, sizeof(candidate));
        const bool valid = (traj->target_type == ALG_TRAJ_TARGET_POSITION)
                               ? traj_plan_position(traj, &candidate)
                               : traj_plan_velocity(traj, &candidate);
        traj->target_changed = false;
        if (valid)
        {
            traj->profile = candidate;
            traj->segment_start = traj->state;
            traj->segment_time = 0.0;
            traj->segment_index = 0U;
            traj->status = ALG_TRAJ_RUNNING;
        }
        else
        {
            traj->status = ALG_TRAJ_ERROR;
        }
    }

    /* 规划失败时沿已有轨迹继续推进，ERROR 保持至下一次有效新目标或 Reset */
    traj_advance(traj);
    if (traj->status != ALG_TRAJ_ERROR)
    {
        traj->status = (traj->segment_index == traj->profile.length)
                           ? ALG_TRAJ_FINISHED
                           : ALG_TRAJ_RUNNING;
    }
    return traj->status;
}
