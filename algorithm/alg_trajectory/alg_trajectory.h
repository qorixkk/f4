/**
 * @file alg_trajectory.h
 * @brief 单轴三阶 S 曲线在线轨迹生成器（纯 C11 移植自 MermaidFAR/H7_BSP）
 *
 * 在速度、加速度与加加速度（jerk）对称限幅约束下生成平滑轨迹：
 *   - 位置目标模式：最多 7 段恒 jerk 曲线，以零速度、零加速度平稳到达目标；
 *   - 速度目标模式：最多 3 段恒 jerk 曲线，到达目标速度后保持匀速且加速度归零；
 *   - 支持运行中随时修改目标，下一周期从当前规划状态无冲击接续；
 *   - 公开接口为单精度 float，内部使用 double 计算段时间与积分以降低重规划累积误差。
 */

#ifndef ALG_TRAJECTORY_H
#define ALG_TRAJECTORY_H

#include "alg_common.h"

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief 轨迹生成器运行状态 */
typedef enum
{
    ALG_TRAJ_UNINITIALIZED = 0, /**< 尚未初始化 */
    ALG_TRAJ_RUNNING,           /**< 正在沿轨迹运动 */
    ALG_TRAJ_FINISHED,          /**< 已到达目标（位置模式静止 / 速度模式匀速） */
    ALG_TRAJ_ERROR,             /**< 重规划失败（继续沿旧轨迹运行，直至新目标或 Reset） */
} ALG_TrajStatus_e;

/** @brief 轨迹目标类型（内部使用） */
typedef enum
{
    ALG_TRAJ_TARGET_POSITION = 0,
    ALG_TRAJ_TARGET_VELOCITY,
} ALG_TrajTarget_e;

/** @brief 内部双精度运动状态 */
typedef struct
{
    double position;
    double velocity;
    double acceleration;
} ALG_TrajState_t;

/** @brief 单个恒 jerk 轨迹段 */
typedef struct
{
    double duration;
    double jerk;
} ALG_TrajSegment_t;

/** @brief 完整轨迹段表（最多 7 段） */
typedef struct
{
    ALG_TrajSegment_t segment[7];
    double end_position;
    double end_velocity;
    uint8_t length;
} ALG_TrajProfile_t;

/**
 * @brief 单轴三阶 S 曲线轨迹生成器实例
 * @note  在 STM32F407（单精度 FPU）上，内部 double 运算在重规划（仅目标变更时触发）
 *        会带来一次数十次二分的软件浮点计算；常规 1 kHz 推进（Advance）仅做一次多项式求值。
 */
typedef struct
{
    double velocity_max;
    double acceleration_max;
    double jerk_max;
    double d_t;

    ALG_TrajState_t state;
    ALG_TrajState_t segment_start;
    ALG_TrajProfile_t profile;
    double segment_time;
    uint8_t segment_index;

    double target;
    ALG_TrajTarget_e target_type;
    bool target_changed;
    ALG_TrajStatus_e status;
} ALG_Trajectory_t;

/**
 * @brief 初始化轨迹生成器约束并复位至零点静止状态
 * @param traj             轨迹生成器实例指针
 * @param velocity_max     最大速度绝对值（> 0）
 * @param acceleration_max 最大加速度绝对值（> 0）
 * @param jerk_max         最大加加速度绝对值（> 0）
 * @param d_t              固定调用周期（s，> 0，如 0.001f）
 * @return 参数合法且初始化成功返回 true；失败返回 false 且保留原状态
 */
bool ALG_Trajectory_Init(ALG_Trajectory_t *traj, float velocity_max,
                         float acceleration_max, float jerk_max, float d_t);

/**
 * @brief 对齐到合法初始运动状态；若初速度/初加速度非零，则规划平滑收至零加速度并保持该速度
 * @return 成功返回 true；越界或非法参数返回 false 且保留原状态和轨迹
 */
bool ALG_Trajectory_Reset(ALG_Trajectory_t *traj, float position,
                          float velocity, float acceleration);

/**
 * @brief 设置位置目标（终点速度 = 0、加速度 = 0）；重复相同目标不触发重规划
 */
bool ALG_Trajectory_SetTargetPosition(ALG_Trajectory_t *traj, float position);

/**
 * @brief 设置速度目标（终点加速度 = 0，到达后保持匀速）；重复相同目标不触发重规划
 */
bool ALG_Trajectory_SetTargetVelocity(ALG_Trajectory_t *traj, float velocity);

/**
 * @brief 推进一个控制周期 d_t（若目标已变更则先执行在线重规划）
 * @return 当前轨迹状态
 */
ALG_TrajStatus_e ALG_Trajectory_Calculate(ALG_Trajectory_t *traj);

static inline float ALG_Trajectory_GetPosition(const ALG_Trajectory_t *traj)
{
    return (traj != NULL) ? (float)traj->state.position : 0.0f;
}

static inline float ALG_Trajectory_GetVelocity(const ALG_Trajectory_t *traj)
{
    return (traj != NULL) ? (float)traj->state.velocity : 0.0f;
}

static inline float ALG_Trajectory_GetAcceleration(const ALG_Trajectory_t *traj)
{
    return (traj != NULL) ? (float)traj->state.acceleration : 0.0f;
}

static inline ALG_TrajStatus_e ALG_Trajectory_GetStatus(const ALG_Trajectory_t *traj)
{
    return (traj != NULL) ? traj->status : ALG_TRAJ_UNINITIALIZED;
}

#ifdef __cplusplus
}
#endif

#endif /* ALG_TRAJECTORY_H */
