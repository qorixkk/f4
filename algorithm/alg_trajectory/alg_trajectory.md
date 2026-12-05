# `alg_trajectory` — 单轴三阶 S 曲线在线轨迹生成器

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），在对称最大速度 $v_{\max}$、最大加速度 $a_{\max}$、最大加加速度（jerk）$j_{\max}$ 约束下在线生成单轴平滑轨迹：

- **位置模式（`ALG_Trajectory_SetTargetPosition`）**：最多 7 段恒 jerk 曲线，终点速度与加速度严格归零；
- **速度模式（`ALG_Trajectory_SetTargetVelocity`）**：最多 3 段恒 jerk 曲线，平稳达到目标速度并保持匀速；
- **在线重规划**：运行中随时修改目标，下一周期从当前 $(p, v, a)$ 无冲击接续；重复写入相同目标不会触发重规划。

## 1. 使用示例

```c
#include "alg_trajectory.h"

static ALG_Trajectory_t joint_traj;

void Init(void)
{
    /* vmax = 6 rad/s, amax = 20 rad/s^2, jmax = 100 rad/s^3, dt = 1 ms */
    ALG_Trajectory_Init(&joint_traj, 6.0f, 20.0f, 100.0f, 0.001f);
    ALG_Trajectory_Reset(&joint_traj, 0.0f, 0.0f, 0.0f);
}

void ControlLoop1kHz(float cmd_pos_rad)
{
    ALG_Trajectory_SetTargetPosition(&joint_traj, cmd_pos_rad);
    ALG_Trajectory_Calculate(&joint_traj);

    float ref_pos = ALG_Trajectory_GetPosition(&joint_traj);
    float ref_vel = ALG_Trajectory_GetVelocity(&joint_traj);
    float ref_acc = ALG_Trajectory_GetAcceleration(&joint_traj);
    (void)ref_pos; (void)ref_vel; (void)ref_acc;
}
```

## 2. STM32F407 性能提示

- 公开 API 为 `float`，内部使用 `double` 计算段时间与积分以消除长距离重规划的累积误差；
- F407 仅配备单精度 FPU（`fpv4-sp-d16`），因此**只在目标变更时**才会触发二分重规划，常规周期推进（`Advance`）开销很低；若每 1 ms 都在高频连续改写不同目标，建议评估单次重规划耗时或适当降低重规划频率（如 50~200 Hz）。
