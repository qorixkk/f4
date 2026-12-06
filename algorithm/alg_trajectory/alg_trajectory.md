# `alg_trajectory` — 单轴三阶 S 曲线在线轨迹生成器

本模块为纯 C++20 实现（头文件 `alg_trajectory.hpp`、实现文件 `alg_trajectory.cpp`，命名空间 `alg`），提供 `alg::Trajectory` 类。在对称最大速度 $v_{\max}$、最大加速度 $a_{\max}$、最大加加速度（jerk）$j_{\max}$ 约束下在线生成单轴平滑轨迹：

- **位置模式（`setTargetPosition()`）**：最多 7 段恒 jerk 曲线，终点速度与加速度严格归零；
- **速度模式（`setTargetVelocity()`）**：最多 3 段恒 jerk 曲线，平稳达到目标速度并保持匀速；
- **在线重规划**：运行中随时修改目标，下一周期从当前 $(p, v, a)$ 无冲击接续；重复写入相同目标不会触发重规划。

---

## 1. 类接口与状态枚举（`alg::Trajectory`）

嵌套枚举 `Trajectory::Status : uint8_t`：
- `Status::Uninitialized`：尚未初始化
- `Status::Running`：正在沿轨迹运动
- `Status::Finished`：已到达目标（位置模式静止 / 速度模式匀速）
- `Status::Error`：重规划失败（继续沿旧轨迹运行，直至新目标或 `reset()`）

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `Trajectory() = default;` / `Trajectory(float velocity_max, float acceleration_max, float jerk_max, float d_t)` | 默认构造或参数构造 |
| 初始化 | `bool init(float velocity_max, float acceleration_max, float jerk_max, float d_t)` | 所有约束与周期均须 `> 0`，并复位至零点静止状态 |
| 复位 | `bool reset(float position = 0.0f, float velocity = 0.0f, float acceleration = 0.0f)` | 对齐到合法初始运动状态；初速度/加速度非零时平滑收至零加速度 |
| 设置目标 | `bool setTargetPosition(float position)` / `bool setTargetVelocity(float velocity)` | 设置位置或速度目标（重复相同目标不触发重规划） |
| 周期推进 | `Status calculate()` | 推进一个周期 `d_t`（若目标变更则先执行在线重规划） |
| 只读状态 | `position()`, `velocity()`, `acceleration()`, `status()` | 读取当前规划位置、速度、加速度与运行状态 |

---

## 2. C++20 使用示例

```cpp
#include "alg_trajectory.hpp"

static alg::Trajectory joint_traj;

void initTrajectory()
{
    // vmax = 6 rad/s, amax = 20 rad/s^2, jmax = 100 rad/s^3, dt = 1 ms
    joint_traj.init(6.0f, 20.0f, 100.0f, 0.001f);
    joint_traj.reset(0.0f, 0.0f, 0.0f);
}

void controlLoop1kHz(float cmd_pos_rad)
{
    joint_traj.setTargetPosition(cmd_pos_rad);
    const alg::Trajectory::Status st = joint_traj.calculate();
    (void)st;

    const float ref_pos = joint_traj.position();
    const float ref_vel = joint_traj.velocity();
    const float ref_acc = joint_traj.acceleration();
    (void)ref_pos;
    (void)ref_vel;
    (void)ref_acc;
}
```

---

## 3. STM32F407 性能提示

- 公开 API 为 `float`，内部使用 `double` 计算段时间与积分以消除长距离重规划的累积误差；
- F407 仅配备单精度 FPU（`fpv4-sp-d16`），因此**只在目标变更时**才会触发二分重规划，常规周期推进开销很低；若每 1 ms 都在高频连续改写不同目标，建议评估单次重规划耗时或适当降低重规划频率（如 50~200 Hz）。
