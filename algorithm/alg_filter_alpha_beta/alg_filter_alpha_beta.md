# `alg_filter_alpha_beta` — 固定周期与变步长 Alpha-Beta 滤波器

本模块为纯 C++20 实现（头文件 `alg_filter_alpha_beta.hpp`、实现文件 `alg_filter_alpha_beta.cpp`，命名空间 `alg`），提供 `alg::AlphaBetaFilter` 类。基于常速度运动模型同时估计标量位置与速度，支持固定周期更新（`setNow()` + `calculate()`）、异步变步长更新（`update(measurement, d_t)`）以及向前外推预测（`predictPosition(delta_t)`），适用于视觉目标跟踪、激光测距与低频异步传感器。

---

## 1. 核心公式

预测与校正：

$$
\hat{x}_{k|k-1} = \hat{x}_{k-1} + \hat{v}_{k-1} \Delta t, \qquad r_k = z_k - \hat{x}_{k|k-1}
$$

$$
\hat{x}_k = \hat{x}_{k|k-1} + \alpha r_k, \qquad \hat{v}_k = \hat{v}_{k-1} + \frac{\beta}{\Delta t} r_k
$$

临界阻尼参数化（按时间常数 $\tau$ 自动映射）：

$$
p = 1 - e^{-\Delta t / \tau}, \qquad \alpha = p(2 - p), \qquad \beta = p^2
$$

---

## 2. 类接口说明（`alg::AlphaBetaFilter`）

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `AlphaBetaFilter() = default;` / `AlphaBetaFilter(float tau, float d_t)` | 默认构造或临界阻尼时间常数构造 |
| 时间常数初始化 | `bool init(float tau, float d_t)` | `tau > 0`（s），`d_t > 0`（s），自动计算临界阻尼 $(\alpha, \beta)$ |
| 手动增益初始化 | `bool initGain(float alpha, float beta, float d_t)` | `alpha ∈ (0, 1]`，`beta ∈ [0, 2]`，`d_t > 0` |
| 复位 | `void reset()` / `void resetState(float position, float velocity)` | 清空等待首帧对齐，或硬复位到指定位置与速度 |
| 固定周期更新 | `void setNow(float now)` / `void calculate()` | 写入本周期测量值并按配置 `d_t` 更新 |
| 变步长更新 | `bool update(float measurement, float d_t)` | 按实际采样间隔 `d_t > 0` 更新（临界阻尼模式下自动重算增益） |
| 位置外推预测 | `float predictPosition(float delta_t) const` | 从最近估计时刻向前外推 `delta_t >= 0` 秒的位置 |
| 只读状态查询 | `position()`, `velocity()`, `now()`, `tau()`, `dt()`, `alpha()`, `beta()`, `isInitialized()` | 查询位置/速度估计及配置参数 |

---

## 3. C++20 使用示例

```cpp
#include "alg_filter_alpha_beta.hpp"

static alg::AlphaBetaFilter target_tracker;

void trackerInit()
{
    // 时间常数 tau = 0.05 s，默认周期 10 ms
    target_tracker.init(0.05f, 0.01f);
}

void onVisionFrame(float target_angle_rad, float actual_dt_s)
{
    if (target_tracker.update(target_angle_rad, actual_dt_s))
    {
        // 向前预测 30 ms 补偿链路延迟
        const float pred_angle = target_tracker.predictPosition(0.03f);
        const float est_vel    = target_tracker.velocity();
        (void)pred_angle;
        (void)est_vel;
    }
}
```

---

## 4. 注意事项

- 角度类信号送入前需先做连续展开（unwrap），避免 $\pm\pi$ 跳变引起速度尖峰；
- 变步长模式下，仅当通过 `init(tau, d_t)` 初始化时才会按每次传入的 `d_t` 自动重算 $(\alpha, \beta)$。
