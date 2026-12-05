# `alg_filter_alpha_beta` — 固定周期与变步长 Alpha-Beta 滤波器

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），基于常速度运动模型同时估计标量位置与速度，支持固定周期更新、异步变步长更新（`ALG_AlphaBeta_Update`）以及向前外推预测（`ALG_AlphaBeta_PredictPosition`），适用于视觉目标跟踪、激光测距与低频异步传感器。

## 1. 核心公式

预测与校正：
$$\hat{x}_{k|k-1} = \hat{x}_{k-1} + \hat{v}_{k-1} \Delta t, \qquad r_k = z_k - \hat{x}_{k|k-1}$$
$$\hat{x}_k = \hat{x}_{k|k-1} + \alpha r_k, \qquad \hat{v}_k = \hat{v}_{k-1} + \frac{\beta}{\Delta t} r_k$$

临界阻尼参数化（按时间常数 $\tau$ 自动映射）：
$$p = 1 - e^{-\Delta t / \tau}, \qquad \alpha = p(2 - p), \qquad \beta = p^2$$

## 2. 使用示例

```c
#include "alg_filter_alpha_beta.h"

static ALG_AlphaBeta_t target_tracker;

void TrackerInit(void)
{
    /* 时间常数 tau = 0.05 s，默认周期 10 ms */
    ALG_AlphaBeta_Init(&target_tracker, 0.05f, 0.01f);
}

void OnVisionFrame(float target_angle_rad, float actual_dt_s)
{
    if (ALG_AlphaBeta_Update(&target_tracker, target_angle_rad, actual_dt_s))
    {
        /* 向前预测 30 ms 补偿链路延迟 */
        float pred_angle = ALG_AlphaBeta_PredictPosition(&target_tracker, 0.03f);
        (void)pred_angle;
    }
}
```

## 3. 注意事项

- 角度类信号送入前需先做连续展开（unwrap），避免 $\pm\pi$ 跳变引起速度尖峰；
- 变步长模式下，仅当通过 `ALG_AlphaBeta_Init(tau, d_t)` 初始化时才会按每次传入的 `d_t` 自动重算 $(\alpha, \beta)$。
