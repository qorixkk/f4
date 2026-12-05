# `alg_filter_one_euro` — One Euro 自适应低通滤波器

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），采用作者 2023 年修正版 One Euro 算法：信号慢变/静止时采用低截止频率强滤噪，信号快变时自动提高截止频率降低相位延迟，非常适合视觉自瞄目标角、遥控器摇杆及编码器噪声处理。

## 1. 核心原理

1. 速度估计与低通平滑：
   $$\dot{x}_k = (x_k - y_{k-1}) f_s, \qquad \hat{\dot{x}}_k = \hat{\dot{x}}_{k-1} + \alpha_d (\dot{x}_k - \hat{\dot{x}}_{k-1})$$
2. 自适应截止频率：
   $$f_c = f_{c,\min} + \beta |\hat{\dot{x}}_k|, \qquad \alpha = \frac{1}{1 + f_s / (2\pi f_c)}$$
3. 一阶低通更新：
   $$y_k = y_{k-1} + \alpha (x_k - y_{k-1})$$

## 2. 使用示例

```c
#include "alg_filter_one_euro.h"

static ALG_OneEuro_t aim_yaw_filter;

void Init(void)
{
    /* min_cutoff = 1.5 Hz, beta = 0.05, d_cutoff = 1.0 Hz, dt = 1 ms */
    ALG_OneEuro_Init(&aim_yaw_filter, 1.5f, 0.05f, 1.0f, 0.001f);
}

float FilterYaw(float raw_yaw_rad)
{
    return ALG_OneEuro_Update(&aim_yaw_filter, raw_yaw_rad);
}
```

## 3. 调参建议

1. 先令 `beta = 0`，缓慢调小 `min_cutoff_hz` 直到静止抖动可接受；
2. 固定 `min_cutoff_hz`，逐步增大 `beta` 直到快速阶跃/跟踪时的滞后可接受；
3. `d_cutoff_hz` 一般保持 `1.0f` 即可；注意 `beta` 数值与输入量纲（rad 还是 deg）成反比。
