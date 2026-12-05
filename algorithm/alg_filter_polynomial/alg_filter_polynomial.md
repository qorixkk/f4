# `alg_filter_polynomial` — 滑动多项式滤波与微分器

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），利用对称采样坐标上的 0~3 阶离散正交多项式在滑动窗口末端作等权最小二乘拟合，同时输出平滑后的原量及 1~3 阶时间导数（无需矩阵求逆，热路径仅做乘加）。

## 1. 特点与约束

- 支持拟合阶数 `polynomial_order` $\in \{0, 1, 2, 3\}$，窗口长度满足 `polynomial_order < window_size <= 33`；
- 窗口未填满前原量直通、导数为 0、`ALG_PolyFilter_IsReady()` 返回 `false`；
- 卷积采用 `(x[i] - now)` 差分形式，避免大偏置信号下的单精度浮点精度损失；
- 窗口末端求值存在固有相位延迟；角度信号需先展开（unwrap）为连续值。

## 2. 使用示例

```c
#include "alg_filter_polynomial.h"

static ALG_PolyFilter_t angle_diff;

void Init(void)
{
    /* 11 点窗口、1 ms 周期、2 阶多项式拟合（输出位置、速度、加速度） */
    ALG_PolyFilter_Init(&angle_diff, 11U, 0.001f, 2U);
}

void Step(float continuous_angle_rad)
{
    ALG_PolyFilter_Update(&angle_diff, continuous_angle_rad);
    if (ALG_PolyFilter_IsReady(&angle_diff))
    {
        float pos = angle_diff.out[0];
        float vel = angle_diff.out[1];
        float acc = angle_diff.out[2];
        (void)pos; (void)vel; (void)acc;
    }
}
```
