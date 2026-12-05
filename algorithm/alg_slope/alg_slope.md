# `alg_slope` — 斜坡速度/位置规划器

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），提供支持非对称加减速率的斜坡规划函数，常用于底盘平移/旋转速度规划与云台限速。

## 1. 两种规划优先模式

- `ALG_SLOPE_FIRST_REAL`（**真实值优先**）：若当前真实值 `now_real` 恰好夹在 `now_planning` 与 `target` 之间，则直接以 `now_real` 作为本周期起点推进，避免受外力助推或受阻后规划值与真实值脱节导致明显滞后。
- `ALG_SLOPE_FIRST_TARGET`（**目标值优先**）：始终严格从上一拍规划值向 `target` 匀速逼近（硬规划）。

## 2. 使用示例

```c
#include "alg_slope.h"

static ALG_Slope_t vx_slope;

void Init(void)
{
    /* 每 1 ms 最大加速 0.004 m/s，最大减速 0.008 m/s，真实值优先 */
    ALG_Slope_Init(&vx_slope, 0.004f, 0.008f, ALG_SLOPE_FIRST_REAL);
}

float PlanVx(float target_vx, float real_vx)
{
    return ALG_Slope_Update(&vx_slope, target_vx, real_vx);
}
```
