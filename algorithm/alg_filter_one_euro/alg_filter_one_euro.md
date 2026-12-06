# `alg_filter_one_euro` — One Euro 自适应低通滤波器

本模块为纯 C++20 实现（头文件 `alg_filter_one_euro.hpp`、实现文件 `alg_filter_one_euro.cpp`，命名空间 `alg`），提供 `alg::OneEuroFilter` 类。采用作者 2023 年修正版 One Euro 算法：信号慢变/静止时采用低截止频率强滤噪，信号快变时自动提高截止频率降低相位延迟，非常适合视觉自瞄目标角、遥控器摇杆及编码器噪声处理。

---

## 1. 核心原理

1. 速度估计与低通平滑（2023 修正版使用当前输入与上一拍滤波输出之差）：
   $$\dot{x}_k = (x_k - y_{k-1}) f_s, \qquad \hat{\dot{x}}_k = \hat{\dot{x}}_{k-1} + \alpha_d (\dot{x}_k - \hat{\dot{x}}_{k-1})$$
2. 自适应截止频率：
   $$f_c = f_{c,\min} + \beta |\hat{\dot{x}}_k|, \qquad \alpha = \frac{1}{1 + f_s / (2\pi f_c)}$$
3. 一阶低通更新：
   $$y_k = y_{k-1} + \alpha (x_k - y_{k-1})$$

---

## 2. 类接口说明（`alg::OneEuroFilter`）

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `OneEuroFilter() = default;` / `OneEuroFilter(float min_cutoff_hz, float beta, float d_cutoff_hz, float d_t)` | 默认构造或参数构造 |
| 初始化 | `bool init(float min_cutoff_hz, float beta, float d_cutoff_hz, float d_t)` | `min_cutoff_hz > 0`，`beta >= 0`，`d_cutoff_hz > 0`（常用 `1.0f`），`d_t > 0` |
| 复位 | `void reset(float value = 0.0f)` | 输入输出硬复位到 `value`，清零速度估计 |
| 分步更新 | `void setNow(float now)` / `void calculate()` | 写入新输入（忽略 NaN/Inf；首帧自动对齐）并计算 |
| 便捷更新 | `float update(float now)` | 等价于 `setNow(now)` + `calculate()` 并返回 `out()` |
| 只读查询 | `out()`, `derivativeOut()`, `now()`, `minCutoffHz()`, `beta()`, `samplingHz()`, `isInitialized()` | 查询滤波输出、变化率估计及配置参数 |

---

## 3. C++20 使用示例

```cpp
#include "alg_filter_one_euro.hpp"

static alg::OneEuroFilter aim_yaw_filter;

void initYawFilter()
{
    // min_cutoff = 1.5 Hz, beta = 0.05, d_cutoff = 1.0 Hz, dt = 1 ms
    aim_yaw_filter.init(1.5f, 0.05f, 1.0f, 0.001f);
}

float filterYaw(float raw_yaw_rad)
{
    return aim_yaw_filter.update(raw_yaw_rad);
}
```

---

## 4. 调参建议

1. 先令 `beta = 0`，缓慢调小 `min_cutoff_hz` 直到静止抖动可接受；
2. 固定 `min_cutoff_hz`，逐步增大 `beta` 直到快速阶跃/跟踪时的滞后可接受；
3. `d_cutoff_hz` 一般保持 `1.0f` 即可；注意 `beta` 数值与输入量纲（rad 还是 deg）成反比。
