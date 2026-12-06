# `alg_filter_polynomial` — 滑动多项式滤波与微分器

本模块为纯 C++20 实现（头文件 `alg_filter_polynomial.hpp`、实现文件 `alg_filter_polynomial.cpp`，命名空间 `alg`），提供 `alg::PolynomialFilter` 类。利用对称采样坐标上的 0~3 阶离散正交多项式在滑动窗口末端作等权最小二乘拟合，同时输出平滑后的原量及 1~3 阶时间导数（无需矩阵求逆，热路径仅做乘加）。

---

## 1. 特点与约束

- 支持拟合阶数 `polynomial_order` $\in \{0, 1, 2, 3\}$，窗口长度满足 `polynomial_order < window_size <= 33`；
- 静态常量：`kMaxWindowSize = 33U`、`kMaxOrder = 3U`、`kOrderCount = 4U`；
- 窗口未填满前原量直通、导数为 0、`isReady()` 返回 `false`；
- 卷积采用 `(x[i] - now)` 差分形式，避免大偏置信号下的单精度浮点精度损失；
- 窗口末端求值存在固有相位延迟；角度信号需先展开（unwrap）为连续值。

---

## 2. 类接口说明（`alg::PolynomialFilter`）

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `PolynomialFilter() = default;` / `PolynomialFilter(uint32_t window_size, float d_t, uint32_t polynomial_order)` | 默认构造或参数构造 |
| 初始化 | `bool init(uint32_t window_size, float d_t, uint32_t polynomial_order)` | 生成窗口末端最小二乘系数并清空历史 |
| 复位 | `void reset(float value = 0.0f)` | 清空窗口计数，将原量输出对齐到 `value`、导数清零（不伪造历史） |
| 分步更新 | `void setNow(float now)` / `void calculate()` | 写入新样本并推入环形缓冲更新各阶输出 |
| 便捷更新 | `float update(float now)` | 等价于 `setNow(now)` + `calculate()` 并返回平滑原量 `out(0)` |
| 状态查询 | `isReady()`, `out(std::size_t derivative_order = 0U)`, `outputs()`, `now()`, `windowSize()`, `polynomialOrder()`, `sampleCount()` | `out(0)` 为平滑原量，`out(1..3)` 为 1~3 阶导数 |

---

## 3. C++20 使用示例

```cpp
#include "alg_filter_polynomial.hpp"

static alg::PolynomialFilter angle_diff;

void initPolyDiff()
{
    // 11 点窗口、1 ms 周期、2 阶多项式拟合（输出位置、速度、加速度）
    angle_diff.init(11U, 0.001f, 2U);
}

void stepPolyDiff(float continuous_angle_rad)
{
    angle_diff.update(continuous_angle_rad);
    if (angle_diff.isReady())
    {
        const float pos = angle_diff.out(0);
        const float vel = angle_diff.out(1);
        const float acc = angle_diff.out(2);
        (void)pos;
        (void)vel;
        (void)acc;
    }
}
```
