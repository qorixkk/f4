# `alg_slope` — 斜坡速度/位置规划器

本模块为纯 C++20 实现（头文件 `alg_slope.hpp`、实现文件 `alg_slope.cpp`，命名空间 `alg`），提供 `alg::Slope` 类。支持非对称加减速率（`increase_value` / `decrease_value`）与两种规划优先模式，常用于底盘平移/旋转速度规划与云台限速。

---

## 1. 两种规划优先模式（`alg::Slope::FirstMode`）

- `Slope::FirstMode::Real`（**真实值优先**）：若当前真实值 `nowReal()` 恰好夹在 `nowPlanning()` 与 `target()` 之间，则直接以 `nowReal()` 作为本周期起点推进，避免受外力助推或受阻后规划值与真实值脱节导致明显滞后。
- `Slope::FirstMode::Target`（**目标值优先**）：始终严格从上一拍规划值向 `target()` 匀速逼近（硬规划）。

---

## 2. 类接口说明（`alg::Slope`）

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `Slope() = default;` / `Slope(float increase_value, float decrease_value, FirstMode first_mode = FirstMode::Real)` | 默认构造或参数构造（负值/非法步长钳位为 0） |
| 初始化 | `void init(float increase_value, float decrease_value, FirstMode first_mode = FirstMode::Real)` | 重新初始化步长与模式并清空内部状态 |
| 复位 | `void reset(float value = 0.0f)` | 将规划值、输出和目标同步复位到 `value`，保留步长与模式 |
| 设置参数 | `void setTarget(float target)` / `void setNowReal(float now_real)` / `void setStep(float increase_value, float decrease_value)` | 更新目标、真实反馈或运行时修改加减速步长 |
| 计算推进 | `void calculate()` / `float update(float target, float now_real)` | 单周期推进或一步完成写入+计算并返回输出 |
| 只读查询 | `out()`, `target()`, `nowPlanning()`, `nowReal()`, `firstMode()` | 查询规划输出、目标及内部状态 |

---

## 3. C++20 使用示例

```cpp
#include "alg_slope.hpp"

static alg::Slope vx_slope;

void initVxSlope()
{
    // 每 1 ms 最大加速 0.004 m/s，最大减速 0.008 m/s，真实值优先
    vx_slope.init(0.004f, 0.008f, alg::Slope::FirstMode::Real);
}

float planVx(float target_vx, float real_vx)
{
    return vx_slope.update(target_vx, real_vx);
}
```
