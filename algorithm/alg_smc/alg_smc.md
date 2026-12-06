# `alg_smc` — 单轴二阶线性滑模 + 饱和边界层滑模控制器 (SMC)

本模块为纯 C++20 实现（头文件 `alg_smc.hpp`、实现文件 `alg_smc.cpp`，命名空间 `alg`），提供 `alg::Smc` 类。无硬件与 RTOS 依赖，线程安全（无 `static` 局部状态）。面向存在强非线性、参数摄动或大幅外部冲击的二阶机电系统（如机械臂关节、云台、直驱电机位置环），提供对匹配不确定性具备强鲁棒性的滑模变结构控制。

---

## 1. 核心特性

1. **线性滑模面 + 指数趋近律**：结合线性趋近项 $k s$（大误差快速收敛）与切换趋近项 $\eta \operatorname{sat}(s/\Phi)$（小误差强鲁棒抗扰）。
2. **饱和边界层削弱抖振**：以连续饱和函数 $\operatorname{sat}(s/\Phi)$ 替代不连续符号函数 $\operatorname{sgn}(s)$，在 $|s| \le \Phi$ 边界层内平滑过渡为高增益线性反馈，显著降低电机高频啸叫与机械磨损。
3. **支持标称动力学前馈与时变增益**：通过 `Smc::setModel()` 接入重力/阻尼模型或 ESO 扰动估计，通过 `Smc::setGain()` 在线更新时变惯量倒数，从而大幅减小所需的切换增益 $\eta$。
4. **纯无状态代数控制律**：内部无积分器、无时间步长 `d_t` 依赖，天然不存在积分饱和（Windup）问题，也不受变周期调度影响。

---

## 2. 核心原理与数学公式

### 2.1 二阶对象模型

假设单轴二阶被控对象满足：

$$
\ddot{y} = f_{\text{model}} + g \cdot u + d
$$

其中 $f_{\text{model}}$（`model`）为已知标称动力学加速度项，$g$（`gain`，非零）为名义控制增益，$d$ 为未知有界集总扰动（假设 $|d| \le D_{\max}$）。

### 2.2 线性滑模面

定义跟踪误差与线性滑模面（$\lambda > 0$）：

$$
e = y_d - y, \qquad \dot{e} = \dot{y}_d - \dot{y}
$$

$$
s = \dot{e} + \lambda e
$$

当系统状态到达并保持在滑模面 $s = 0$ 上时，误差满足一阶齐次方程 $\dot{e} + \lambda e = 0$，以时间常数 $1/\lambda$ 指数收敛至零，动态品质完全由 $\lambda$ 决定，与未知扰动 $d$ 无关。

### 2.3 指数趋近律与饱和边界层

为保证有限时间到达滑模面并削弱抖振，令滑模面满足指数趋近律：

$$
\dot{s} = -k s - \eta \operatorname{sat}\!\left(\frac{s}{\Phi}\right), \qquad k \ge 0,\quad \eta > 0,\quad \Phi > 0
$$

其中 $\Phi$（`boundary`）为边界层半宽，饱和函数定义为：

$$
\operatorname{sat}(x) = \operatorname{clip}(x, -1, 1) =
\begin{cases}
+1, & x > 1 \\
x, & |x| \le 1 \\
-1, & x < -1
\end{cases}
$$

### 2.4 控制律与鲁棒稳定性条件

对 $s = \dot{e} + \lambda e$ 求导并代入对象模型：

$$
\dot{s} = \ddot{y}_d - \ddot{y} + \lambda \dot{e} = \ddot{y}_d - f_{\text{model}} - g u - d + \lambda \dot{e}
$$

取总控制律（等效控制 + 趋近控制）：

$$
u_{\text{raw}} = \frac{1}{g} \left[ \underbrace{\ddot{y}_d - f_{\text{model}} + \lambda \dot{e}}_{\text{等效控制}} + \underbrace{k s + \eta \operatorname{sat}\!\left(\frac{s}{\Phi}\right)}_{\text{趋近控制}} \right]
$$

若 `out_max > 0`，执行对称限幅 $u = \operatorname{clip}(u_{\text{raw}}, -u_{\max}, +u_{\max})$。

**Lyapunov 到达条件**：取 $V = \frac{1}{2} s^2$，在边界层外 $|s| > \Phi$ 时：

$$
\dot{V} = s \dot{s} = -k s^2 - \eta |s| - s d \le -k s^2 - (\eta - D_{\max}) |s|
$$

只要选取切换增益 **$\eta > D_{\max}$**，系统就能保证在有限时间内收敛进入边界层 $|s| \le \Phi$ 内。

---

## 3. 类接口与参数说明（`alg::Smc`）

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `Smc() = default;` / `Smc(float lambda, float k, float eta, float boundary, float gain, float out_max = 0.0f)` | 默认构造或参数构造 |
| 初始化 | `bool init(float lambda, float k, float eta, float boundary, float gain, float out_max = 0.0f)` | `lambda > 0`, `k >= 0`, `eta > 0`, `boundary > 0`, `gain != 0` 有限，`out_max >= 0`（`0` 不限幅） |
| 在线改增益 | `void setGain(float gain)` | 在线更新时变控制增益 `gain`（自动刷新 `gainInv()`） |
| 设置目标 | `void setTarget(float target, float target_dot = 0.0f, float target_ddot = 0.0f)` | 设置期望位置、速度、加速度前馈 |
| 设置测量 | `void setNow(float now, float now_dot = 0.0f)` | 设置当前测量位置与速度 |
| 设置标称模型 | `void setModel(float model)` | 设置已知标称动力学加速度项（如重力补偿或 `eso.z3()`） |
| 控制计算 | `float calculate()` | 执行一次滑模控制律计算，返回限幅后控制输出 `out()` |
| 只读查询 | `lambda()`, `k()`, `eta()`, `boundary()`, `gain()`, `gainInv()`, `outMax()`, `target()`, `targetDot()`, `targetDdot()`, `now()`, `nowDot()`, `model()`, `surface()`, `out()` | 查询参数、输入、滑模面值 $s$ 及控制输出 $u$ |

---

## 4. C++20 使用示例

### 单轴关节位置控制（配合重力前馈）

```cpp
#include "alg_smc.hpp"
#include <cmath>

static alg::Smc joint_smc;

void jointSmcInit()
{
    // 参数示例（角度单位 rad，角速度 rad/s，控制量电流 A）：
    // lambda   = 15.0f  -> 滑模面时间常数 ~67 ms
    // k        = 10.0f  -> 指数趋近增益
    // eta      = 25.0f  -> 切换增益（需大于未建模扰动加速度上界 rad/s^2）
    // boundary = 0.5f   -> 边界层半宽 0.5 rad/s
    // gain     = 40.0f  -> 1 A 对应 40 rad/s^2
    // out_max  = 10.0f  -> 最大电流 10 A
    joint_smc.init(15.0f, 10.0f, 25.0f, 0.5f, 40.0f, 10.0f);
}

float jointSmcStep(float target_rad, float target_vel, float target_acc,
                   float meas_rad, float meas_vel, bool enabled)
{
    if (!enabled)
    {
        return 0.0f;
    }

    // 可选：输入已知重力加速度项（例如 -m*g*L/J * cos(theta)），大幅减轻切换项负担
    const float gravity_acc = -9.8f * std::cos(meas_rad);
    joint_smc.setModel(gravity_acc);

    // 写入期望轨迹与当前测量状态
    joint_smc.setTarget(target_rad, target_vel, target_acc);
    joint_smc.setNow(meas_rad, meas_vel);

    // 计算限幅后的电流指令
    return joint_smc.calculate();
}
```

> **进阶用法（SMC + ESO 复合抗扰）**：若希望既保留滑模的强鲁棒性又进一步降低抖振，可将 `alg::EsoSecondOrder` 估计出的总扰动 `eso.z3()` 传入 `joint_smc.setModel(eso.z3())`，此时 `eta` 只需覆盖观测残差上界即可，可大幅减小 $\eta$！

---

## 5. 工程调参步骤与常见坑点

### 推荐调参步骤
1. **确定名义增益 `gain`**：与 ESO/LADRC 的 $b_0$ 含义相同（单位控制量产生的角加速度），先按 $K_t / J$ 或开环阶跃估算。
2. **设定 `lambda`**：决定进入滑模面后的响应快慢（近似等效于位置环带宽 $\text{rad/s}$），从保守值开始（如 $5 \sim 15\text{ s}^{-1}$）。
3. **先设较大 `boundary`，再调 `eta` 与 `k`**：
   - 先将 `boundary` 设宽一些（例如 $1.0 \sim 2.0\text{ rad/s}$），避免一上电就剧烈抖振；
   - 增大 `eta` 使其足以克服最大静摩擦/重力/负载扰动；
   - 增大 `k` 加快大误差时的趋近速度。
4. **逐步收窄 `boundary`**：在保证电机无明显高频啸叫与电流抖振的前提下，逐步减小 `boundary` 以压缩稳态误差。
5. **接入 `model` 前馈**：对重力矩或摩擦明显的轴，先通过 `setModel()` 补偿已知动力学，再把 `eta` 降下来，可同时获得更高精度与更低噪声。

### 常见坑点
- **速度信号 `now_dot` 质量至关重要**：滑模面 $s = \dot{e} + \lambda e$ 直接使用 `now_dot`，若由低分辨率编码器直接差分产生，噪声会被 `(lambda + k + eta/boundary)` 剧烈放大。建议优先使用陀螺仪角速度、高频 M/T 法测速，或经过低通/二阶 ESO 估计的速度 `z2()`。
- **`boundary` 过小引发高频抖振**：边界层内等效速度反馈增益包含 $\eta / \Phi$；当 $\Phi$ 过小而 $\eta$ 较大时，会激发离散采样延迟与机械柔性共振。
- **阶跃目标请配合 `alg::TrackingDifferentiator`**：直接给 `target` 施加大幅阶跃且 `target_dot = 0` 会使控制量瞬间打满；串联 `alg_adrc.hpp` 中的 `TrackingDifferentiator` 提供平滑的 `(position(), velocity())` 可显著改善大角度响应品质。
- **`eta` 与 `model` 的单位是加速度量纲**：不是电流/力矩量纲，控制律最后才会统一乘以 `1 / gain` 折算为控制量 $u$。
- **稳态静差权衡**：引入饱和边界层后，存在常值扰动 $d$ 时边界层内会残留约 $|e_{\text{ss}}| \le \dfrac{\Phi |d|}{\lambda \eta}$ 的微小静差；可通过增大 $\eta$、适当减小 $\Phi$，或结合 `setModel(eso.z3())` 消除静差。
