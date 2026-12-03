# `alg_smc` — 单轴二阶线性滑模 + 饱和边界层滑模控制器 (SMC)

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），无硬件与 RTOS 依赖，线程安全（无 `static` 局部状态）。面向存在强非线性、参数摄动或大幅外部冲击的二阶机电系统（如机械臂关节、云台、直驱电机位置环），提供对匹配不确定性具备强鲁棒性的滑模变结构控制。

---

## 1. 核心特性

1. **线性滑模面 + 指数趋近律**：结合线性趋近项 $k s$（大误差快速收敛）与切换趋近项 $\eta \operatorname{sat}(s/\Phi)$（小误差强鲁棒抗扰）。
2. **饱和边界层削弱抖振**：以连续饱和函数 $\operatorname{sat}(s/\Phi)$ 替代不连续符号函数 $\operatorname{sgn}(s)$，在 $|s| \le \Phi$ 边界层内平滑过渡为高增益线性反馈，显著降低电机高频啸叫与机械磨损。
3. **支持标称动力学前馈与时变增益**：通过 `ALG_SMC_SetModel()` 接入重力/阻尼模型或 ESO 扰动估计，通过 `ALG_SMC_SetGain()` 在线更新时变惯量倒数，从而大幅减小所需的切换增益 $\eta$。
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

## 3. 结构体与参数说明 (`ALG_SMC_t`)

| 字段 | 分类 | 含义 | 单位 / 约束 |
| :--- | :--- | :--- | :--- |
| `lambda` | 配置参数 | 滑模面斜率系数 $\lambda$ | $\text{1/s}$，须 $> 0$ |
| `k` | 配置参数 | 线性指数趋近增益 $k$ | $\text{1/s}$，须 $\ge 0$（`0` 关闭指数项） |
| `eta` | 配置参数 | 切换趋近增益 $\eta$ | 与 $\ddot{y}$ 同单位，须 $> 0$ |
| `boundary` | 配置参数 | 饱和边界层半宽 $\Phi$ | 与 $s$（即 $\dot{y}$）同单位，须 $> 0$ |
| `gain` | 配置参数 | 名义输入增益 $g$ | 非零有限浮点数（物理单位为 $[\ddot{y}]/[u]$） |
| `gain_inv` | 内部缓存 | `1.0f / gain` | 由 `Init` / `SetGain` 自动维护 |
| `out_max` | 配置参数 | 对称输出幅值上限 | 须 $\ge 0$（`0.0f` 表示关闭限幅） |
| `target` | 输入 | 期望位置 $y_d$ | 由 `ALG_SMC_SetTarget` 设置 |
| `target_dot` | 输入 | 期望速度 $\dot{y}_d$ | 由 `ALG_SMC_SetTarget` 设置 |
| `target_ddot` | 输入 | 期望加速度 $\ddot{y}_d$ | 由 `ALG_SMC_SetTarget` 设置 |
| `now` | 输入 | 当前测量位置 $y$ | 由 `ALG_SMC_SetNow` 设置 |
| `now_dot` | 输入 | 当前测量速度 $\dot{y}$ | 由 `ALG_SMC_SetNow` 设置 |
| `model` | 输入 | 已知标称动力学项 $f_{\text{model}}$ | 由 `ALG_SMC_SetModel` 设置（默认 `0.0f`） |
| `surface` | 输出 | 最近一次计算的滑模面值 $s$ | 调试时重点观察其是否收敛到 $[-\Phi, +\Phi]$ |
| `out` | 输出 | 最近一次计算的限幅后控制输出 $u$ | `ALG_SMC_Calculate` 返回值 |

---

## 4. API 与使用示例

### 4.1 接口一览

- `bool ALG_SMC_Init(ALG_SMC_t *smc, float lambda, float k, float eta, float boundary, float gain, float out_max)`
  校验参数并初始化控制器，清空所有输入/输出字段。
- `void ALG_SMC_SetGain(ALG_SMC_t *smc, float gain)`
  在线更新时变控制增益 `gain` 与 `gain_inv`。
- `void ALG_SMC_SetTarget(ALG_SMC_t *smc, float target, float target_dot, float target_ddot)`
  设置本周期目标位置、速度、加速度。
- `void ALG_SMC_SetNow(ALG_SMC_t *smc, float now, float now_dot)`
  设置本周期测量位置与速度。
- `void ALG_SMC_SetModel(ALG_SMC_t *smc, float model)`
  设置本周期已知标称加速度项（如重力补偿或 ESO 扰动估计 `eso.z3`）。
- `float ALG_SMC_Calculate(ALG_SMC_t *smc)`
  执行一次滑模控制律计算并返回 `smc->out`。

### 4.2 完整 C 示例：单轴关节位置控制（配合重力前馈）

```c
#include "alg_smc.h"
#include <math.h>

static ALG_SMC_t joint_smc;

void Joint_SMC_Init(void)
{
    /* 参数示例（角度单位 rad，角速度 rad/s，控制量电流 A）：
     * lambda   = 15.0f  -> 滑模面时间常数 ~67 ms
     * k        = 10.0f  -> 指数趋近增益
     * eta      = 25.0f  -> 切换增益（需大于未建模扰动加速度上界 rad/s^2）
     * boundary = 0.5f   -> 边界层半宽 0.5 rad/s
     * gain     = 40.0f  -> 1 A 对应 40 rad/s^2
     * out_max  = 10.0f  -> 最大电流 10 A */
    ALG_SMC_Init(&joint_smc, 15.0f, 10.0f, 25.0f, 0.5f, 40.0f, 10.0f);
}

float Joint_SMC_Step(float target_rad, float target_vel, float target_acc,
                     float meas_rad, float meas_vel, bool enabled)
{
    if (!enabled)
    {
        return 0.0f;
    }

    /* 可选：输入已知重力加速度项（例如 -m*g*L/J * cos(theta)），大幅减轻切换项负担 */
    const float gravity_acc = -9.8f * cosf(meas_rad);
    ALG_SMC_SetModel(&joint_smc, gravity_acc);

    /* 写入期望轨迹与当前测量状态 */
    ALG_SMC_SetTarget(&joint_smc, target_rad, target_vel, target_acc);
    ALG_SMC_SetNow(&joint_smc, meas_rad, meas_vel);

    /* 计算限幅后的电流指令 */
    return ALG_SMC_Calculate(&joint_smc);
}
```

> **进阶用法（SMC + ESO 复合抗扰）**：若希望既保留滑模的强鲁棒性又进一步降低抖振，可将 `alg_eso` 估计出的总扰动 `eso.z3` 传入 `ALG_SMC_SetModel(&joint_smc, eso.z3)`，此时 `eta` 只需覆盖观测残差上界即可，可大幅减小 $\eta$！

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
5. **接入 `model` 前馈**：对重力矩或摩擦明显的轴，先通过 `ALG_SMC_SetModel()` 补偿已知动力学，再把 `eta` 降下来，可同时获得更高精度与更低噪声。

### 常见坑点
- **速度信号 `now_dot` 质量至关重要**：滑模面 $s = \dot{e} + \lambda e$ 直接使用 `now_dot`，若由低分辨率编码器直接差分产生，噪声会被 `(lambda + k + eta/boundary)` 剧烈放大。建议优先使用陀螺仪角速度、高频 M/T 法测速，或经过低通/二阶 ESO 估计的速度 `z2`。
- **`boundary` 过小引发高频抖振**：边界层内等效速度反馈增益包含 $\eta / \Phi$；当 $\Phi$ 过小而 $\eta$ 较大时，会激发离散采样延迟与机械柔性共振。
- **阶跃目标请配合 `ALG_TD_t`**：直接给 `target` 施加大幅阶跃且 `target_dot = 0` 会使控制量瞬间打满；串联 `alg_adrc` 中的 `ALG_TD_t` 提供平滑的 `(position, velocity)` 可显著改善大角度响应品质。
- **`eta` 与 `model` 的单位是加速度量纲**：不是电流/力矩量纲，控制律最后才会统一乘以 `1 / gain` 折算为控制量 $u$。
- **稳态静差权衡**：引入饱和边界层后，存在常值扰动 $d$ 时边界层内会残留约 $|e_{\text{ss}}| \le \dfrac{\Phi |d|}{\lambda \eta}$ 的微小静差；可通过增大 $\eta$、适当减小 $\Phi$，或结合 `ALG_SMC_SetModel(eso.z3)` 消除静差。
