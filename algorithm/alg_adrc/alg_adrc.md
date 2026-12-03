# `alg_adrc` — 线性跟踪微分器 (TD) 与二阶线性自抗扰控制器 (LADRC)

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），依赖同目录下的 `alg_eso`，无硬件与 RTOS 依赖，线程安全（无 `static` 局部状态）。适用于云台姿态控制、机械臂关节位置控制、电机单环位置控制等二阶系统的强抗扰、无超调高精度跟踪场景。

---

## 1. 核心特性

1. **临界阻尼线性跟踪微分器（TD）**：把突变的阶跃设定值平滑为无超调的过渡曲线，并同步输出光滑的解析速度信号，避免直接微分目标导致的冲击。
2. **带宽参数化二阶 LADRC**：只需调整 3 个物理意义清晰的旋钮——名义增益 $b_0$、控制器带宽 $\omega_c$、观测器带宽 $\omega_o$，即可自动完成观测器与反馈增益整定，无需分别凑 $K_p/K_i/K_d$。
3. **ZOH 精确离散化**：TD 与闭环反馈均基于零阶保持（ZOH）离散模型精确推导；TD 在小步长 $\omega d_t < 0.01$ 时自动切换泰勒展开，避免单精度浮点抵消误差。
4. **原生抗积分饱和与外部输入回传**：通过 `ALG_LADRC_CalculateWithInput()` 支持传入经过外部二次限幅/覆盖后的真实执行器输入，彻底避免观测器饱和。
5. **数值安全保护**：任意环节出现 `NaN`/`Inf` 时安全归零输出并返回 `false`，不污染已初始化参数。

---

## 2. 核心原理与数学公式

### 2.1 临界阻尼线性跟踪微分器（`ALG_TD_t`）

连续域采用双实极点临界阻尼二阶系统：

$$
\dot{v}_1 = v_2, \qquad \dot{v}_2 = -\omega^2 (v_1 - r) - 2\omega v_2
$$

其传递函数为 $G(s) = \dfrac{\omega^2}{(s + \omega)^2}$，对阶跃输入单调收敛且**零超调**。令 $h = \omega d_t$，$p = e^{-h}$，对采样周期内常值目标 $r$ 做零阶保持（ZOH）精确离散化：

$$
\begin{aligned}
e &= r - v_1[k-1] \\
v_1[k] &= v_1[k-1] + g_p \cdot e + (d_t p) \cdot v_2[k-1] \\
v_2[k] &= (1 - h) p \cdot v_2[k-1] + (\omega h p) \cdot e
\end{aligned}
$$

其中位置增益 $g_p = 1 - e^{-h} - h e^{-h}$；当 $h < 0.01$ 时使用四阶泰勒展开避免浮点精度损失：

$$
g_p \approx h^2 \left(\frac{1}{2} - \frac{h}{3} + \frac{h^2}{8}\right)
$$

### 2.2 二阶线性自抗扰控制器（`ALG_LADRC_SecondOrder_t`）

针对二阶被控对象：

$$
\ddot{y} = b_0 u + f(y, \dot{y}, w, t)
$$

其中 $f$ 汇总了重力、摩擦、惯量变化与外部冲击等全部总扰动。LADRC 由三部分协同工作：

1. **内置二阶 LESO（`observer`）**：以带宽 $\omega_o$ 实时估计位置 $z_1 \approx y$、速度 $z_2 \approx \dot{y}$、总扰动 $z_3 \approx f$ 及输入折算补偿量 $u_{\text{comp}} = z_3 / b_0$（详见 [alg_eso.md](../alg_eso/alg_eso.md)）。
2. **离散带宽参数化状态反馈（LSEF）**：将离散闭环双极点配置在 $p_c = e^{-\omega_c d_t}$，令 $\beta_c = 1 - e^{-\omega_c d_t}$，$\text{rate} = \beta_c / d_t$：

$$
k_{\text{position}} = \frac{\text{rate}^2}{b_0} = \frac{(1 - e^{-\omega_c d_t})^2}{b_0 d_t^2}, \qquad k_{\text{velocity}} = \frac{\text{rate}}{b_0}\left(2 - \frac{1}{2}\beta_c\right) = \frac{(1 - e^{-\omega_c d_t})(3 + e^{-\omega_c d_t})}{2 b_0 d_t}
$$

> 当 $d_t \to 0$ 时，$k_{\text{position}} \to \omega_c^2 / b_0$，$k_{\text{velocity}} \to 2\omega_c / b_0$，即经典连续域临界阻尼 PD 控制律。

3. **扰动抵消与对称限幅**：

$$
u_{\text{raw}} = k_{\text{position}} (r - z_1) + k_{\text{velocity}} (\dot{r} - z_2) - \frac{z_3}{b_0}
$$

$$
u = \operatorname{clip}\!\left(u_{\text{raw}},\ -u_{\max},\ +u_{\max}\right)
$$

> 注意：LADRC 依靠 ESO 对总扰动 $z_3$ 的估计实现**无静差控制**，因此控制律中不需要传统 PID 的积分项（I），从结构上消除了积分滞后与大超调矛盾。

---

## 3. 结构体与参数说明

### 3.1 `ALG_TD_t`

| 字段 | 含义 | 说明 |
| :--- | :--- | :--- |
| `position_gain` | ZOH 位置误差增益 $1 - e^{-h} - h e^{-h}$ | `ALG_TD_Init` 自动计算 |
| `position_from_velocity` | ZOH 速度到位置转移系数 $d_t e^{-h}$ | `ALG_TD_Init` 自动计算 |
| `velocity_gain` | ZOH 位置误差到速度增益 $\omega h e^{-h}$ | `ALG_TD_Init` 自动计算 |
| `velocity_retention` | ZOH 速度保持系数 $(1 - h)e^{-h}$ | `ALG_TD_Init` 自动计算 |
| `position` | 输出：平滑后的目标位置 $v_1$ | 接入 `ALG_LADRC_SetRef` 的 `position` |
| `velocity` | 输出：平滑后的目标速度 $v_2$ | 接入 `ALG_LADRC_SetRef` 的 `velocity` |

### 3.2 `ALG_LADRC_SecondOrder_t`

| 字段 | 含义 | 约束 / 说明 |
| :--- | :--- | :--- |
| `observer` | 内置二阶 LESO 实例（`ALG_ESO_SecondOrder_t`） | 可读取 `observer.z1/z2/z3/compensation` 用于波形调试 |
| `k_position` | 离散位置反馈增益（已含 $1/b_0$） | `ALG_LADRC_Init` 自动计算 |
| `k_velocity` | 离散速度反馈增益（已含 $1/b_0$） | `ALG_LADRC_Init` 自动计算 |
| `out_max` | 对称输出幅值上限 | 必须 $> 0$ |
| `ref_position` | 当前期望目标位置 | 由 `ALG_LADRC_SetRef` 设置 |
| `ref_velocity` | 当前期望目标速度 | 由 `ALG_LADRC_SetRef` 设置 |
| `out` | 最近一次计算并限幅后的控制输出 $u$ | 失败时会被置为 `0.0f` |

---

## 4. API 与使用示例

### 4.1 接口一览

**跟踪微分器 TD：**
- `bool ALG_TD_Init(ALG_TD_t *td, float omega, float d_t)`
- `bool ALG_TD_Reset(ALG_TD_t *td, float position)`
- `bool ALG_TD_Update(ALG_TD_t *td, float target)`

**二阶 LADRC：**
- `bool ALG_LADRC_Init(ALG_LADRC_SecondOrder_t *adrc, float b0, float omega_o, float omega_c, float out_max, float d_t)`
- `bool ALG_LADRC_Reset(ALG_LADRC_SecondOrder_t *adrc, float position, float velocity)`
- `void ALG_LADRC_SetRef(ALG_LADRC_SecondOrder_t *adrc, float position, float velocity)`
- `bool ALG_LADRC_Calculate(ALG_LADRC_SecondOrder_t *adrc, float measurement)`
- `bool ALG_LADRC_CalculateWithInput(ALG_LADRC_SecondOrder_t *adrc, float measurement, float applied_input)`

### 4.2 完整 C 示例：TD + 二阶 LADRC 实现云台 Pitch 轴位置控制（1 kHz）

```c
#include "alg_adrc.h"

static ALG_TD_t pitch_td;
static ALG_LADRC_SecondOrder_t pitch_adrc;

void Pitch_ADRC_Init(float current_angle_rad)
{
    const float d_t     = 0.001f;  /* 1 kHz 控制周期 */
    const float b0      = 40.0f;   /* 1 单位控制量产生的角加速度 (rad/s^2) */
    const float omega_c = 25.0f;   /* 闭环带宽 25 rad/s */
    const float omega_o = 100.0f;  /* 观测器带宽 = 4 * omega_c */
    const float out_max = 10.0f;   /* 最大输出电流 10 A */

    ALG_TD_Init(&pitch_td, 30.0f, d_t);
    ALG_TD_Reset(&pitch_td, current_angle_rad);

    ALG_LADRC_Init(&pitch_adrc, b0, omega_o, omega_c, out_max, d_t);
    ALG_LADRC_Reset(&pitch_adrc, current_angle_rad, 0.0f);
}

float Pitch_ADRC_Step_1ms(float raw_target_rad, float measured_rad, float measured_vel, bool enabled)
{
    if (!enabled)
    {
        /* 失能期间持续同步当前位置与速度，确保重新使能时无冲击 */
        ALG_TD_Reset(&pitch_td, measured_rad);
        ALG_LADRC_Reset(&pitch_adrc, measured_rad, measured_vel);
        return 0.0f;
    }

    /* 1. 用 TD 将原始目标平滑为无超调轨迹及速度前馈 */
    ALG_TD_Update(&pitch_td, raw_target_rad);

    /* 2. 将平滑参考传入 LADRC，并执行观测与控制计算 */
    ALG_LADRC_SetRef(&pitch_adrc, pitch_td.position, pitch_td.velocity);
    if (!ALG_LADRC_Calculate(&pitch_adrc, measured_rad))
    {
        return 0.0f;
    }
    return pitch_adrc.out;
}
```

> 若下游还叠加了保护限幅（如电机过温降额、电流死区或机械限位截断），请将实际发送给电机的 `applied_cmd` 缓存一拍，改调用 `ALG_LADRC_CalculateWithInput(&pitch_adrc, measured_rad, last_applied_cmd)`。

---

## 5. 工程调参步骤与常见坑点

### 推荐调参步骤（高志强带宽参数化法）
1. **估算名义增益 $b_0$**：通过物理参数 $K_t / J$ 或小幅开环阶跃估算，初期可取估算值的 $1.5 \sim 2$ 倍（偏大更安全）。
2. **选定初始带宽**：先取较保守的 $\omega_c$（例如 $10 \sim 20\text{ rad/s}$），观测器带宽取 $\omega_o = (3 \sim 5)\omega_c$。
3. **逐步提升 $\omega_c$ 与 $\omega_o$**：
   - 同步增大 $\omega_c$ 和 $\omega_o$（保持 $\omega_o / \omega_c \approx 3 \sim 5$），直到阶跃响应速度与抗扰刚度满足要求；
   - 若开始出现高频嗡鸣/噪声抖动，说明 $\omega_o$ 过高，应适当降低 $\omega_o$ 或适当调大 $b_0$。
4. **微调 $b_0$**：若阶跃响应偏慢且无振荡，可略微减小 $b_0$；若响应偏硬、易高频振荡，可略微增大 $b_0$。
5. **配置 TD 带宽 $\omega$**：大角度阶跃时若仍希望柔化启动加速度，将 TD 带宽设为略大于或接近 $\omega_c$（例如 $(1 \sim 2)\omega_c$）。

### 常见坑点
- **$\omega_c$、$\omega_o$、TD 的 $\omega$ 单位全部是 $\text{rad/s}$**：不是 Hz（$1\text{ Hz} = 2\pi \approx 6.283\text{ rad/s}$）。
- **单传感器与多传感器**：二阶 LADRC 仅依赖位置测量 `measurement` 即可通过 ESO 估计速度 `z2`；但若系统存在较大传动间隙或低分辨率编码器，高频段 $\omega_o$ 不宜过大。
- **外部二次限幅必须用 `CalculateWithInput`**：如果电机输出被外部安全模块截断却仍调用 `ALG_LADRC_Calculate`，内置 ESO 会误以为施加了满额控制量，导致扰动估计 `z3` 畸变。
- **切勿忘记 `ALG_LADRC_SetRef`**：`ALG_LADRC_Reset` 会将 `ref_velocity` 清零，而 `ref_position` 同步为当前 `position`；每拍更新目标时需调用 `ALG_LADRC_SetRef`。
- **角度过绕**：连续旋转轴须先展开为连续多圈角度再送入 TD 和 LADRC。
