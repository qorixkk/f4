# `alg_adrc` — 线性跟踪微分器 (TD) 与二阶线性自抗扰控制器 (LADRC)

本模块为纯 C++20 实现（头文件 `alg_adrc.hpp`、实现文件 `alg_adrc.cpp`，命名空间 `alg`），依赖同目录下的 `alg_eso.hpp`，无硬件与 RTOS 依赖，线程安全（无 `static` 局部状态）。适用于云台姿态控制、机械臂关节位置控制、电机单环位置控制等二阶系统的强抗扰、无超调高精度跟踪场景。

---

## 1. 核心特性

1. **临界阻尼线性跟踪微分器（`alg::TrackingDifferentiator`）**：把突变的阶跃设定值平滑为无超调的过渡曲线，并同步输出光滑的解析速度信号，避免直接微分目标导致的冲击。
2. **带宽参数化二阶 LADRC（`alg::LadrcSecondOrder`）**：只需调整 3 个物理意义清晰的旋钮——名义增益 $b_0$、控制器带宽 $\omega_c$、观测器带宽 $\omega_o$，即可自动完成观测器与反馈增益整定，无需分别凑 $K_p/K_i/K_d$。
3. **ZOH 精确离散化**：TD 与闭环反馈均基于零阶保持（ZOH）离散模型精确推导；TD 在小步长 $\omega d_t < 0.01$ 时自动切换泰勒展开，避免单精度浮点抵消误差。
4. **原生抗积分饱和与外部输入回传**：通过 `LadrcSecondOrder::calculateWithInput()` 支持传入经过外部二次限幅/覆盖后的真实执行器输入，彻底避免观测器饱和。
5. **数值安全保护**：任意环节出现 `NaN`/`Inf` 时安全归零输出并返回 `false`，不污染已初始化参数。

---

## 2. 核心原理与数学公式

### 2.1 临界阻尼线性跟踪微分器（`alg::TrackingDifferentiator`）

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

### 2.2 二阶线性自抗扰控制器（`alg::LadrcSecondOrder`）

针对二阶被控对象：

$$
\ddot{y} = b_0 u + f(y, \dot{y}, w, t)
$$

其中 $f$ 汇总了重力、摩擦、惯量变化与外部冲击等全部总扰动。LADRC 由三部分协同工作：

1. **内置二阶 LESO（`observer()`）**：以带宽 $\omega_o$ 实时估计位置 $z_1 \approx y$、速度 $z_2 \approx \dot{y}$、总扰动 $z_3 \approx f$ 及输入折算补偿量 $u_{\text{comp}} = z_3 / b_0$（详见 [alg_eso.md](../alg_eso/alg_eso.md)）。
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

## 3. 类接口与参数说明

### 3.1 `alg::TrackingDifferentiator`

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `TrackingDifferentiator() = default;` | 默认构造（需调用 `init` 后使用） |
| 带参构造 | `TrackingDifferentiator(float omega, float d_t)` | 构造并初始化临界阻尼线性跟踪微分器 |
| 初始化 | `bool init(float omega, float d_t)` | `omega > 0`（rad/s），`d_t > 0`（s），并将内部状态复位到 `0` |
| 复位 | `bool reset(float position = 0.0f)` | 保留离散系数，位置设为 `position`，速度清零 |
| 单拍更新 | `bool update(float target)` | 传入原始目标 $r[k]$；若出现 NaN/Inf 返回 `false` 并保持旧状态 |
| 只读状态 | `float position() const` / `float velocity() const` | 获取平滑目标位置 $v_1$ 与平滑目标速度 $v_2$ |

### 3.2 `alg::LadrcSecondOrder`

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `LadrcSecondOrder() = default;` | 默认构造（需调用 `init` 后使用） |
| 带参构造 | `LadrcSecondOrder(float b0, float omega_o, float omega_c, float out_max, float d_t)` | 构造并初始化二阶 LADRC |
| 初始化 | `bool init(float b0, float omega_o, float omega_c, float out_max, float d_t)` | `b0 != 0` 有限，`omega_o > 0`，`omega_c > 0`，`out_max > 0`，`d_t > 0` |
| 复位 | `bool reset(float position = 0.0f, float velocity = 0.0f)` | 复位内置 ESO（`z1=position, z2=velocity`）与 `ref_position=position`，清零 `ref_velocity` 和 `out` |
| 设置参考 | `void setRef(float position, float velocity = 0.0f)` | 设置本周期期望位置与速度前馈 |
| 常规计算 | `bool calculate(float measurement)` | 使用上一周期本控制器输出 `out()` 更新观测器并计算控制量 |
| 外部回传计算 | `bool calculateWithInput(float measurement, float applied_input)` | 外部存在二次限幅/覆盖时，显式传入上一周期实际施加控制量 $u[k-1]$ |
| 内置观测器 | `const EsoSecondOrder &observer() const` | 访问内置二阶 LESO（`z1()` / `z2()` / `z3()` / `compensation()`） |
| 只读参数/输出 | `kPosition()`, `kVelocity()`, `outMax()`, `refPosition()`, `refVelocity()`, `out()` | 查询离散反馈增益、限幅、参考量及限幅后控制输出 $u$ |

---

## 4. C++20 使用示例

### TD + 二阶 LADRC 实现云台 Pitch 轴位置控制（1 kHz）

```cpp
#include "alg_adrc.hpp"

static alg::TrackingDifferentiator pitch_td;
static alg::LadrcSecondOrder pitch_adrc;

void pitchAdrcInit(float current_angle_rad)
{
    constexpr float kDt     = 0.001f;  // 1 kHz 控制周期
    constexpr float kB0     = 40.0f;   // 1 单位控制量产生的角加速度 (rad/s^2)
    constexpr float kOmegaC = 25.0f;   // 闭环带宽 25 rad/s
    constexpr float kOmegaO = 100.0f;  // 观测器带宽 = 4 * omega_c
    constexpr float kOutMax = 10.0f;   // 最大输出电流 10 A

    pitch_td.init(30.0f, kDt);
    pitch_td.reset(current_angle_rad);

    pitch_adrc.init(kB0, kOmegaO, kOmegaC, kOutMax, kDt);
    pitch_adrc.reset(current_angle_rad, 0.0f);
}

float pitchAdrcStep1ms(float raw_target_rad, float measured_rad, float measured_vel, bool enabled)
{
    if (!enabled)
    {
        // 失能期间持续同步当前位置与速度，确保重新使能时无冲击
        pitch_td.reset(measured_rad);
        pitch_adrc.reset(measured_rad, measured_vel);
        return 0.0f;
    }

    // 1. 用 TD 将原始目标平滑为无超调轨迹及速度前馈
    pitch_td.update(raw_target_rad);

    // 2. 将平滑参考传入 LADRC，并执行观测与控制计算
    pitch_adrc.setRef(pitch_td.position(), pitch_td.velocity());
    if (!pitch_adrc.calculate(measured_rad))
    {
        return 0.0f;
    }
    return pitch_adrc.out();
}
```

> 若下游还叠加了保护限幅（如电机过温降额、电流死区或机械限位截断），请将实际发送给电机的 `applied_cmd` 缓存一拍，改调用 `pitch_adrc.calculateWithInput(measured_rad, last_applied_cmd)`。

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
- **单传感器与多传感器**：二阶 LADRC 仅依赖位置测量 `measurement` 即可通过 ESO 估计速度 `observer().z2()`；但若系统存在较大传动间隙或低分辨率编码器，高频段 $\omega_o$ 不宜过大。
- **外部二次限幅必须用 `calculateWithInput`**：如果电机输出被外部安全模块截断却仍调用 `calculate`，内置 ESO 会误以为施加了满额控制量，导致扰动估计 `observer().z3()` 畸变。
- **切勿忘记 `setRef`**：`reset()` 会将 `refVelocity()` 清零，而 `refPosition()` 同步为当前 `position`；每拍更新目标时需调用 `setRef()`。
- **角度过绕**：连续旋转轴须先展开为连续多圈角度再送入 TD 和 LADRC。
