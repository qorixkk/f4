# `alg_eso` — 一阶与二阶线性扩张状态观测器 (LESO)

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），无硬件与 RTOS 依赖，线程安全（无 `static` 局部状态）。既可作为 `alg_adrc` 的核心观测器，也可独立与 PID / SMC 组合使用，实现**无模型依赖的总扰动在线估计与前馈补偿**，以及**低噪声速度估计**。

---

## 1. 核心思想与特性

1. **总扰动扩张估计**：将外部负载、摩擦力、重力矩、参数摄动与未建模非线性动态统一合并为“总扰动 $f$”，扩张为系统的最高阶状态进行实时观测。
2. **带宽参数化（单旋钮调参）**：仅需设定观测器带宽 $\omega_o$（单位 $\text{rad/s}$）与名义控制增益 $b_0$，即可自动完成离散极点配置。
3. **ZOH 精确离散极点配置**：将所有离散误差极点配置在 $p = e^{-\omega_o d_t}$ 处，相比简单前向欧拉法在较高 $\omega_o d_t$ 下依然稳定不发散。
4. **现行观测器（Current Observer）**：每拍先根据上一拍实际控制量做一步预测，再用本拍测量值与预测值的残差即时校正，相位滞后比预测型观测器少一拍。
5. **数值安全与原子提交**：使用 `-expm1f()` 避免小步长精度损失；每拍计算经 `isfinite()` 校验后原子写回，异常输入不会污染历史状态。

---

## 2. 数学原理与离散公式

令采样周期为 $d_t > 0$，观测器带宽为 $\omega_o > 0$，定义离散极点与极点距：

$$
p = e^{-\omega_o d_t}, \qquad \beta = 1 - p = 1 - e^{-\omega_o d_t} \in (0, 1]
$$

### 2.1 一阶 LESO（`ALG_ESO_FirstOrder_t`）

适用于一阶被控对象（例如电机速度环、温度对象）：

$$
\dot{y} = b_0 u + f
$$

扩张状态取 $x_1 = y$，$x_2 = f$。将离散误差特征多项式配置为 $(z - p)^2$，可得现行观测器增益：

$$
l_1 = 1 - p^2 = \beta(2 - \beta), \qquad l_2 = \frac{(1 - p)^2}{d_t} = \frac{\beta^2}{d_t}
$$

单周期“预测-校正”更新方程（输入为本拍测量值 $y_k$ 与上一拍实际施加控制量 $u_{k-1}$）：

$$
\begin{aligned}
\hat{y}_{k|k-1} &= z_1[k-1] + \left(z_2[k-1] + b_0 u_{k-1}\right) d_t \\
e_k &= y_k - \hat{y}_{k|k-1} \\
z_1[k] &= \hat{y}_{k|k-1} + l_1 e_k \\
z_2[k] &= z_2[k-1] + l_2 e_k \\
u_{\text{comp}}[k] &= \frac{z_2[k]}{b_0}
\end{aligned}
$$

### 2.2 二阶 LESO（`ALG_ESO_SecondOrder_t`）

适用于二阶被控对象（例如云台/关节位置环、直线运动平台）：

$$
\ddot{y} = b_0 u + f
$$

扩张状态取 $x_1 = y$，$x_2 = \dot{y}$，$x_3 = f$。将离散误差特征多项式配置为 $(z - p)^3$，可得现行观测器增益：

$$
l_1 = 1 - p^3 = \beta(1 + p + p^2), \qquad l_2 = \frac{3}{2 d_t}\beta^2(1 + p), \qquad l_3 = \frac{\beta^3}{d_t^2}
$$

单周期 ZOH 匀加速预测与校正方程：

$$
\begin{aligned}
\Delta v &= \left(z_3[k-1] + b_0 u_{k-1}\right) d_t \\
\hat{y}_{k|k-1} &= z_1[k-1] + d_t \left(z_2[k-1] + \frac{1}{2}\Delta v\right) \\
e_k &= y_k - \hat{y}_{k|k-1} \\
z_1[k] &= \hat{y}_{k|k-1} + l_1 e_k \\
z_2[k] &= z_2[k-1] + \Delta v + l_2 e_k \\
z_3[k] &= z_3[k-1] + l_3 e_k \\
u_{\text{comp}}[k] &= \frac{z_3[k]}{b_0}
\end{aligned}
$$

### 2.3 扰动抵消原理

当上层控制器产生基准控制量 $u_0$ 后，将实际输出设为：

$$
u = u_0 - u_{\text{comp}} = u_0 - \frac{\hat{f}}{b_0}
$$

代入对象方程 $\ddot{y} = b_0 u + f$（或一阶 $\dot{y} = b_0 u + f$），得到近似的串联积分器标准型：

$$
\ddot{y} = b_0 u_0 + (f - \hat{f}) \approx b_0 u_0
$$

---

## 3. 结构体与参数说明

### 3.1 `ALG_ESO_FirstOrder_t`（一阶观测器）

| 字段 | 分类 | 含义 | 单位 / 约束 |
| :--- | :--- | :--- | :--- |
| `b0` | 配置缓存 | 名义控制增益 | 非零有限浮点数（物理单位为 $[y']/[u]$） |
| `b0_inv` | 配置缓存 | `1.0f / b0` | 只读内部缓存 |
| `d_t` | 配置缓存 | 固定采样周期 | 秒（s），须 $> 0$ |
| `l1`, `l2` | 配置缓存 | 离散极点配置增益 | 由 `Init` 自动计算 |
| `z1` | 输出状态 | 估计输出 $\hat{y}$ | 与测量值 `measurement` 同单位 |
| `z2` | 输出状态 | 估计总扰动 $\hat{f}$ | 与 $\dot{y}$ 同单位 |
| `compensation` | 输出状态 | 扰动补偿量 $z_2 / b_0$ | 与控制量 `u` 同单位（上层**减去**此值） |

### 3.2 `ALG_ESO_SecondOrder_t`（二阶观测器）

| 字段 | 分类 | 含义 | 单位 / 约束 |
| :--- | :--- | :--- | :--- |
| `b0` | 配置缓存 | 名义控制增益 | 非零有限浮点数（物理单位为 $[y'']/[u]$） |
| `b0_inv` | 配置缓存 | `1.0f / b0` | 只读内部缓存 |
| `d_t` | 配置缓存 | 固定采样周期 | 秒（s），须 $> 0$ |
| `l1`, `l2`, `l3` | 配置缓存 | 离散极点配置增益 | 由 `Init` 自动计算 |
| `z1` | 输出状态 | 估计位置 $\hat{y}$ | 与测量值 `measurement` 同单位 |
| `z2` | 输出状态 | 估计速度 $\hat{\dot{y}}$ | 与 $\dot{y}$ 同单位 |
| `z3` | 输出状态 | 估计总扰动 $\hat{f}$ | 与 $\ddot{y}$ 同单位 |
| `compensation` | 输出状态 | 扰动补偿量 $z_3 / b_0$ | 与控制量 `u` 同单位（上层**减去**此值） |

---

## 4. API 与使用示例

### 4.1 接口一览

- `bool ALG_ESO_FirstOrder_Init(ALG_ESO_FirstOrder_t *eso, float b0, float omega_o, float d_t)`
  初始化一阶 LESO，计算 `l1`, `l2` 并将状态清零。
- `bool ALG_ESO_FirstOrder_Reset(ALG_ESO_FirstOrder_t *eso, float initial_y)`
  复位一阶 LESO：`z1 = initial_y`，`z2 = 0`，`compensation = 0`。
- `bool ALG_ESO_FirstOrder_Update(ALG_ESO_FirstOrder_t *eso, float measurement, float applied_input)`
  执行一拍一阶观测更新。
- `bool ALG_ESO_SecondOrder_Init(ALG_ESO_SecondOrder_t *eso, float b0, float omega_o, float d_t)`
  初始化二阶 LESO，计算 `l1`, `l2`, `l3` 并将状态清零。
- `bool ALG_ESO_SecondOrder_Reset(ALG_ESO_SecondOrder_t *eso, float initial_y, float initial_dy)`
  复位二阶 LESO：`z1 = initial_y`，`z2 = initial_dy`，`z3 = 0`，`compensation = 0`。
- `bool ALG_ESO_SecondOrder_Update(ALG_ESO_SecondOrder_t *eso, float measurement, float applied_input)`
  执行一拍二阶观测更新。

### 4.2 完整 C 示例：一阶 ESO + 比例控制实现抗扰速度环（1 kHz）

```c
#include "alg_eso.h"

static ALG_ESO_FirstOrder_t vel_eso;
static float last_applied_current = 0.0f; /* 上一拍实际限幅后发出的电流指令 */

void VelLoop_Init(float init_speed_rad_s)
{
    /* 例如：1 A 电流产生约 50 rad/s^2 角加速度 => b0 = 50.0f
     * 观测器带宽 omega_o = 80 rad/s（约 12.7 Hz），采样周期 1 ms */
    ALG_ESO_FirstOrder_Init(&vel_eso, 50.0f, 80.0f, 0.001f);
    ALG_ESO_FirstOrder_Reset(&vel_eso, init_speed_rad_s);
    last_applied_current = 0.0f;
}

float VelLoop_Step_1ms(float target_speed, float measured_speed, bool enabled)
{
    if (!enabled)
    {
        ALG_ESO_FirstOrder_Reset(&vel_eso, measured_speed);
        last_applied_current = 0.0f;
        return 0.0f;
    }

    /* 1. 传入当前测量值与“上一拍实际施加”的控制量更新观测器 */
    ALG_ESO_FirstOrder_Update(&vel_eso, measured_speed, last_applied_current);

    /* 2. 名义比例控制 + 主动扰动抵消（减去 eso.compensation） */
    const float kp = 0.4f; /* 对应期望闭环带宽 omega_c = kp * b0 = 20 rad/s */
    float cmd = kp * (target_speed - vel_eso.z1) - vel_eso.compensation;

    /* 3. 执行器限幅，并保存限幅后的真实控制量供下一拍观测器使用 */
    cmd = alg_constrain_f32(cmd, -10.0f, 10.0f);
    last_applied_current = cmd;
    return cmd;
}
```

---

## 5. 工程调参步骤与常见坑点

### 推荐调参步骤
1. **估算 $b_0$**：
   - 物理法：对旋转电机位置环（二阶），$b_0 \approx K_t / J$（转矩常数除以转动惯量，或根据单位换算为“单位指令产生的角加速度”）；对速度环（一阶），同样是单位指令产生的角加速度。
   - 开环阶跃法：施加一个小的阶跃输入 $\Delta u$，记录初始加速度 $\ddot{y}_0$（或一阶初始斜率 $\dot{y}_0$），取 $b_0 \approx \ddot{y}_0 / \Delta u$。
   - **宁大勿小**：在工程上，$b_0$ 稍微估大（例如真实值的 $1.2 \sim 2$ 倍）通常比估小更稳定；$b_0$ 估得过小容易引发高频振荡。
2. **设定 $\omega_o$（单位为 $\text{rad/s}$，注意不是 Hz！）**：
   - 经验上取闭环控制器带宽的 $3 \sim 5$ 倍（$\omega_o \approx (3 \sim 5)\omega_c$）。
   - 同时受限于传感器噪声与采样率，一般要求 $\omega_o d_t \le 0.3$（1 kHz 环路通常在 $50 \sim 250\text{ rad/s}$ 之间调节）。
   - 从较小值开始逐步增大 $\omega_o$，直到扰动抑制速度满足要求且执行器不出现明显高频噪声抖动。
3. **验证观测器**：先不开扰动补偿（只观测不减 `compensation`），在上位机观察 `z1` 是否紧跟 `measurement`、`z2`（二阶时）是否平滑准确、`compensation` 符号是否与外力方向一致，确认无误后再接入补偿。

### 常见坑点
- **必须传入上一拍“实际施加”的控制量**：如果外部对控制量做了限幅、死区或强制置零，而传给 `applied_input` 的是限幅前的理论值，观测器会把“被限幅切掉的那部分力矩”误认为外部扰动并不断累加，引发严重饱和超调。
- **$\omega_o$ 单位是 $\text{rad/s}$ 而非 Hz**：若希望观测器截止频率为 $f_o$（Hz），应传入 $\omega_o = 2\pi f_o$。
- **使能瞬间记得用当前测量值 `Reset`**：若 `z1` 从 `0` 开始而传感器当前读数为 `3.14 rad`，首拍会产生巨大新息冲击，使 `z2`/`z3` 瞬间飙升。
- **补偿符号是“减”而非“加”**：对象模型定义为 $y^{(n)} = b_0 u + f$，因此 `compensation = f_hat / b0` 需要从控制量中**减去**（`u = u0 - eso.compensation`）。
- **过绕角度（Wrap-around）处理**：用于连续旋转角度（如 $0 \sim 2\pi$）时，须先对角度做展开（Unwrap）成连续多圈角度再送入 ESO，否则跳变点会被误判为无穷大阶跃扰动。
