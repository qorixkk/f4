# `alg_dob` — 一阶名义模型的 Q 滤波扰动观测器 (DOB)

本模块为纯 C++20 实现（头文件 `alg_dob.hpp`、实现文件 `alg_dob.cpp`，命名空间 `alg`），无硬件与 RTOS 依赖，线程安全（无 `static` 局部状态）。适用于可建模为一阶惯性系统的被控对象（如电机速度环、加热温控、气压/流量控制），常与 `alg::Pid` 并联组成“PID + DOB 复合控制”，在不破坏原反馈环路稳定裕度的前提下大幅提升抗负载扰动能力。

---

## 1. 核心特性

1. **输入端等效扰动直接输出**：直接估计与控制量 $u$ 同量纲的等效扰动 $\hat{d}$，上层控制器只需 `u = u_pid - d_hat` 即可抵消负载与模型误差。
2. **ZOH 精确离散逆模型**：基于一阶系统的零阶保持（ZOH）精确离散方程反演，避免简单欧拉差分在 $d_t / \tau$ 不可忽略时的增益畸变。
3. **二阶串联低通 Q 滤波器**：采用两节相同截止频率 $f_c$（Hz）的匹配极点一阶 IIR 低通串联，保证 $Q(z) P_n^{-1}(z)$ 严格正则且高频噪声滚降更快（$-40\text{ dB/dec}$）。
4. **低计算开销**：所有指数与除法在 `DobFirstOrder::init()` 中预计算，单拍更新仅需数次乘加运算，极适合 MCU 高频中断运行。

---

## 2. 核心原理与数学公式

### 2.1 一阶名义模型与 ZOH 离散逆模型

假设被控对象满足一阶名义微分方程：

$$
\tau \dot{y} + y = K (u + d)
$$

其中 $K$（`gain`）为稳态增益，$\tau$（`time_constant`）为时间常数，$u$ 为控制输入，$d$ 为折算到输入端的等效集总扰动（包含外部负载转矩、摩擦力及参数摄动）。

在采样周期 $d_t$ 内采用零阶保持（ZOH）离散化，令 $\alpha_m = 1 - e^{-d_t / \tau}$（代码中通过 `-std::expm1(-d_t / time_constant)` 计算）：

$$
y[k] = (1 - \alpha_m) y[k-1] + K \alpha_m \left(u[k-1] + d[k-1]\right)
$$

反解出本拍由名义逆模型推算的原始扰动估计 $d_{\text{raw}}[k]$：

$$
d_{\text{raw}}[k] = \frac{y[k] - y[k-1]}{K \alpha_m} + \frac{y[k-1]}{K} - u[k-1]
$$

### 2.2 二阶串联低通 Q 滤波器

由于逆模型包含一阶差分 $(y[k] - y[k-1])$，直接使用会放大高频传感器噪声。为此设计二阶串联低通滤波器 $Q(z) = Q_1(z) \cdot Q_1(z)$，每节采用匹配极点法：

$$
\alpha_q = 1 - e^{-2\pi f_c d_t}, \qquad 0 < f_c d_t < 0.5
$$

记合并后的差分增益 $g_{\text{diff}} = \dfrac{\alpha_q}{K \alpha_m}$，两级递推更新方程为：

$$
\begin{aligned}
q_1[k] &= q_1[k-1] + g_{\text{diff}} \left(y[k] - y[k-1]\right) + \alpha_q \left(\frac{y[k-1]}{K} - u[k-1] - q_1[k-1]\right) \\
\hat{d}[k] &= \hat{d}[k-1] + \alpha_q \left(q_1[k] - \hat{d}[k-1]\right)
\end{aligned}
$$

- **低频段（$f \ll f_c$）**：$Q(j\omega) \approx 1$，$\hat{d} \approx d$，外部恒定/缓变负载扰动被近乎完全抵消。
- **高频段（$f \gg f_c$）**：$|Q(j\omega)|$ 以二阶斜率衰减，高频测量噪声不会通过逆模型倒灌到执行器。

> **与一阶 ESO 的区别**：一阶 ESO 将对象视为纯积分器 $\dot{y} = b_0 u + f$（忽略了自身阻尼项 $-y/\tau$，把它一并算入扰动 $f$）；而 DOB 显式利用了已知的一阶惯性参数 $(K, \tau)$，在对象时间常数已知且阻尼明显时，动态扰动估计相位滞后更小、精度更高。

---

## 3. 类接口与参数说明（`alg::DobFirstOrder`）

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `DobFirstOrder() = default;` | 默认构造（需调用 `init` 后使用） |
| 带参构造 | `DobFirstOrder(float gain, float time_constant, float filter_hz, float d_t)` | 构造并初始化一阶名义模型 DOB |
| 初始化 | `bool init(float gain, float time_constant, float filter_hz, float d_t)` | 计算离散逆模型与 Q 滤波器参数，并复位内部状态 |
| 复位 | `void reset(float initial_now = 0.0f)` | 将 `pre_now` 置为 `initial_now`，清零两级滤波输出 |
| 单拍更新 | `float update(float now, float applied_input)` | 传入当前测量值 $y[k]$ 与上一拍实际施加控制量 $u[k-1]$，返回扰动估计 $\hat{d}$ |
| 只读查询 | `gainInv()`, `filterAlpha()`, `differenceGain()`, `preNow()`, `filterOut()`, `out()` | 查询预计算系数、上一拍测量值与两级滤波输出 |

`init` 入参约束：
- `gain`：有限非零浮点数（稳态时满足 `y_ss = gain * u_ss`）。
- `time_constant`：有限正数（秒），阶跃响应上升到稳态值 $63.2\%$ 所需时间。
- `filter_hz`：有限正数（Hz），且必须满足 `filter_hz * d_t < 0.5f`（低于奈奎斯特频率）。
- `d_t`：有限正数（秒），须与实际调用周期一致。

---

## 4. C++20 使用示例

### PID + DOB 复合速度环（1 kHz）

```cpp
#include "alg_common.hpp"
#include "alg_dob.hpp"
#include "alg_pid.hpp"

static alg::Pid speed_pid;
static alg::DobFirstOrder speed_dob;
static float last_applied_cmd = 0.0f;

void speedLoopInit(float init_speed)
{
    // 1. 初始化常规速度环 PID
    alg::Pid::Config pid_cfg{};
    pid_cfg.k_p       = 2.0f;
    pid_cfg.k_i       = 5.0f;
    pid_cfg.k_d       = 0.0f;
    pid_cfg.i_out_max = 3.0f;
    pid_cfg.out_max   = 10.0f;
    pid_cfg.d_t       = 0.001f;
    speed_pid.init(pid_cfg);

    // 2. 初始化 DOB：
    //    实测稳态 1 A 对应 120 rad/s => gain = 120.0f
    //    开环阶跃上升至 63.2% 耗时 0.15 s => time_constant = 0.15f
    //    Q 滤波器截止频率设为 20 Hz，采样周期 1 ms
    speed_dob.init(120.0f, 0.15f, 20.0f, 0.001f);
    speed_dob.reset(init_speed);
    last_applied_cmd = 0.0f;
}

float speedLoopStep1ms(float target_speed, float measured_speed, bool enabled)
{
    if (!enabled)
    {
        speed_pid.reset();
        speed_dob.reset(measured_speed);
        last_applied_cmd = 0.0f;
        return 0.0f;
    }

    // 1. 先用当前测量值与“上一拍实际施加”的控制量估计等效输入端扰动
    const float d_hat = speed_dob.update(measured_speed, last_applied_cmd);

    // 2. PID 输出减去扰动估计，形成前馈抵消
    const float u_pid = speed_pid.calculate(target_speed, measured_speed);
    const float u_cmd = alg::constrain(u_pid - d_hat, -10.0f, 10.0f);

    // 3. 记录实际限幅后的输出供下一拍 DOB 使用
    last_applied_cmd = u_cmd;
    return u_cmd;
}
```

---

## 5. 工程调参步骤与常见坑点

### 推荐调参步骤
1. **辨识一阶名义模型 $(K, \tau)$**：
   - 在空载状态下给对象施加一个恒定阶跃输入 $u_0$，记录稳态输出 $y_{\infty}$ 与达到 $0.632\,y_{\infty}$ 的时间 $t_{63}$；
   - 取 `gain` $= y_{\infty} / u_0$，`time_constant` $= t_{63}$。
   - 若系统本身近似纯积分器（如极低阻尼电机），可增大 $\tau$ 并同步按比例增大 $K$，使 $K / \tau \approx b_0$（控制加速度增益）。
2. **先开环观察 `d_hat`**：
   - 暂不把 `d_hat` 接入控制律，手动对电机施加外力/负载，观察上位机中 `speed_dob.out()` 是否与外力方向一致、数值与所需抵消电流接近。
3. **调节 Q 滤波器截止频率 `filter_hz`**：
   - 从较低频率开始（例如控制频率的 $1/50 \sim 1/100$，1 kHz 环路先试 $10 \sim 20\text{ Hz}$）；
   - 逐步提高 `filter_hz` 以加快抗扰响应；一旦发现电机高频噪声或抖动增大，或模型高频未建模动态引发共振，则回退 `filter_hz`。
4. **配合 PID 适当减小积分**：接入 DOB 后稳态静差和突加负载掉速主要由 DOB 承担，可适当降低原 PID 的 `k_i`，显著减小阶跃超调。

### 常见坑点
- **必须传入限幅后的 `applied_input`**：与 ESO 同理，如果执行器饱和后仍把未限幅的指令传给 `update()`，DOB 会把限幅差额误判为扰动并产生正反馈锁死。
- **补偿符号是“减”而非“加”**：模型定义为 $\tau \dot{y} + y = K(u + d)$，所以控制律必须是 `u = u_nominal - d_hat`。
- **注意 `filter_hz` 的单位是 Hz**：与 `alg_eso`/`alg_adrc` 使用 $\text{rad/s}$ 不同，本模块直接接收 Hz，内部已自动乘以 $2\pi$，且必须满足 `filter_hz < 0.5 / d_t`。
- **使能瞬间必须 `reset(current_measurement)`**：若 `preNow()` 仍为 `0` 而当前速度/温度不为 `0`，第一拍的 `(now - pre_now)` 会经 `differenceGain()` 放大产生巨大扰动毛刺。
- **不适用于纯二阶位置对象**：若对象是位置环（电流 $\to$ 位置，二阶双积分特性），请改用 `alg::EsoSecondOrder` 或 `alg::LadrcSecondOrder`。
