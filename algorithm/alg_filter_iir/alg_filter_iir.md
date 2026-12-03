# `alg_filter_iir` — 一阶低通 / 二阶陷波 / 二阶低通 IIR 滤波器

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），无硬件与 RTOS 依赖，无全局状态（天然线程安全），提供三类嵌入式控制最常用的无限脉冲响应（IIR）数字滤波器：

1. **一阶 IIR 低通（`ALG_IIR_FirstOrder_t`）**：匹配极点法，$-20\text{ dB/dec}$ 滚降，计算量极低（每拍 1 乘 2 加），适合 PID 微分滤波、编码器速度平滑、ADC 采样去噪。
2. **二阶 IIR 陷波（`ALG_IIR_Notch_t`）**：归一化 Biquad 直接 I 型，精准抑制单一窄带频率，适合消除云台/机械臂结构共振峰、电机齿槽谐波或工频干扰。
3. **二阶 IIR 低通（`ALG_IIR_LPF2_t`）**：归一化 Biquad 直接 I 型，$-40\text{ dB/dec}$ 滚降，通过品质因数 $Q$ 可灵活配置巴特沃斯（最平坦）、临界阻尼（无超调）或贝塞尔响应，适合 IMU 陀螺仪/加速度计预处理与电机高频噪声抑制。

---

## 1. 核心原理与数学公式

### 1.1 一阶 IIR 低通（匹配极点法）

连续域一阶低通滤波器传递函数为 $H(s) = \frac{\omega_c}{s + \omega_c}$，极点在 $s = -\omega_c = -2\pi f_c$。经零阶保持 / 匹配极点映射 $z = e^{s T_s}$（$T_s = 1 / f_s$）后，离散滤波系数为：

$$\alpha = 1 - \exp\!\left(-\frac{2\pi f_c}{f_s}\right), \quad \alpha \in [0, 1]$$

其中 $f_c$ 会先被限幅到奈奎斯特区间 $[0, f_s / 2]$。单周期差分方程写作增量形式：

$$y[k] = y[k-1] + \alpha \bigl(x[k] - y[k-1]\bigr)$$

- 当 $f_c \ll f_s$ 时，$\alpha \approx 2\pi f_c / f_s$；
- 当 $f_c \le 0$ 或参数非法时，退化为 $\alpha = 1$（直通模式 $y[k] = x[k]$）。

---

### 1.2 二阶 Biquad 直接 I 型结构

二阶陷波与二阶低通共享统一的归一化双二阶（Biquad）差分方程：

$$H(z) = \frac{b_0 + b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}}$$

$$y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]$$

其中数字角频率与阻尼中间量定义为：

$$\omega_0 = \frac{2\pi f_0}{f_s}, \qquad \alpha = \frac{\sin\omega_0}{2 Q}, \qquad a_0 = 1 + \alpha$$

参数必须满足 $0 < f_0 < f_s / 2$ 且 $Q > 0$；任一条件不满足时自动退化为全通直通（$b_0 = 1, b_1 = b_2 = a_1 = a_2 = 0$）。

#### 二阶陷波（`ALG_IIR_Notch_t`）

$$b_0 = \frac{1}{1+\alpha}, \quad b_1 = \frac{-2\cos\omega_0}{1+\alpha}, \quad b_2 = \frac{1}{1+\alpha}, \quad a_1 = b_1, \quad a_2 = \frac{1-\alpha}{1+\alpha}$$

- 在 $f = f_0$ 处理论增益为 $0$（$-\infty\text{ dB}$）；
- 直流（$f = 0$）与奈奎斯特频率（$f = f_s / 2$）增益均为 $1$；
- $-3\text{ dB}$ 阻带宽度近似为 $\Delta f \approx f_0 / Q$。

#### 二阶低通（`ALG_IIR_LPF2_t`）

利用三角恒等式 $1 - \cos\omega_0 = 2\sin^2(\omega_0 / 2)$ 避免 $f_c \ll f_s$ 时单精度浮点相减造成的有效位丢失：

$$N = 2\sin^2\!\left(\frac{\omega_0}{2}\right)$$

$$b_0 = \frac{N}{2(1+\alpha)}, \quad b_1 = \frac{N}{1+\alpha}, \quad b_2 = b_0, \quad a_1 = \frac{-2\cos\omega_0}{1+\alpha}, \quad a_2 = \frac{1-\alpha}{1+\alpha}$$

常用 $Q$ 值参考：

| 滤波器原型 | $Q$ 值 | 特性 |
| :--- | :--- | :--- |
| 临界阻尼（Critically Damped） | $0.5000$ | 阶跃响应无超调，适合位置/速度环平滑 |
| 贝塞尔（Bessel） | $0.5774$ | 群延迟最平坦，波形失真最小 |
| **巴特沃斯（Butterworth）** | $\frac{\sqrt{2}}{2} \approx 0.7071$ | 通带最平坦，$-3\text{ dB}$ 点恰好位于 $f_c$，**工程最常用** |
| 欠阻尼（$Q > 0.7071$） | $> 0.7071$ | 截止处出现谐振峰，阶跃有超调，控制回路一般慎用 |

---

## 2. 结构体与字段说明

### 2.1 `ALG_IIR_FirstOrder_t`

| 字段 | 类型 | 含义 |
| :--- | :--- | :--- |
| `alpha` | `float` | 离散滤波系数 $\alpha \in [0, 1]$，为 `1.0f` 时直通 |
| `now` | `float` | 本周期输入样本 $x[k]$ |
| `out` | `float` | 最近一次滤波输出 $y[k]$ |
| `initialized` | `bool` | 首帧对齐标志；`Init` 后为 `false`，首次 `SetNow` 或 `Reset` 后为 `true` |

### 2.2 `ALG_IIR_Notch_t` 与 `ALG_IIR_LPF2_t`

| 字段 | 类型 | 含义 |
| :--- | :--- | :--- |
| `b0, b1, b2` | `float` | 归一化前向系数（对应 $x[k], x[k-1], x[k-2]$） |
| `a1, a2` | `float` | 归一化反馈系数（对应 $-y[k-1], -y[k-2]$） |
| `now` | `float` | 本周期输入样本 $x[k]$ |
| `input_1, input_2` | `float` | 历史输入 $x[k-1], x[k-2]$ |
| `output_1, output_2` | `float` | 历史输出 $y[k-1], y[k-2]$ |
| `out` | `float` | 最近一次滤波输出 $y[k]$ |
| `initialized` | `bool` | 首帧对齐标志 |

---

## 3. API 用法与完整 C 代码示例

### 3.1 接口一览

三类滤波器遵循完全一致的 5 函数命名规范（`<Type>` 为 `FirstOrder` / `Notch` / `LPF2`）：

- `ALG_IIR_<Type>_Init(f, freq_hz, sample_hz [, quality_factor])`：计算系数并清零状态（`initialized = false`）。
- `ALG_IIR_<Type>_Reset(f, value)`：用常值 `value` 填满全部历史状态并置 `initialized = true`。
- `ALG_IIR_<Type>_SetNow(f, now)`：写入新输入（自动忽略 `NaN`/`Inf`；首次有效输入自动对齐历史）。
- `ALG_IIR_<Type>_Calculate(f)`：推进一次递推计算，结果写入 `f->out`。
- `float ALG_IIR_<Type>_Update(f, now)`：便捷接口，等价于 `SetNow` + `Calculate` 并返回 `f->out`。

### 3.2 完整示例：IMU 陀螺仪「二阶陷波 + 二阶低通」级联滤波（1 kHz）

```c
#include "alg_filter_iir.h"

static ALG_IIR_Notch_t gyro_notch;
static ALG_IIR_LPF2_t  gyro_lpf;
static ALG_IIR_FirstOrder_t batt_lpf;

void Sensor_Filter_Init(void)
{
    const float fs = 1000.0f; /* 1 kHz 固定采样率 */

    /* 1. 抑制机架 85 Hz 结构共振，Q = 4.0（-3 dB 带宽约 21 Hz） */
    ALG_IIR_Notch_Init(&gyro_notch, 85.0f, fs, 4.0f);

    /* 2. 巴特沃斯二阶低通，截止频率 120 Hz，滤除高频白噪声 */
    ALG_IIR_LPF2_Init(&gyro_lpf, 120.0f, fs, 0.70710678f);

    /* 3. 电池电压慢速平滑，截止频率 2 Hz */
    ALG_IIR_FirstOrder_Init(&batt_lpf, 2.0f, fs);
}

void Sensor_Filter_Step_1ms(float raw_gyro_z, float raw_vbus,
                            float *clean_gyro_z, float *clean_vbus)
{
    /* 级联滤波：先陷波去共振峰，再二阶低通去高频噪声 */
    float notched = ALG_IIR_Notch_Update(&gyro_notch, raw_gyro_z);
    *clean_gyro_z = ALG_IIR_LPF2_Update(&gyro_lpf, notched);

    /* 一阶低通平滑电池电压 */
    *clean_vbus   = ALG_IIR_FirstOrder_Update(&batt_lpf, raw_vbus);
}
```

---

## 4. 工程调参步骤与常见坑点

### 推荐调参步骤

1. **确认真实采样率 $f_s$**：用示波器或 DWT 计时器核实任务真实执行周期，`sample_hz` 必须与实际调用频率一致，否则截止/中心频率会按比例漂移。
2. **先选型再定频率**：
   - 仅做显示/慢变测量平滑、或 PID 微分支路滤波：优先用**一阶低通**（相位滞后小，最多 $90^\circ$）；
   - 存在明显高频宽带噪声且需要更陡峭衰减：用**二阶低通**（默认 $Q = 0.7071$，若对阶跃过冲敏感可降至 $0.5 \sim 0.577$）；
   - 通过 FFT 观察到明显单频尖峰（如机架共振）：加**二阶陷波**对准尖峰频率。
3. **权衡相位滞后与噪声抑制**：闭环控制中，低通截止频率通常设为闭环带宽的 $5 \sim 10$ 倍以上；过低会严重消耗相位裕度导致系统自激振荡。
4. **陷波 $Q$ 值选择**：建议从 $Q = 2 \sim 5$ 试起。$Q$ 过小会导致通带相位畸变范围过宽；$Q$ 过大（如 $> 15$）虽然陷波极窄，但一旦机械共振频点随负载轻微漂移就会失准，且瞬态振铃时间变长。

### 常见坑点

- **超过奈奎斯特频率导致退化直通**：二阶陷波与二阶低通要求严格满足 `0 < freq < sample_hz * 0.5f`，一旦等于或超过 `sample_hz * 0.5f`，`Init` 会静默退化为全通直通（不滤波）。
- **首帧直通 vs 显式 `Reset`**：`Init` 后首次调用 `Update` 会直接输出首帧输入值（避免传感器从 0 爬坡）。如果用于微分速率等**首帧可能出现极大跳变**的信号，应在 `Init` 后紧接着调用 `Reset(f, 0.0f)` 强制从 0 启动（参见 `alg_pid.c` 的做法）。
- **在线重调系数不要漏掉状态连续性**：再次调用 `Init` 会清零全部历史状态并将 `initialized` 重置为 `false`；若需在运行中平滑切换频率，可先暂存旧 `f->out`，调用 `Init` 后再用 `Reset(f, old_out)` 接续。
- **不要把变周期数据送入定系数 IIR**：若采样周期剧烈抖动（如串口不定长到达），固定系数的物理截止频率会失真，应改为定时采样或按实际 $\Delta t$ 动态计算一阶 $\alpha$。
