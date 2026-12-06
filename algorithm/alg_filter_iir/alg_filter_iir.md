# `alg_filter_iir` — 一阶低通 / 二阶陷波 / 二阶低通 IIR 滤波器

本模块为纯 C++20 实现（头文件 `alg_filter_iir.hpp`、实现文件 `alg_filter_iir.cpp`，命名空间 `alg`），无硬件与 RTOS 依赖，无全局状态（天然线程安全），提供三类嵌入式控制最常用的无限脉冲响应（IIR）数字滤波器：

1. **一阶 IIR 低通（`alg::IirFirstOrder`）**：匹配极点法，$-20\text{ dB/dec}$ 滚降，计算量极低（每拍 1 乘 2 加），适合 PID 微分滤波、编码器速度平滑、ADC 采样去噪。
2. **二阶 IIR 陷波（`alg::IirNotch`）**：归一化 Biquad 直接 I 型，精准抑制单一窄带频率，适合消除云台/机械臂结构共振峰、电机齿槽谐波或工频干扰。
3. **二阶 IIR 低通（`alg::IirLpf2`）**：归一化 Biquad 直接 I 型，$-40\text{ dB/dec}$ 滚降，通过品质因数 $Q$ 可灵活配置巴特沃斯（最平坦）、临界阻尼（无超调）或贝塞尔响应，适合 IMU 陀螺仪/加速度计预处理与电机高频噪声抑制。

---

## 1. 核心原理与数学公式

### 1.1 一阶 IIR 低通（匹配极点法）

连续域一阶低通滤波器传递函数为 $H(s) = \frac{\omega_c}{s + \omega_c}$，极点在 $s = -\omega_c = -2\pi f_c$。经零阶保持 / 匹配极点映射 $z = e^{s T_s}$（$T_s = 1 / f_s$）后，离散滤波系数为：

$$\alpha = 1 - \exp\!\left(-\frac{2\pi f_c}{f_s}\right), \quad \alpha \in [0, 1]$$

其中 $f_c$ 会先被限幅到奈奎斯特区间 $[0, f_s / 2]$。单周期差分方程写作增量形式：

$$y[k] = y[k-1] + \alpha \bigl(x[k] - y[k-1]\bigr)$$

- 当 $f_c \le 0$ 或参数非法时，退化为 $\alpha = 1$（直通模式 $y[k] = x[k]$）。

---

### 1.2 二阶 Biquad 直接 I 型结构

二阶陷波与二阶低通共享统一的归一化双二阶（Biquad）差分方程：

$$H(z) = \frac{b_0 + b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}}$$

$$y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]$$

其中数字角频率与阻尼中间量定义为：

$$\omega_0 = \frac{2\pi f_0}{f_s}, \qquad \alpha = \frac{\sin\omega_0}{2 Q}, \qquad a_0 = 1 + \alpha$$

参数必须满足 $0 < f_0 < f_s / 2$ 且 $Q > 0$；任一条件不满足时自动退化为全通直通（$b_0 = 1, b_1 = b_2 = a_1 = a_2 = 0$）。

#### 二阶陷波（`alg::IirNotch`）

$$b_0 = \frac{1}{1+\alpha}, \quad b_1 = \frac{-2\cos\omega_0}{1+\alpha}, \quad b_2 = \frac{1}{1+\alpha}, \quad a_1 = b_1, \quad a_2 = \frac{1-\alpha}{1+\alpha}$$

- 在 $f = f_0$ 处理论增益为 $0$（$-\infty\text{ dB}$）；
- 直流（$f = 0$）与奈奎斯特频率（$f = f_s / 2$）增益均为 $1$；
- $-3\text{ dB}$ 阻带宽度近似为 $\Delta f \approx f_0 / Q$。

#### 二阶低通（`alg::IirLpf2`）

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

## 2. 类接口说明

三类滤波器提供一致的面向对象接口：

| 类 | 构造 / `init` 签名 | 通用运行与查询方法 |
| :--- | :--- | :--- |
| `alg::IirFirstOrder` | `IirFirstOrder(float cutoff_hz, float sample_hz)` / `void init(float cutoff_hz, float sample_hz)` | `reset(float value = 0.0f)`, `setNow(float now)`, `calculate()`, `float update(float now)`, `out()`, `now()`, `alpha()`, `initialized()` |
| `alg::IirNotch` | `IirNotch(float center_hz, float sample_hz, float quality_factor)` / `void init(float center_hz, float sample_hz, float quality_factor)` | `reset(float value = 0.0f)`, `setNow(float now)`, `calculate()`, `float update(float now)`, `out()`, `now()`, `initialized()` |
| `alg::IirLpf2` | `IirLpf2(float cutoff_hz, float sample_hz, float quality_factor)` / `void init(float cutoff_hz, float sample_hz, float quality_factor)` | `reset(float value = 0.0f)`, `setNow(float now)`, `calculate()`, `float update(float now)`, `out()`, `now()`, `initialized()` |

- `init(...)`：计算系数并清空历史状态（`initialized() == false`）。
- `reset(value)`：用常值 `value` 填满历史状态并置 `initialized() == true`。
- `setNow(now)`：写入新输入（忽略 `NaN`/`Inf`；首次有效输入自动对齐初值）。
- `calculate()`：推进一次递推计算；Biquad 输出异常时自动复位至当前输入。
- `update(now)`：便捷接口，等价于 `setNow(now)` + `calculate()` 并返回 `out()`。

---

## 3. C++20 使用示例

### IMU 陀螺仪「二阶陷波 + 二阶低通」级联滤波（1 kHz）

```cpp
#include "alg_filter_iir.hpp"

static alg::IirNotch gyro_notch;
static alg::IirLpf2  gyro_lpf;
static alg::IirFirstOrder batt_lpf;

void sensorFilterInit()
{
    constexpr float kFs = 1000.0f; // 1 kHz 固定采样率

    // 1. 抑制机架 85 Hz 结构共振，Q = 4.0（-3 dB 带宽约 21 Hz）
    gyro_notch.init(85.0f, kFs, 4.0f);

    // 2. 巴特沃斯二阶低通，截止频率 120 Hz，滤除高频白噪声
    gyro_lpf.init(120.0f, kFs, 0.70710678f);

    // 3. 电池电压慢速平滑，截止频率 2 Hz
    batt_lpf.init(2.0f, kFs);
}

void sensorFilterStep1ms(float raw_gyro_z, float raw_vbus,
                         float &clean_gyro_z, float &clean_vbus)
{
    // 级联滤波：先陷波去共振峰，再二阶低通去高频噪声
    const float notched = gyro_notch.update(raw_gyro_z);
    clean_gyro_z = gyro_lpf.update(notched);

    // 一阶低通平滑电池电压
    clean_vbus = batt_lpf.update(raw_vbus);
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

- **超过奈奎斯特频率导致退化直通**：`IirNotch` 与 `IirLpf2` 要求严格满足 `0 < freq < sample_hz * 0.5f`，一旦等于或超过 `sample_hz * 0.5f`，`init` 会静默退化为全通直通（不滤波）。
- **首帧直通 vs 显式 `reset`**：`init` 后首次调用 `update` 会直接输出首帧输入值（避免传感器从 0 爬坡）。如果用于微分速率等**首帧可能出现极大跳变**的信号，应在 `init` 后紧接着调用 `reset(0.0f)` 强制从 0 启动（参见 `alg_pid.cpp` 的做法）。
- **在线重调系数不要漏掉状态连续性**：再次调用 `init` 会清零全部历史状态并将 `initialized()` 重置为 `false`；若需在运行中平滑切换频率，可先暂存旧 `out()`，调用 `init` 后再用 `reset(old_out)` 接续。
- **不要把变周期数据送入定系数 IIR**：若采样周期剧烈抖动（如串口不定长到达），固定系数的物理截止频率会失真，应改为定时采样或按实际 $\Delta t$ 动态计算一阶 $\alpha$。
