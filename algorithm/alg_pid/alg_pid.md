# `alg_pid` — 带一阶 IIR 微分滤波的增强版 PID

本模块为纯 C++20 实现（头文件 `alg_pid.hpp`、实现文件 `alg_pid.cpp`，命名空间 `alg`），提供 `alg::Pid` 类。无硬件与 RTOS 依赖，线程安全（无 `static` 局部状态），适用于电机速度/位置/电流闭环、云台姿态控制、温控等定周期控制场景。

---

## 1. 核心特性

1. **连续死区（Continuous Dead-Zone）**：死区内误差归零，死区外扣除死区宽度，正负边界无跳变。
2. **变速积分（Variable-Speed Integral）**：小误差全速积分、中等误差线性衰减、大误差停止累积，兼顾静差消除与抗超调。
3. **积分分离（Integral Separation）**：原始误差幅值达到阈值时直接清空积分，防止大阶跃产生严重积分饱和。
4. **微分先行（Derivative on Measurement）**：对测量值而非误差求微分，避免目标值阶跃时产生“微分冲击”。
5. **一阶 IIR 微分低通滤波**：内置 `alg::IirFirstOrder`，按截止频率（Hz）使用匹配极点法构造滤波器；**先对差分速率滤波，再乘 `k_d`**，在线修改 `k_d` 不会污染滤波器历史。
6. **目标增量前馈（Feedforward）**：提供 `k_f * (target - pre_target)` 前馈支路，提升动态跟踪响应。
7. **数值安全与原子提交**：全链路 `std::isfinite()` 检查；任何中间量出现 `NaN`/`Inf` 时直接放弃本周期更新，保留上一拍有效状态与输出。

---

## 2. 数学原理与单周期计算流程

每次调用 `pid.calculate(target, now)` 按以下顺序执行：

### 2.1 误差与连续死区

原始误差 `e0 = target - now`，`dead_zone` 为死区半宽，实际用于控制的误差 `e` 为：

| 原始误差 `e0` 的范围 | 处理后的误差 `e` |
| --- | --- |
| `e0 < -dead_zone` | `e0 + dead_zone` |
| `-dead_zone ≤ e0 ≤ dead_zone` | `0` |
| `e0 > dead_zone` | `e0 - dead_zone` |

> 死区只作用于误差，已有积分和前馈会保留。后续判断积分阈值时，死区内的误差幅值按 `0` 处理，死区外取 `abs(e0)`，记为 `m`。

### 2.2 比例项（P）

$$u_P = k_p \cdot e$$

### 2.3 积分项（I：变速积分 + 积分分离 + 积分限幅）

**变速积分**：`A` 和 `B` 分别为内段和外段阈值（同为 `0` 时积分系数恒为 `1`）：

| 误差幅值 `m` | 积分系数 |
| --- | --- |
| `m ≤ A` | `1` |
| `A < m < B` | `(B - m) / (B - A)` |
| `m ≥ B` | `0` |

**积分分离**：当 `k_i == 0`，或 `i_separate_threshold > 0` 且 `m >= i_separate_threshold` 时，本周期积分值与积分输出置零。

**累加与限幅**：

```text
本次积分 = 上次积分 + 积分系数 × d_t × e
积分限值 = abs(i_out_max / k_i)
若启用积分限幅，将本次积分限制在 [-积分限值, +积分限值] 内
u_I = k_i × 本次积分
```

### 2.4 微分项（D：微分先行 + 一阶 IIR 低通）

| 微分模式 (`alg::Pid::DFirst`) | 本周期的差值 |
| --- | --- |
| `Pid::DFirst::Disable`（常规微分） | 本次误差 − 上次误差 |
| `Pid::DFirst::Enable`（微分先行） | 上次测量值 − 本次测量值 |

差分速率等于 `差值 / d_t`。当 `d_filter_cutoff <= 0` 时，直接取 `u_D = k_d × 差分速率`；当 `d_filter_cutoff > 0` 时，先经内置 `IirFirstOrder`（截止频率 `d_filter_cutoff`，采样频率 `1 / d_t`）滤波，再乘 `k_d`。

### 2.5 前馈项（F）与总输出限幅

```text
u_F = k_f × (本次目标值 - 上次目标值)
总输出 = u_P + u_I + u_D + u_F
若启用输出限幅（out_max > 0），将总输出限制在 [-out_max, +out_max] 内
```

---

## 3. 配置结构体与类接口（`alg::Pid`）

### 3.1 `alg::Pid::Config`

| 字段 | 默认值 | 含义 | 约束 / 关闭方式 |
| :--- | :--- | :--- | :--- |
| `k_p` | `0.0f` | 比例增益 | 有限浮点数 |
| `k_i` | `0.0f` | 积分增益（为 `0` 时下次计算清空积分） | 有限浮点数 |
| `k_d` | `0.0f` | 微分增益 | 有限浮点数 |
| `k_f` | `0.0f` | 每周期目标增量前馈系数（不除以 `d_t`） | 有限浮点数 |
| `i_out_max` | `0.0f` | 积分输出幅值上限 | 非负，`0.0f` 关闭 |
| `out_max` | `0.0f` | 总输出幅值上限 | 非负，`0.0f` 关闭 |
| `d_t` | `0.001f` | 固定控制周期（秒） | **必须 `> 0`** |
| `dead_zone` | `0.0f` | 连续死区半宽 | 非负，`0.0f` 关闭 |
| `i_variable_speed_a` | `0.0f` | 变速积分内段阈值 `A` | 启用时须 `0 <= A < B`，与 `b` 同为 `0` 关闭 |
| `i_variable_speed_b` | `0.0f` | 变速积分外段阈值 `B` | 启用时须 `0 <= A < B`，与 `a` 同为 `0` 关闭 |
| `i_separate_threshold` | `0.0f` | 积分分离阈值（达到即清空积分） | 正数，`0.0f` 关闭 |
| `d_first` | `DFirst::Disable` | 是否开启微分先行 | `DFirst::Disable` / `DFirst::Enable` |
| `d_filter_cutoff` | `0.0f` | 微分一阶 IIR 截止频率（Hz） | `<= 0.0f` 关闭 |

### 3.2 成员函数一览

- `Pid() = default;` / `explicit Pid(const Config &cfg)`
- `void init(const Config &cfg)`：初始化或在线更新参数。**不会清空**已有的积分与历史状态；持续开启微分滤波且 `d_first` 模式不变时也会保留滤波速率历史，适合在线调参。
- `void reset()`：清空所有内部历史（积分、上次目标/测量/误差、微分滤波状态、输出），用于失能/重新使能或模式切换。
- `float calculate(float target, float now)`：按 `d_t` 固定周期执行一次 PID 计算并返回限幅后的输出。
- 只读查询：`out()`, `target()`, `now()`, `integralError()`, `kp()`, `ki()`, `kd()`, `kf()`, `outMax()`, `dt()`。

---

## 4. C++20 使用示例

### 4.1 单环速度控制示例（1 kHz）

```cpp
#include "alg_pid.hpp"

static alg::Pid wheel_speed_pid;

void wheelPidInit()
{
    alg::Pid::Config cfg{};
    cfg.k_p                  = 4.5f;
    cfg.k_i                  = 20.0f;
    cfg.k_d                  = 0.02f;
    cfg.k_f                  = 0.0f;
    cfg.i_out_max            = 3000.0f;
    cfg.out_max              = 15000.0f;
    cfg.d_t                  = 0.001f;                  // 1 kHz 控制周期
    cfg.dead_zone            = 0.0f;
    cfg.i_variable_speed_a   = 100.0f;                  // |e| <= 100 全速积分
    cfg.i_variable_speed_b   = 500.0f;                  // |e| >= 500 停止积分
    cfg.i_separate_threshold = 0.0f;
    cfg.d_first              = alg::Pid::DFirst::Enable; // 微分先行，防目标阶跃冲击
    cfg.d_filter_cutoff      = 50.0f;                   // 微分支路 50 Hz 一阶低通

    wheel_speed_pid.init(cfg);
}

void wheelControl1ms(float target_speed, float measured_speed, bool enabled)
{
    if (!enabled)
    {
        wheel_speed_pid.reset();
        return;
    }

    // 注意参数顺序：第 1 个参数是目标值 target，第 2 个参数是当前测量值 now
    const float current_cmd = wheel_speed_pid.calculate(target_speed, measured_speed);
    (void)current_cmd;
}
```

### 4.2 串级控制示例（位置外环 + 速度内环）

```cpp
const float target_vel = angle_pid.calculate(target_angle, measured_angle);
const float output_cmd = speed_pid.calculate(target_vel, measured_vel);
```

---

## 5. 调参顺序与常见注意事项

### 推荐调参顺序
1. 先只开 `k_p`（其余置 0），调出较快响应且轻微超调。
2. 加入 `k_d` 抑制超调与振荡；若编码器/陀螺仪噪声导致电机高频啸叫，开启 `d_filter_cutoff`（通常从控制频率的 1/20 至 1/10 试起，例如 1 kHz 环路先试 `30 ~ 80 Hz`）并打开 `Pid::DFirst::Enable`。
3. 加入 `k_i` 消除稳态静差，同时设置合理的 `i_out_max`；大阶跃超调明显时再配合变速积分（`a`, `b`）或积分分离（`i_separate_threshold`）。
4. 跟踪动态目标存在相位滞后时，再小幅引入 `k_f`。

### 常见坑点
- **参数顺序**：`calculate(target, now)` 是 **`(目标, 测量)`**。
- **确认 `d_t` 与实际周期一致**：`Config::d_t` 默认值为 `0.001f`（1 kHz），若任务运行在 200 Hz（`0.005f`）等其他频率，务必显式修改 `cfg.d_t`。
- **停机/切换模式记得 `reset()`**：电机断电或急停期间若不复位，积分器会持续累积，重新上电瞬间容易产生猛冲。
- **变速积分阈值含义**：`i_variable_speed_b` 是外段绝对阈值（须满足 `0 <= a < b`），不是区间宽度。
