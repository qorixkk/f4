# `alg_pid` — 带一阶 IIR 微分滤波的增强版 PID

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），无硬件与 RTOS 依赖，线程安全（无 `static` 局部状态），适用于电机速度/位置/电流闭环、云台姿态控制、温控等定周期控制场景。

---

## 1. 核心特性

1. **连续死区（Continuous Dead-Zone）**：死区内误差归零，死区外扣除死区宽度，正负边界无跳变。
2. **变速积分（Variable-Speed Integral）**：小误差全速积分、中等误差线性衰减、大误差停止累积，兼顾静差消除与抗超调。
3. **积分分离（Integral Separation）**：原始误差幅值达到阈值时直接清空积分，防止大阶跃产生严重积分饱和。
4. **微分先行（Derivative on Measurement）**：对测量值而非误差求微分，避免目标值阶跃时产生“微分冲击”。
5. **一阶 IIR 微分低通滤波**：直接按截止频率（Hz）使用匹配极点法构造滤波器；**先对差分速率滤波，再乘 `k_d`**，在线修改 `k_d` 不会污染滤波器历史。
6. **目标增量前馈（Feedforward）**：提供 `k_f * (target - pre_target)` 前馈支路，提升动态跟踪响应。
7. **数值安全与原子提交**：全链路 `isfinite()` 检查；任何中间量出现 `NaN`/`Inf` 时直接放弃本周期更新，保留上一拍有效状态与输出。

---

## 2. 数学原理与单周期计算流程

每次调用 `ALG_PID_Calculate(pid, target, now)` 按以下顺序执行：

### 2.1 误差与连续死区

原始误差 `e0 = target - now`，即目标值减去测量值。`dead_zone` 是死区半宽，实际用于控制的误差 `e` 按下表计算。

| 原始误差 `e0` 的范围 | 处理后的误差 `e` |
| --- | --- |
| `e0 < -dead_zone` | `e0 + dead_zone` |
| `-dead_zone ≤ e0 ≤ dead_zone` | `0` |
| `e0 > dead_zone` | `e0 - dead_zone` |

> 死区只作用于误差，已有积分和前馈会保留。后续判断积分阈值时，死区内的误差幅值按 `0` 处理，死区外取原始误差的绝对值 `abs(e0)`。下文用 `m` 表示这个幅值。

### 2.2 比例项（P）

`u_P = k_p × e`

### 2.3 积分项（I：变速积分 + 积分分离 + 积分限幅）

**变速积分。** `A` 和 `B` 分别是内段和外段阈值。两者均为 `0` 时，积分系数恒为 `1`。启用变速积分时，按下表取值。

| 误差幅值 `m` | 积分系数 |
| --- | --- |
| `m ≤ A` | `1` |
| `A < m < B` | `(B - m) / (B - A)` |
| `m ≥ B` | `0` |

**积分分离。** 当 `k_i = 0`，或分离阈值 `i_separate_threshold` 非零且 `m ≥ i_separate_threshold` 时，本周期的积分值和积分输出都置零。

**累加与限幅。** 其余情况下，先累加积分，再计算积分输出。`d_t` 是控制周期。

```text
本次积分 = 上次积分 + 积分系数 × d_t × e
积分限值 = abs(i_out_max / k_i)
若启用积分限幅，将本次积分限制在 [-积分限值, +积分限值] 内
u_I = k_i × 本次积分
```

### 2.4 微分项（D：微分先行 + 一阶 IIR 低通）

| 微分模式 | 本周期的差值 |
| --- | --- |
| `ALG_PID_D_FIRST_DISABLE`（常规微分） | 本次误差 − 上次误差 |
| `ALG_PID_D_FIRST_ENABLE`（微分先行） | 上次测量值 − 本次测量值 |

差分速率等于 `差值 / d_t`。当 `d_filter_cutoff = 0` 时，直接取 `u_D = k_d × 差分速率`。当 `d_filter_cutoff > 0` 时，先做一阶低通滤波，再计算微分输出。

```text
采样频率 = 1 / d_t
滤波系数 = 1 - exp(-2 × π × d_filter_cutoff / 采样频率)
本次滤波速率 = 上次滤波速率 + 滤波系数 × (差分速率 - 上次滤波速率)
u_D = k_d × 本次滤波速率
```

### 2.5 前馈项（F）与总输出限幅

```text
u_F = k_f × (本次目标值 - 上次目标值)
总输出 = u_P + u_I + u_D + u_F
若启用输出限幅，将总输出限制在 [-out_max, +out_max] 内
```

> 当 `out_max = 0` 时关闭输出限幅。当 `i_out_max = 0` 时关闭积分限幅。

---

## 3. 配置参数说明 (`ALG_PID_Config_t`)

| 字段 | 含义 | 单位 / 约束 | 关闭方式 |
| :--- | :--- | :--- | :--- |
| `k_p` | 比例增益 | 有限浮点数 | `0.0f` |
| `k_i` | 积分增益（为 `0` 时会在下次计算清空积分） | 有限浮点数 | `0.0f` |
| `k_d` | 微分增益 | 有限浮点数 | `0.0f` |
| `k_f` | 每周期目标增量前馈系数（不除以 `d_t`） | 有限浮点数 | `0.0f` |
| `i_out_max` | 积分输出幅值上限 | 非负浮点数 | `0.0f` |
| `out_max` | 总输出幅值上限 | 非负浮点数 | `0.0f` |
| `d_t` | **固定控制周期（必填）** | 秒（s），**必须 > 0** | 无（`<= 0` 时 `Init` 不生效） |
| `dead_zone` | 连续死区半宽 | 非负浮点数 | `0.0f` |
| `i_variable_speed_a` | 变速积分内段阈值 `A` | 启用时须满足 `0 ≤ A < B` | 与 `b` 同为 `0.0f` |
| `i_variable_speed_a` | 变速积分内段阈值 `A` | 启用时须满足 `0 ≤ A < B` | 与 `b` 同为 `0.0f` |
| `i_separate_threshold` | 积分分离阈值（达到即清空积分） | 正数 | `0.0f` |
| `d_first` | 是否开启微分先行 | `ALG_PID_D_FIRST_DISABLE` / `ENABLE` | `DISABLE` |
| `d_filter_cutoff` | 微分一阶 IIR 截止频率 | Hz（自动限幅到 采样频率的一半） | `0.0f` |

---

## 4. API 与使用示例

### 4.1 接口一览

- `void ALG_PID_Init(ALG_PID_t *pid, const ALG_PID_Config_t *cfg)`
  初始化或在线更新参数。**不会清空**已有的积分与历史状态；持续开启微分滤波且 `d_first` 模式不变时，也会保留滤波速率历史，适合在线调参。
- `void ALG_PID_Reset(ALG_PID_t *pid)`
  清空所有内部历史（积分、上次目标/测量/误差、微分滤波状态、输出），用于电机失能/重新使能或模式切换时消除历史残留。
- `float ALG_PID_Calculate(ALG_PID_t *pid, float target, float now)`
  按 `d_t` 固定周期执行一次 PID 计算并返回限幅后的输出（同时保存在 `pid->out`）。

### 4.2 单环速度控制示例（1 kHz）

```c
#include "alg_pid.h"

static ALG_PID_t wheel_speed_pid;

void Wheel_PID_Init(void)
{
    ALG_PID_Config_t cfg = {
        .k_p = 4.5f,
        .k_i = 20.0f,
        .k_d = 0.02f,
        .k_f = 0.0f,
        .i_out_max = 3000.0f,
        .out_max = 15000.0f,
        .d_t = 0.001f,                     // 1 kHz 控制周期
        .dead_zone = 0.0f,
        .i_variable_speed_a = 100.0f,      // |e| <= 100 全速积分
        .i_variable_speed_b = 500.0f,      // |e| >= 500 停止积分
        .i_separate_threshold = 0.0f,
        .d_first = ALG_PID_D_FIRST_ENABLE, // 微分先行，防目标阶跃冲击
        .d_filter_cutoff = 50.0f,          // 微分支路 50 Hz 一阶低通
    };
    ALG_PID_Init(&wheel_speed_pid, &cfg);
}

void Wheel_Control_1ms(float target_speed, float measured_speed, bool enabled)
{
    if (!enabled)
    {
        ALG_PID_Reset(&wheel_speed_pid);
        return;
    }

    // 注意参数顺序：第 2 个参数是目标值 target，第 3 个参数是当前测量值 now
    float current_cmd = ALG_PID_Calculate(&wheel_speed_pid, target_speed, measured_speed);
    (void)current_cmd;
}
```

### 4.3 串级控制示例（位置外环 + 速度内环）

```c
float target_vel = ALG_PID_Calculate(&angle_pid, target_angle, measured_angle);
float output_cmd = ALG_PID_Calculate(&speed_pid, target_vel, measured_vel);
```

---

## 5. 调参顺序与常见注意事项

### 推荐调参顺序
1. 先只开 `k_p`（其余置 0），调出较快响应且轻微超调。
2. 加入 `k_d` 抑制超调与振荡；若编码器/陀螺仪噪声导致电机高频啸叫，开启 `d_filter_cutoff`（通常从控制频率的 1/20 至 1/10 试起，例如 1 kHz 环路先试 `30 ~ 80 Hz`）并打开 `ALG_PID_D_FIRST_ENABLE`。
3. 加入 `k_i` 消除稳态静差，同时设置合理的 `i_out_max`；大阶跃超调明显时再配合变速积分（`a`, `b`）或积分分离（`i_separate_threshold`）。
4. 跟踪动态目标存在相位滞后时，再小幅引入 `k_f`。

### 常见坑点
- **参数顺序**：`ALG_PID_Calculate(pid, target, now)` 是 **`(目标, 测量)`**，与旧版 `controller.c` 的 `(measure, ref)` 相反。
- **必须填写 `d_t`**：结构体局部初始化未填 `.d_t` 时默认为 `0.0f`，`ALG_PID_Init` 会直接跳过初始化。请确保 `.d_t` 与实际任务调度周期一致（如 1 kHz 填 `0.001f`，200 Hz 填 `0.005f`）。
- **停机/切换模式记得 `ALG_PID_Reset`**：电机断电或急停期间若不复位，积分器会持续累积，重新上电瞬间容易产生猛冲。
- **变速积分阈值含义**：`i_variable_speed_b` 是外段绝对阈值（须满足 `0 <= a < b`），不是区间宽度。
