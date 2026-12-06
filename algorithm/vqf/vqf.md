# `vqf` — VQF（Versatile Quaternion-based Filter）6 轴姿态解算模块

本模块为纯 C++20 实现（头文件 `VQF_filter.hpp`、实现文件 `VQF_filter.cpp`，命名空间 `alg`），提供 `alg::VqfFilter` 类。源自 Laidig & Seel 提出的 **VQF**（Versatile Quaternion-based Filter）算法（6D 无磁力计模式），目前为本工程的主力姿态解算算法。与传统互补滤波或 QEKF 相比，VQF 具有**解耦倾角修正**、**惯性系低通抗线性加速度**、**静止/运动双模式三轴零偏在线估计**、**纯静态内存（零 `malloc`）**以及**多实例支持**等显著优势。

---

## 1. 模块用途与核心原理

VQF 将 6D 姿态解算解耦为三个清晰步骤：

### 1.1 陀螺仪捷联积分（`gyrQuat()`）

扣除当前估计的三轴零偏 $\hat{\mathbf{b}}$ 后，用精确轴角公式更新陀螺仪积分四元数：

$$
\Delta \mathbf{q}_{\text{gyr}} = \begin{bmatrix} \cos\frac{\|\boldsymbol{\omega}\| T_s}{2} & \frac{\boldsymbol{\omega}}{\|\boldsymbol{\omega}\|}\sin\frac{\|\boldsymbol{\omega}\| T_s}{2} \end{bmatrix}, \quad \mathbf{q}_{\text{gyr}} \leftarrow \mathbf{q}_{\text{gyr}} \otimes \Delta \mathbf{q}_{\text{gyr}}
$$

这一步完全保留陀螺仪的高频动态响应，不受加速度计噪声和滤波相位滞后的拖累。

### 1.2 惯性系加速度低通滤波与纯倾角修正（`accQuat()`）

1. 先用 `gyrQuat` 将机体系加速度旋转到“陀螺仪积分坐标系”：$\mathbf{a}_{\text{earth}} = \mathbf{q}_{\text{gyr}} \otimes \mathbf{a} \otimes \mathbf{q}_{\text{gyr}}^*$。
2. 在该近似惯性系下对 $\mathbf{a}_{\text{earth}}$ 施加时间常数 $\tau_{\text{acc}} = 3.0\text{ s}$ 的**二阶巴特沃斯低通滤波**（内部使用双精度 `double` 保证数值稳定，启动前 $\tau_{\text{acc}}$ 秒采用滑动均值预热，无阶跃瞬态）。因为重力在惯性系中方向几乎恒定，而机器人加减速和振动属于高频扰动，这种“先旋转再滤波”的做法既能强力滤除线加速度，又不会因快速转弯引入倾角滞后。
3. 再将滤波后的加速度用 `accQuat` 旋转到导航系并单位化，计算将其对齐到 $[0, 0, 1]^T$ 的**最短弧纯倾角修正四元数**（强制 $q_z = 0$，**绝不引入偏航角干扰**），左乘更新 `accQuat`。
4. 最终 6D 姿态四元数为：
   $$\mathbf{q} = \mathbf{q}_{\text{acc}} \otimes \mathbf{q}_{\text{gyr}}$$

### 1.3 双模式 3×3 卡尔曼在线零偏估计（`bias()`）

- **静止模式（`rest_bias_est_enabled`）**：分别对陀螺仪和加速度计做 $\tau = 0.5\text{ s}$ 的二阶低通滤波，当两者的瞬时波动平方持续 `rest_min_t = 1.5 s` 均低于阈值（陀螺仪 `2.0 deg/s`、加速度计 `0.5 m/s²`）时，判定 `restDetected() == true`。静止时低通陀螺仪输出本身即为零偏真值观测，可**同时精确校准 X / Y / Z 三轴零偏**（包括抑制 Yaw 漂移）。
- **运动模式（`motion_bias_est_enabled`）**：运动期间，对旋转矩阵 $\mathbf{R}$ 与零偏水平投影做同时间常数 $\tau_{\text{acc}}$ 的低通滤波以对齐相位，利用倾角修正残差持续更新 3×3 零偏卡尔曼滤波器，并把估计零偏限幅在 $\pm \text{bias\_clip}$（默认 $\pm 2.0\text{ deg/s}$）内。

---

## 2. 类接口与参数说明（`alg::VqfFilter`）

### 2.1 `alg::VqfFilter::Params`

| 字段 | 默认值 | 单位 | 说明 |
| :--- | :--- | :--- | :--- |
| `tau_acc` | `3.0f` | s | 加速度计倾角修正低通时间常数；大机动时可适当增大 |
| `motion_bias_est_enabled` | `true` | - | 是否启用运动状态下的陀螺仪零偏估计 |
| `rest_bias_est_enabled` | `true` | - | 是否启用静止检测与静止零偏估计 |
| `bias_sigma_init` | `0.5f` | deg/s | 零偏初始不确定度标准差 |
| `bias_forgetting_time` | `100.0f` | s | 零偏遗忘时间常数 |
| `bias_clip` | `2.0f` | deg/s | 陀螺仪零偏最大允许幅值 |
| `bias_sigma_motion` | `0.1f` | deg/s | 运动零偏估计观测噪声标准差 |
| `bias_vertical_forgetting_factor` | `0.0001f` | - | 运动状态下垂直轴零偏遗忘因子 |
| `bias_sigma_rest` | `0.03f` | deg/s | 静止零偏估计观测噪声标准差 |
| `rest_min_t` | `1.5f` | s | 判定进入静止状态的最短持续时间 |
| `rest_filter_tau` | `0.5f` | s | 静止检测用二阶低通滤波时间常数 |
| `rest_th_gyr` | `2.0f` | deg/s | 静止检测陀螺仪波动阈值 |
| `rest_th_acc` | `0.5f` | m/s² | 静止检测加速度计波动阈值 |

### 2.2 核心方法与只读查询

- `VqfFilter() = default;` / `explicit VqfFilter(float dt)`
- `void init(float dt)`：使用默认参数按固定采样周期 `dt`（秒）初始化全部滤波器系数与内部状态。
- `void init(float dt, const Params &params)`：使用自定义参数集初始化。
- `void update(float gx, float gy, float gz, float ax, float ay, float az)`：输入一帧 6 轴 IMU 数据（陀螺仪 `rad/s`，加速度计 `m/s²`），更新内部四元数与零偏估计。
- `void output()`：合成最终 6D 姿态四元数 `q()`，反解 `pitch()` / `roll()` / `yaw()`（度），并做 ±180° 过零展开更新 `yawTotalAngle()` 与 `yawLaps()`。
- 只读状态查询：`q()`, `gyrQuat()`, `accQuat()`, `bias()`, `restDetected()`, `pitch()`, `roll()`, `yaw()`, `yawTotalAngle()`, `yawLaps()`, `lastAccCorrAngularRate()`。

---

## 3. C++20 使用示例

```cpp
#include "VQF_filter.hpp"

static alg::VqfFilter vqf_filter;

// 1. 初始化阶段（1 kHz 周期，dt = 0.001f）
void insVqfInit()
{
    alg::VqfFilter::Params params{};
    params.tau_acc = 3.0f; // 可按需自定义参数
    vqf_filter.init(0.001f, params);
}

// 2. 1 kHz 定时任务循环更新
void insVqfStep(float gx, float gy, float gz, float ax, float ay, float az)
{
    // 注意单位：陀螺仪 rad/s，加速度计 m/s^2
    vqf_filter.update(gx, gy, gz, ax, ay, az);
    vqf_filter.output();

    const float yaw       = vqf_filter.yaw();
    const float pitch     = vqf_filter.pitch();
    const float roll      = vqf_filter.roll();
    const float yaw_total = vqf_filter.yawTotalAngle();
    (void)yaw;
    (void)pitch;
    (void)roll;
    (void)yaw_total;
}
```

---

## 4. 注意事项与常见坑点

1. **必须定周期调用，且与 `init()` 传入的 `dt` 一致**：二阶巴特沃斯低通滤波器系数均在 `init(dt)` 时按固定 `dt` 预计算。如果实际调用周期抖动很大或与 `dt` 不符，不仅积分比例会错，低通截止频率也会偏移。
2. **注意 `update()` 与 `output()` 需成对调用**：`update()` 只更新内部状态 `gyrQuat` / `accQuat` / `bias`，不会刷新 `q()`、`pitch()` / `roll()` / `yaw()` 和 `yawTotalAngle()`；必须调用 `output()` 才会输出最新姿态。
3. **输入单位要求**：
   - `gx, gy, gz` 为 **rad/s**（弧度/秒）。
   - `ax, ay, az` 为 **m/s²**（静止检测阈值 `rest_th_acc = 0.5` 默认按 m/s² 设定，若传 `g` 会导致静止检测过于宽松）。
4. **开机静止预热**：前 `rest_min_t`（1.5 s）内保持机器人静止，可让 `restDetected()` 触发并快速完成三轴（含 Z 轴）陀螺仪零偏收敛，大幅降低后续偏航漂移。
5. **自定义参数请通过 `init(dt, params)` 传入**：`init(dt, params)` 会根据自定义时间常数同步重算内部二阶巴特沃斯滤波器系数。
