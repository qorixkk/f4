# `vqf` — VQF（Versatile Quaternion-based Filter）6 轴姿态解算模块

本模块是 Laidig & Seel 提出的 **VQF**（Versatile Quaternion-based Filter）算法在 6 轴 IMU（陀螺仪 + 加速度计）上的纯 C 实现，目前为本工程 `modules/imu/ins_task.c` 的**默认主力姿态解算算法**。与传统互补滤波或 QEKF 相比，VQF 具有**解耦倾角修正**、**惯性系低通抗线性加速度**、**静止/运动双模式三轴零偏在线估计**以及**零动态内存分配**等显著优势。

---

## 1. 模块用途与核心原理

VQF 将 6D 姿态解算解耦为三个清晰步骤：

### 1.1 陀螺仪捷联积分（`gyrQuat`）

扣除当前估计的三轴零偏 $\hat{\mathbf{b}}$ 后，用精确轴角公式更新陀螺仪积分四元数：

$$
\Delta \mathbf{q}_{\text{gyr}} = \begin{bmatrix} \cos\frac{\|\boldsymbol{\omega}\| T_s}{2} & \frac{\boldsymbol{\omega}}{\|\boldsymbol{\omega}\|}\sin\frac{\|\boldsymbol{\omega}\| T_s}{2} \end{bmatrix}, \quad \mathbf{q}_{\text{gyr}} \leftarrow \mathbf{q}_{\text{gyr}} \otimes \Delta \mathbf{q}_{\text{gyr}}
$$

这一步完全保留陀螺仪的高频动态响应，不受加速度计噪声和滤波相位滞后的拖累。

### 1.2 惯性系加速度低通滤波与纯倾角修正（`accQuat`）

1. 先用 `gyrQuat` 将机体系加速度旋转到“陀螺仪积分坐标系”：$\mathbf{a}_{\text{earth}} = \mathbf{q}_{\text{gyr}} \otimes \mathbf{a} \otimes \mathbf{q}_{\text{gyr}}^*$。
2. 在该近似惯性系下对 $\mathbf{a}_{\text{earth}}$ 施加时间常数 $\tau_{\text{acc}} = 3.0\text{ s}$ 的**二阶巴特沃斯低通滤波**（内部使用双精度 `double` 保证数值稳定，启动前 $\tau_{\text{acc}}$ 秒采用滑动均值预热，无阶跃瞬态）。因为重力在惯性系中方向几乎恒定，而机器人加减速和振动属于高频扰动，这种“先旋转再滤波”的做法既能强力滤除线加速度，又不会因快速转弯引入倾角滞后。
3. 再将滤波后的加速度用 `accQuat` 旋转到导航系并单位化，计算将其对齐到 $[0, 0, 1]^T$ 的**最短弧纯倾角修正四元数**（强制 $q_z = 0$，**绝不引入偏航角干扰**），左乘更新 `accQuat`。
4. 最终 6D 姿态四元数为：
   $$\mathbf{q} = \mathbf{q}_{\text{acc}} \otimes \mathbf{q}_{\text{gyr}}$$

### 1.3 双模式 3×3 卡尔曼在线零偏估计（`bias[3]`）

- **静止模式（`restBiasEstEnabled`）**：分别对陀螺仪和加速度计做 $\tau = 0.5\text{ s}$ 的二阶低通滤波，当两者的瞬时波动平方持续 `restMinT = 1.5 s` 均低于阈值（陀螺仪 `2.0 deg/s`、加速度计 `0.5 m/s²`）时，判定 `restDetected = true`。静止时低通陀螺仪输出本身即为零偏真值观测，可**同时精确校准 X / Y / Z 三轴零偏**（包括抑制 Yaw 漂移）。
- **运动模式（`motionBiasEstEnabled`）**：运动期间，对旋转矩阵 $\mathbf{R}$ 与零偏水平投影做同时间常数 $\tau_{\text{acc}}$ 的低通滤波以对齐相位，利用倾角修正残差持续更新 3×3 零偏卡尔曼滤波器，并把估计零偏限幅在 $\pm \text{biasClip}$（默认 $\pm 2.0\text{ deg/s}$）内。

---

## 2. 关键结构体与接口说明

### 2.1 `struct VQF_FILTER_t` 核心字段

| 分组 | 字段 | 默认值 / 单位 | 说明 |
| :--- | :--- | :--- | :--- |
| **调参区** | `tauAcc` | `3.0f`（s） | 加速度倾角修正低通时间常数；大机动时可适当增大 |
| **调参区** | `motionBiasEstEnabled` / `restBiasEstEnabled` | `true` / `true` | 运动 / 静止零偏估计开关 |
| **调参区** | `restMinT` / `restThGyr` / `restThAcc` | `1.5f` s / `2.0f` °/s / `0.5f` m/s² | 静止检测持续时间与波动阈值 |
| **调参区** | `biasClip` | `2.0f`（deg/s） | 允许估计的最大陀螺仪零偏幅值 |
| **状态区** | `gyrQuat[4]`, `accQuat[4]` | 单位四元数 | 陀螺仪积分四元数与倾角修正四元数 |
| **状态区** | `restDetected`, `bias[3]` | `bool` / `rad/s` | 静止状态标志与三轴零偏估计值 |
| **输出区** | `q[4]` | 单位四元数 | 最终融合姿态四元数（由 `vqf_output` 计算） |
| **输出区** | `pitch`, `roll`, `yaw`, `YawTotalAngle` | 度（°） | 欧拉角与多圈连续累计偏航角 |

### 2.2 接口函数

- `void vqf_init(struct VQF_FILTER_t *f, float dt)`
  按固定采样周期 `dt`（秒）初始化全部默认参数、二阶巴特沃斯低通系数及内部状态。
- `void vqf_update(struct VQF_FILTER_t *f, float gx, float gy, float gz, float ax, float ay, float az)`
  输入最新一帧陀螺仪（`rad/s`）与加速度计（`m/s²`）数据，更新内部四元数与零偏估计。
- `void vqf_output(struct VQF_FILTER_t *f)`
  计算合成四元数 `f->q`，反解 `pitch` / `roll` / `yaw`（度），并做 ±180° 过零展开更新 `YawTotalAngle`。

---

## 3. 工程中的典型用法示例（参考 `modules/imu/ins_task.c`）

```c
#include "VQF_filter.h"
#include <string.h>

// 1. 初始化阶段（1 kHz 周期，dt = 0.001f）
void INS_VQF_Init(const float init_quaternion[4])
{
    vqf_init(&vqf_filter, 0.001f);

    // 可选：用开机静止重力对齐算出的初始四元数预置 accQuat，加快上电初始收敛
    memcpy(vqf_filter.accQuat, init_quaternion, sizeof(vqf_filter.accQuat));
}

// 2. 1 kHz 定时任务循环更新
void INS_VQF_Step(float gx, float gy, float gz, float ax, float ay, float az)
{
    // 注意单位：陀螺仪 rad/s，加速度计 m/s^2
    vqf_update(&vqf_filter, gx, gy, gz, ax, ay, az);
    vqf_output(&vqf_filter);

    float yaw       = vqf_filter.yaw;
    float pitch     = vqf_filter.pitch;
    float roll      = vqf_filter.roll;
    float yaw_total = vqf_filter.YawTotalAngle;
    (void)yaw; (void)pitch; (void)roll; (void)yaw_total;
}
```

---

## 4. 注意事项与常见坑点

1. **必须定周期调用，且与 `vqf_init` 传入的 `dt` 一致**：二阶巴特沃斯低通滤波器系数 `accLpB/A`、`restGyrLpB/A`、`restAccLpB/A` 均在 `vqf_init(f, dt)` 时按固定 `dt` 预计算。如果实际调用周期抖动很大或与 `dt` 不符，不仅积分比例会错，低通截止频率也会偏移。
2. **注意 `vqf_update()` 与 `vqf_output()` 需成对调用**：`vqf_update()` 只更新内部状态 `gyrQuat` / `accQuat` / `bias`，不会刷新 `f->q`、`f->pitch/roll/yaw` 和 `f->YawTotalAngle`；必须调用 `vqf_output()` 才会输出最新姿态。
3. **输入单位要求**：
   - `gx, gy, gz` 为 **rad/s**（弧度/秒）。
   - `ax, ay, az` 为 **m/s²**（静止检测阈值 `restThAcc = 0.5` 默认按 m/s² 设定，若传 `g` 会导致静止检测过于宽松）。
4. **开机静止预热**：前 `restMinT`（1.5 s）内保持机器人静止，可让 `restDetected` 触发并快速完成三轴（含 Z 轴）陀螺仪零偏收敛，大幅降低后续偏航漂移。
5. **自定义调参时机**：`vqf_init()` 会将所有参数重置为默认值并立即计算滤波器系数；若需修改 `tauAcc` 或 `restFilterTau` 等时间常数，修改后必须重新计算对应的 `filterCoeffs`，或直接在 `vqf_init()` 内调整默认值。
6. **关于 `rMat[3][3]` 字段**：结构体中预留了 `rMat[3][3]`，但当前 `vqf_output()` 尚未向其写入数据，请勿直接读取 `vqf_filter.rMat`。
