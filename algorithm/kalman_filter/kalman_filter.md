# `kalman_filter` — 通用多维卡尔曼滤波器框架

本模块基于 ARM CMSIS-DSP 单精度浮点矩阵库（`arm_matrix_instance_f32`）实现了通用多维卡尔曼滤波器（KF），由 Wang Hongxi 设计。它不仅可直接用于线性系统的状态估计与多传感器融合，还提供了**异频量测维数自动调整**、**最小方差防僵化保护**以及 **7 个可插拔用户钩子函数**，是本工程 `ekf/`（四元数扩展卡尔曼滤波）的底层核心引擎。

---

## 1. 模块用途与核心原理

### 1.1 标准卡尔曼滤波“黄金五式”

离散线性系统满足状态方程与观测方程：

$$
\mathbf{x}_k = \mathbf{F}\mathbf{x}_{k-1} + \mathbf{B}\mathbf{u}_k + \mathbf{w}_k, \quad \mathbf{z}_k = \mathbf{H}\mathbf{x}_k + \mathbf{v}_k
$$

其中过程噪声 $\mathbf{w}_k \sim \mathcal{N}(0, \mathbf{Q})$，观测噪声 $\mathbf{v}_k \sim \mathcal{N}(0, \mathbf{R})$。每次调用 `Kalman_Filter_Update(kf)` 依次执行以下五步：

| 步骤 | 对应函数 | 数学公式 | 物理意义 |
| :--- | :--- | :--- | :--- |
| 方程 1（先验状态预测） | `Kalman_Filter_xhatMinusUpdate` | $\hat{\mathbf{x}}_{k\|k-1} = \mathbf{F}\hat{\mathbf{x}}_{k-1\|k-1} + \mathbf{B}\mathbf{u}_k$ | 根据动力学模型外推当前状态 |
| 方程 2（先验协方差预测） | `Kalman_Filter_PminusUpdate` | $\mathbf{P}_{k\|k-1} = \mathbf{F}\mathbf{P}_{k-1\|k-1}\mathbf{F}^T + \mathbf{Q}$ | 传播不确定度并叠加过程噪声 |
| 方程 3（卡尔曼增益） | `Kalman_Filter_SetK` | $\mathbf{K}_k = \mathbf{P}_{k\|k-1}\mathbf{H}^T(\mathbf{H}\mathbf{P}_{k\|k-1}\mathbf{H}^T + \mathbf{R})^{-1}$ | 权衡“模型预测”与“传感器量测”的可信度 |
| 方程 4（后验状态更新） | `Kalman_Filter_xhatUpdate` | $\hat{\mathbf{x}}_{k\|k} = \hat{\mathbf{x}}_{k\|k-1} + \mathbf{K}_k(\mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_{k\|k-1})$ | 利用新息残差修正先验估计 |
| 方程 5（后验协方差更新） | `Kalman_Filter_P_Update` | $\mathbf{P}_{k\|k} = (\mathbf{I} - \mathbf{K}_k\mathbf{H})\mathbf{P}_{k\|k-1}$ | 融合量测后缩小状态不确定度 |

### 1.2 三大工程增强机制

1. **异频传感器自适应矩阵压缩（`UseAutoAdjustment = 1`）**：
   多传感器往往采样率不同（例如 IMU 1 kHz、气压计 50 Hz、GPS 10 Hz）。开启自动调整后，模块将 `MeasuredVector[i] == 0` 视为“本周期该传感器无新数据”，自动剔除无效通道并动态缩小 $\mathbf{z}, \mathbf{H}, \mathbf{R}, \mathbf{K}$ 的行列维数；若本周期所有量测均无效（`MeasurementValidNum == 0`），则自动跳过量测更新，仅执行纯预测。
2. **最小方差钳位（`StateMinVariance`）**：
   每次更新结束后强制检查 $\mathbf{P}_{ii} \ge \text{StateMinVariance}[i]$，防止协方差矩阵长期迭代趋近于 0 导致卡尔曼增益 $\mathbf{K} \to 0$（滤波器“僵化”，不再响应状态缓变）。
3. **钩子函数与步骤跳过（扩展 EKF/ESKF/UKF）**：
   `Kalman_Filter_Update()` 在 0~6 共 7 个关键节点预留了 `User_Func0_f ~ User_Func6_f` 回调，并配合 `SkipEq1 ~ SkipEq5` 标志位，允许上层算法按需替换任意标准方程（例如 `QuaternionEKF` 跳过标准方程 3、4，改用雅可比矩阵、卡方检验和自适应增益完成非线性融合）。

---

## 2. 关键结构体与接口说明

### 2.1 核心结构体 `KalmanFilter_t`

| 字段分组 | 关键字段 | 说明 |
| :--- | :--- | :--- |
| **外部接口缓冲** | `MeasuredVector`, `ControlVector`, `FilteredValue` | 外部写入量测/控制量，从 `FilteredValue` 读取后验估计结果 |
| **系统维数** | `xhatSize`, `uSize`, `zSize` | 状态维度 $n$、控制维度 $m$、观测维度 $p$ |
| **异频自动调整** | `UseAutoAdjustment`, `MeasurementMap`, `MeasurementDegree`, `MatR_DiagonalElements` | 映射规则：`MeasurementMap[i]` 从 **1** 开始编号，对应状态下标 `MeasurementMap[i] - 1` |
| **防过度收敛** | `StateMinVariance` | 长度 `xhatSize`，限制 $\mathbf{P}$ 对角线最小值 |
| **步骤跳过控制** | `SkipEq1` ~ `SkipEq5` | 置 `1` 时跳过对应的标准 KF 方程 |
| **矩阵句柄与数据** | `xhat`, `P`, `F`, `B`, `H`, `Q`, `R`, `K` 及对应 `*_data` | `Init` 动态分配内存后，用户直接向 `F_data`/`P_data`/`Q_data`/`R_data` 拷贝初值 |
| **扩展钩子** | `User_Func0_f` ~ `User_Func6_f` | 在 `Kalman_Filter_Update()` 对应阶段回调 |

### 2.2 核心接口函数

- `void Kalman_Filter_Init(KalmanFilter_t *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize)`
  通过 `user_malloc` 为所有矩阵与辅助数组分配内存并清零，初始化 CMSIS-DSP 矩阵维度。
- `float *Kalman_Filter_Update(KalmanFilter_t *kf)`
  执行一次完整的预测 + 量测更新 + 最小方差钳位流程，返回 `kf->FilteredValue`。
- `Kalman_Filter_Measure` / `xhatMinusUpdate` / `PminusUpdate` / `SetK` / `xhatUpdate` / `P_Update`
  拆分后的单步函数，一般由 `Kalman_Filter_Update()` 顺序调用。

---

## 3. 工程中的典型用法示例

### 3.1 常规线性卡尔曼滤波（定频传感器，`UseAutoAdjustment = 0`）

```c
#include "kalman_filter.h"
#include <string.h>

static KalmanFilter_t vel_kf;

void Vel_KF_Init(float dt)
{
    // 状态 x = [位置, 速度]^T，观测量 z = [编码器位置]
    Kalman_Filter_Init(&vel_kf, 2, 0, 1);
    vel_kf.UseAutoAdjustment = 0;

    float F[4] = {1.0f, dt,
                  0.0f, 1.0f};
    float H[2] = {1.0f, 0.0f};
    float P[4] = {10.0f, 0.0f,
                  0.0f, 10.0f};
    float Q[4] = {0.01f, 0.0f,
                  0.0f, 0.1f};
    float R[1] = {0.5f};

    memcpy(vel_kf.F_data, F, sizeof(F));
    memcpy(vel_kf.H_data, H, sizeof(H));
    memcpy(vel_kf.P_data, P, sizeof(P));
    memcpy(vel_kf.Q_data, Q, sizeof(Q));
    memcpy(vel_kf.R_data, R, sizeof(R));
}

float Vel_KF_Step(float encoder_pos)
{
    vel_kf.MeasuredVector[0] = encoder_pos;
    float *xhat = Kalman_Filter_Update(&vel_kf);
    return xhat[1]; // 返回滤波后的速度估计值
}
```

### 3.2 扩展为非线性 EKF（参考 `algorithm/ekf/QuaternionEKF.c`）

```c
// 初始化 6 维状态、0 维控制、3 维观测
Kalman_Filter_Init(&kf, 6, 0, 3);

// 挂接非线性线性化、雅可比矩阵 H 及卡方检验后验更新回调
kf.User_Func1_f = My_EKF_Linearize_F;
kf.User_Func2_f = My_EKF_Set_Jacobian_H;
kf.User_Func3_f = My_EKF_ChiSquare_Update;

// 跳过标准方程 3、4，由 User_Func3_f 接管增益与状态融合
kf.SkipEq3 = 1;
kf.SkipEq4 = 1;
```

---

## 4. 注意事项与常见坑点

1. **`Kalman_Filter_Init` 使用动态内存分配且无配套 `DeInit`**：内部连续调用约 20 次 `user_malloc`（FreeRTOS 下为 `pvPortMalloc`），请确保 FreeRTOS 堆空间（`configTOTAL_HEAP_SIZE`）充足，并**仅在系统初始化阶段调用一次**，切勿在运行中反复初始化造成内存泄漏。
2. **维数约束 `zSize <= xhatSize`**：`Init` 中临时矩阵 `S`、`temp_matrix`、`temp_matrix1`、`temp_vector` 均按 `xhatSize` 分配空间。若传感器观测维数 `zSize > xhatSize`，矩阵运算会发生**堆内存越界**！
3. **`MeasuredVector` 每次 `Update` 后会自动清零**：这是为了配合异频传感器自动调整机制；常规用法下，必须在每次调用 `Kalman_Filter_Update()` 前重新写入最新量测值。
4. **自动调整模式下的“零值陷阱”**：当 `UseAutoAdjustment = 1` 时，`z_data[i] == 0.0f` 会被当成“无新量测”跳过。如果某个物理量本身就可能精确等于 `0.0f`（例如相对角度为 `0`），请勿开启 `UseAutoAdjustment` 或给数据加微小偏置。
5. **检查 `kf->MatStatus`**：若 $\mathbf{S} = \mathbf{H}\mathbf{P}'\mathbf{H}^T + \mathbf{R}$ 出现奇异矩阵导致求逆失败（`ARM_MATH_SINGULAR`），滤波器可能发散；确保 $\mathbf{R}$ 矩阵正定（对角线为正数）可避免奇异。
