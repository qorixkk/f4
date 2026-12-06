# `kalman_filter` — 通用多维卡尔曼滤波器框架

本模块为纯 C++20 实现（头文件 `kalman_filter.hpp`、实现文件 `kalman_filter.cpp`，命名空间 `alg`），提供 `alg::KalmanFilter` 类。基于 ARM CMSIS-DSP 单精度浮点矩阵库（`alg::Mat` 即 `arm_matrix_instance_f32`）实现通用多维卡尔曼滤波器，支持**异频量测维数自动调整**、**最小方差防僵化保护**以及 **7 个带上下文指针的可插拔用户钩子函数**，是本工程 `alg::QuaternionEkf` 的底层核心引擎。

---

## 1. 模块用途与核心原理

### 1.1 标准卡尔曼滤波“黄金五式”

离散线性系统满足状态方程与观测方程：

$$
\mathbf{x}_k = \mathbf{F}\mathbf{x}_{k-1} + \mathbf{B}\mathbf{u}_k + \mathbf{w}_k, \quad \mathbf{z}_k = \mathbf{H}\mathbf{x}_k + \mathbf{v}_k
$$

其中过程噪声 $\mathbf{w}_k \sim \mathcal{N}(0, \mathbf{Q})$，观测噪声 $\mathbf{v}_k \sim \mathcal{N}(0, \mathbf{R})$。每次调用 `kf.update()` 依次执行以下五步：

| 步骤 | 对应成员函数 | 数学公式 | 物理意义 |
| :--- | :--- | :--- | :--- |
| 方程 1（先验状态预测） | `xhatMinusUpdate()` | $\hat{\mathbf{x}}_{k\|k-1} = \mathbf{F}\hat{\mathbf{x}}_{k-1\|k-1} + \mathbf{B}\mathbf{u}_k$ | 根据动力学模型外推当前状态 |
| 方程 2（先验协方差预测） | `pminusUpdate()` | $\mathbf{P}_{k\|k-1} = \mathbf{F}\mathbf{P}_{k-1\|k-1}\mathbf{F}^T + \mathbf{Q}$ | 传播不确定度并叠加过程噪声 |
| 方程 3（卡尔曼增益） | `setK()` | $\mathbf{K}_k = \mathbf{P}_{k\|k-1}\mathbf{H}^T(\mathbf{H}\mathbf{P}_{k\|k-1}\mathbf{H}^T + \mathbf{R})^{-1}$ | 权衡“模型预测”与“传感器量测”的可信度 |
| 方程 4（后验状态更新） | `xhatUpdate()` | $\hat{\mathbf{x}}_{k\|k} = \hat{\mathbf{x}}_{k\|k-1} + \mathbf{K}_k(\mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_{k\|k-1})$ | 利用新息残差修正先验估计 |
| 方程 5（后验协方差更新） | `pUpdate()` | $\mathbf{P}_{k\|k} = (\mathbf{I} - \mathbf{K}_k\mathbf{H})\mathbf{P}_{k\|k-1}$ | 融合量测后缩小状态不确定度 |

### 1.2 三大工程增强机制

1. **异频传感器自适应矩阵压缩（`setUseAutoAdjustment(true)`）**：
   多传感器往往采样率不同（例如 IMU 1 kHz、气压计 50 Hz、GPS 10 Hz）。开启自动调整后，模块将 `measuredVector()[i] == 0` 视为“本周期该传感器无新数据”，自动剔除无效通道并动态缩小 $\mathbf{z}, \mathbf{H}, \mathbf{R}, \mathbf{K}$ 的行列维数；若本周期所有量测均无效（`measurementValidNum() == 0`），则自动跳过量测更新，仅执行纯预测。
2. **最小方差钳位（`stateMinVariance()`）**：
   每次更新结束后强制检查 $\mathbf{P}_{ii} \ge \text{stateMinVariance}[i]$，防止协方差矩阵长期迭代趋近于 0 导致卡尔曼增益 $\mathbf{K} \to 0$（滤波器“僵化”，不再响应状态缓变）。
3. **带上下文的钩子函数与步骤跳过（扩展 EKF/ESKF/UKF）**：
   `update()` 在 0~6 共 7 个关键节点预留了 `UserFunc = void (*)(KalmanFilter &kf, void *ctx)` 回调（通过 `setUserFunc0()` ~ `setUserFunc6()` 与 `setUserContext()` 绑定），配合 `setSkipEq1()` ~ `setSkipEq5()` 标志位，允许上层算法多实例地替换任意标准方程。

---

## 2. 类接口说明（`alg::KalmanFilter`）

| 分类 | 成员函数 | 说明 |
| :--- | :--- | :--- |
| **初始化与更新** | `void init(uint8_t xhat_size, uint8_t u_size, uint8_t z_size)` / `float *update()` | 按维度动态分配矩阵与缓冲；执行完整五步更新并返回 `filteredValue()` |
| **单步方程** | `measure()`, `xhatMinusUpdate()`, `pminusUpdate()`, `setK()`, `xhatUpdate()`, `pUpdate()` | 拆分后的标准 KF 单步操作 |
| **开关与钩子** | `setUseAutoAdjustment(bool)`, `setSkipEq1..5(bool)`, `setUserContext(void *)`, `setUserFunc0..6(UserFunc)` | 配置异频自适应、方程跳过与非线性扩展回调 |
| **维度与状态** | `xhatSize()`, `uSize()`, `zSize()`, `measurementValidNum()`, `matStatus()`, `setMatStatus(int8_t)` | 查询系统维度、有效观测数与 CMSIS-DSP 矩阵运算状态 |
| **外部数据缓冲** | `filteredValue()`, `measuredVector()`, `controlVector()`, `measurementMap()`, `measurementDegree()`, `matRDiagonalElements()`, `stateMinVariance()` | 外部写入量测/控制量与配置数组，读取后验结果 |
| **矩阵原始数据** | `xhatData()`, `xhatMinusData()`, `uData()`, `zData()`, `pData()`, `pMinusData()`, `fData()`, `fTData()`, `bData()`, `hData()`, `hTData()`, `qData()`, `rData()`, `kData()`, `sData()`, `tempMatrixData()`, `tempMatrix1Data()`, `tempVectorData()`, `tempVector1Data()` | 直接向各矩阵浮点数组写入初值或读取中间数据 |
| **矩阵句柄** | `xhat()`, `xhatMinus()`, `u()`, `z()`, `P()`, `Pminus()`, `F()`, `FT()`, `B()`, `H()`, `HT()`, `Q()`, `R()`, `K()`, `S()`, `tempMatrix()`, `tempMatrix1()`, `tempVector()`, `tempVector1()` | 返回 `alg::Mat &` 供 CMSIS-DSP 矩阵运算使用 |

---

## 3. C++20 使用示例

### 3.1 常规线性卡尔曼滤波（定频传感器）

```cpp
#include "kalman_filter.hpp"
#include <cstring>

static alg::KalmanFilter vel_kf;

void velKfInit(float dt)
{
    // 状态 x = [位置, 速度]^T，观测量 z = [编码器位置]
    vel_kf.init(2, 0, 1);
    vel_kf.setUseAutoAdjustment(false);

    const float F[4] = {1.0f, dt,
                        0.0f, 1.0f};
    const float H[2] = {1.0f, 0.0f};
    const float P[4] = {10.0f, 0.0f,
                        0.0f, 10.0f};
    const float Q[4] = {0.01f, 0.0f,
                        0.0f, 0.1f};
    const float R[1] = {0.5f};

    std::memcpy(vel_kf.fData(), F, sizeof(F));
    std::memcpy(vel_kf.hData(), H, sizeof(H));
    std::memcpy(vel_kf.pData(), P, sizeof(P));
    std::memcpy(vel_kf.qData(), Q, sizeof(Q));
    std::memcpy(vel_kf.rData(), R, sizeof(R));
}

float velKfStep(float encoder_pos)
{
    vel_kf.measuredVector()[0] = encoder_pos;
    float *xhat = vel_kf.update();
    return xhat[1]; // 返回滤波后的速度估计值
}
```

### 3.2 扩展为非线性 EKF（参考 `algorithm/ekf/QuaternionEKF.cpp`）

```cpp
// 初始化 6 维状态、0 维控制、3 维观测
kf.init(6, 0, 3);
kf.setUserContext(this);

// 挂接非线性线性化、雅可比矩阵 H 及卡方检验后验更新回调
kf.setUserFunc1(&MyEkf::onLinearizeF);
kf.setUserFunc2(&MyEkf::onSetJacobianH);
kf.setUserFunc3(&MyEkf::onChiSquareUpdate);

// 跳过标准方程 3、4，由 UserFunc3 接管增益与状态融合
kf.setSkipEq3(true);
kf.setSkipEq4(true);
```

---

## 4. 注意事项与常见坑点

1. **`init()` 使用动态内存分配且无配套释放接口**：内部连续调用约 20 次 `alg::userMalloc()`（FreeRTOS 下为 `pvPortMalloc`），请确保 FreeRTOS 堆空间（`configTOTAL_HEAP_SIZE`）充足，并**仅在系统初始化阶段调用一次**，切勿在运行中反复初始化造成内存泄漏。
2. **维数约束 `z_size <= xhat_size`**：`init()` 中临时矩阵均按 `xhat_size` 分配空间。若传感器观测维数 `z_size > xhat_size`，矩阵运算会发生**堆内存越界**！
3. **`measuredVector()` 每次 `update()` 后会自动清零**：这是为了配合异频传感器自动调整机制；常规用法下，必须在每次调用 `update()` 前重新写入最新量测值。
4. **自动调整模式下的“零值陷阱”**：当 `useAutoAdjustment() == true` 时，`zData()[i] == 0.0f` 会被当成“无新量测”跳过。如果某个物理量本身就可能精确等于 `0.0f`，请勿开启自动调整或给数据加微小偏置。
5. **检查 `matStatus()`**：若 $\mathbf{S} = \mathbf{H}\mathbf{P}'\mathbf{H}^T + \mathbf{R}$ 出现奇异矩阵导致求逆失败（`ARM_MATH_SINGULAR`），滤波器可能发散；确保 $\mathbf{R}$ 矩阵正定（对角线为正数）可避免奇异。
