# `ekf` — 四元数扩展卡尔曼滤波（Quaternion EKF）姿态解算模块

本模块为纯 C++20 实现（头文件 `QuaternionEKF.hpp`、实现文件 `QuaternionEKF.cpp`，命名空间 `alg`），提供 `alg::QuaternionEkf` 类（支持多实例）。基于底层通用框架 `alg::KalmanFilter` 实现 6 轴 IMU（陀螺仪 + 加速度计）的三维姿态解算，在融合姿态四元数的同时在线估计陀螺仪 X/Y 轴零偏，并引入**卡方检验（Chi-Square Test）**、**自适应增益缩放**、**渐消记忆滤波**与**发散保护**机制，可在高机动/撞击工况下有效抑制线性加速度对姿态的污染。

---

## 1. 模块用途与核心原理

### 1.1 状态向量与观测模型

- **6 维状态向量**：
  $$\mathbf{x} = \begin{bmatrix} q_0 & q_1 & q_2 & q_3 & b_{gx} & b_{gy} \end{bmatrix}^T$$
  其中 $(q_0, q_1, q_2, q_3)$ 为载体到导航系的单位姿态四元数，$(b_{gx}, b_{gy})$ 为陀螺仪 X/Y 轴零偏（Z 轴与重力方向平行，单靠加速度计不可观，因此 `gyroBias()[2]` 恒为 `0`）。
- **状态预测（四元数微分方程离散化）**：
  去零偏后的角速度 $\boldsymbol{\omega} = \boldsymbol{\omega}_{\text{meas}} - \mathbf{b}_g$，在周期 $\Delta t$ 内按一阶龙格-库塔构造状态转移矩阵 $\mathbf{F}$ 的左上角 $4 \times 4$ 块：
  $$\hat{\mathbf{q}}_{k|k-1} = \left(\mathbf{I}_4 + \frac{\Delta t}{2}\boldsymbol{\Omega}(\boldsymbol{\omega})\right)\hat{\mathbf{q}}_{k-1|k-1}$$
  预测后立即归一化，并在线性化点处填充 $\mathbf{F}$ 右上角 $4 \times 2$ 的雅可比偏导块 $\frac{\partial \mathbf{q}}{\partial \mathbf{b}_g}$ 用于协方差传播。
- **3 维非线性观测模型**：
  对加速度计做一阶低通滤波并单位化，得到机体系下的重力方向量测 $\mathbf{z}_k = \mathbf{a}_k / \|\mathbf{a}_k\|$。
  由先验四元数预测的机体系重力方向为：
  $$h(\hat{\mathbf{x}}_{k|k-1}) = \begin{bmatrix} 2(q_1 q_3 - q_0 q_2) \\ 2(q_0 q_1 + q_2 q_3) \\ q_0^2 - q_1^2 - q_2^2 + q_3^2 \end{bmatrix}$$
  在内部 `setH()` 回调中计算 $3 \times 6$ 观测雅可比矩阵 $\mathbf{H} = \frac{\partial h}{\partial \mathbf{x}}$。

### 1.2 抗干扰与鲁棒性机制（核心亮点）

1. **卡方检验（Chi-Square Test）**：
   计算新息残差 $\mathbf{e}_k = \mathbf{z}_k - h(\hat{\mathbf{x}}_{k|k-1})$ 的马氏距离平方：
   $$r_k = \mathbf{e}_k^T (\mathbf{H}\mathbf{P}_{k|k-1}\mathbf{H}^T + \mathbf{R})^{-1} \mathbf{e}_k$$
   - 若 $r_k < 0.5 \cdot T_{\chi^2}$：标记滤波器已收敛（`converged() == true`）。
   - 若已收敛且 $r_k > T_{\chi^2}$：说明加速度计受到剧烈线加速度或撞击干扰，**拒绝本次量测更新**（仅用陀螺仪纯积分预测）。
2. **发散保护**：
   若载体处于平稳状态（`stable() == true`，即 $\|\boldsymbol{\omega}\| < 0.3\text{ rad/s}$ 且 $\|\mathbf{a}\| \in [9.3, 10.3]\text{ m/s}^2$）却连续超过 50 拍未通过卡方检验，说明滤波器自身已发散，此时自动清除收敛标志并强制恢复加速度计融合以重新拉回姿态。
3. **自适应增益缩放与方向余弦加权**：
   当 $0.1 T_{\chi^2} < r_k \le T_{\chi^2}$ 时，按线性比例缩小卡尔曼增益 `adaptiveGainScale()`，残差越大越相信陀螺仪；零偏修正量还按各轴与重力夹角余弦加权并限幅至 $\pm 0.01 \cdot \Delta t$，同时屏蔽加速度计对偏航角（Yaw）的干扰。
4. **渐消记忆滤波（Fading Factor $\lambda$）**：
   每次预测将零偏协方差 $P_{44}, P_{55}$ 除以 $\lambda$（如 `0.9996f`）并上限钳位到 `10000`，防止零偏方差过度收敛导致无法跟踪温漂。

---

## 2. 类接口说明（`alg::QuaternionEkf`）

### 2.1 核心方法

- `QuaternionEkf() = default;`
- `void init(const float init_quaternion[4], float process_noise1, float process_noise2, float measure_noise, float lambda, float lpf)`
  初始化四元数 EKF 实例，分配底层 6 维 `KalmanFilter` 矩阵并绑定回调（推荐参数：`Q1 = 10.0f`、`Q2 = 0.001f`、`R = 1000000.0f`、`lambda = 0.9996f`、`lpf = 0.0f` 或 `0.0085f`）。
- `void update(float gx, float gy, float gz, float ax, float ay, float az, float dt)`
  输入最新一拍陀螺仪角速度（`rad/s`）、加速度计数据（`m/s²`）与周期 `dt`（`s`），更新四元数、欧拉角与累计偏航角。

### 2.2 只读状态查询

| 成员函数 | 返回值 / 单位 | 说明 |
| :--- | :--- | :--- |
| `q()` | `const float *`（长度 4） | 后验单位四元数 `[q0, q1, q2, q3]` |
| `roll()`, `pitch()`, `yaw()` | `float`（度 °） | 欧拉角，`yaw ∈ [-180, 180]` |
| `yawTotalAngle()`, `yawRoundCount()` | `float`（度 °）/ `int16_t` | 多圈连续累计偏航角与圈数 |
| `gyroBias()`, `gyro()`, `accel()` | `const float *`（长度 3） | 在线估计零偏（X/Y 有效，Z 恒为 0）、当前角速度与滤波后加速度 |
| `initialized()`, `converged()`, `stable()` | `bool` | 初始化、收敛、载体平稳标志 |
| `errorCount()`, `updateCount()` | `uint64_t` | 连续卡方拒检计数与总更新次数 |
| `gyroNorm()`, `accelNorm()`, `chiSquare()`, `adaptiveGainScale()` | `float` | 角速度/加速度模长、卡方检验值与自适应增益缩放系数 |
| `debugP()`, `debugK()`, `debugH()` | `const float *` | 调试用矩阵镜像缓冲（长度 36 / 18 / 18） |

---

## 3. C++20 使用示例

```cpp
#include "QuaternionEKF.hpp"

static alg::QuaternionEkf imu_ekf;

void insEkfInit()
{
    // 初始四元数（静止时可通过重力向量对齐计算，或默认单位四元数 [1, 0, 0, 0]）
    constexpr float kInitQ[4] = {1.0f, 0.0f, 0.0f, 0.0f};

    // 使用推荐参数初始化：Q1=10, Q2=0.001, R=1000000, lambda=0.9996, lpf=0
    imu_ekf.init(kInitQ, 10.0f, 0.001f, 1000000.0f, 0.9996f, 0.0f);
}

void insEkfTask1kHz(float gx, float gy, float gz, float ax, float ay, float az, float dt)
{
    // 注意单位：陀螺仪 rad/s，加速度计 m/s^2，周期 s
    imu_ekf.update(gx, gy, gz, ax, ay, az, dt);

    const float yaw       = imu_ekf.yaw();
    const float yaw_total = imu_ekf.yawTotalAngle();
    const float pitch     = imu_ekf.pitch();
    const float roll      = imu_ekf.roll();
    (void)yaw;
    (void)yaw_total;
    (void)pitch;
    (void)roll;
}
```

---

## 4. 调参建议与常见注意事项

1. **输入物理量单位必须严格一致**：
   - `gx, gy, gz` 必须是 **rad/s**（弧度每秒），若传入 `deg/s` 会导致姿态瞬间发散。
   - `ax, ay, az` 必须是 **m/s²**（约 `9.8` 量级），因为 `stable()` 判断基于 `9.8f ± 0.5f`；若传入以 `g`（`1.0` 量级）为单位的数据，`stable()` 将永远为 `false`，发散保护会失效。
2. **仅靠 6 轴无法抑制 Yaw 轴零漂**：由于没有磁力计，加速度计无法观测绕重力轴（Z 轴）的旋转，因此 `gyroBias()[2]` 恒为 `0`。使用前仍建议在开机静止阶段对陀螺仪 Z 轴做一次静态零偏标定。
3. **重复调用 `init()` 会内存泄漏**：`init()` 内部调用 `KalmanFilter::init()` 动态分配堆内存，只应在系统初始化阶段调用一次。
4. **与本工程 `vqf/` 模块的对比**：当前默认启用 `alg::VqfFilter`（内置静止检测 + 运动零偏估计，计算量更小且零动态内存分配），`alg::QuaternionEkf` 作为经典备选姿态解算算法保留，可根据实际云台机动特性按需切换。
