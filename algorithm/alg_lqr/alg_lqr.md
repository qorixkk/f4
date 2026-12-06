# `alg_lqr` — 定长全状态反馈 LQR 控制器

本模块为纯 C++20 实现（头文件 `alg_lqr.hpp`、实现文件 `alg_lqr.cpp`，命名空间 `alg`），提供 `alg::Lqr` 类。无动态内存分配，提供面向嵌入式实时控制的多输入多输出（MIMO）全状态反馈线性二次调节器（LQR）执行核，支持运行时在线增益调度（如轮腿机器人随腿长插值更新 $\mathbf{K}$）、逐通道不对称饱和限幅及 `NaN`/`Inf` 故障安全回零。

---

## 1. 核心原理与数学公式

### 1.1 连续/离散 LQR 最优控制问题

考虑线性化后的状态空间模型（连续域 $\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}\mathbf{u}$ 或离散域 $\mathbf{x}_{k+1} = \mathbf{A}_d\mathbf{x}_k + \mathbf{B}_d\mathbf{u}_k$），LQR 旨在最小化二次型代价函数：

$$J = \int_0^{\infty} \left(\tilde{\mathbf{x}}^T \mathbf{Q} \tilde{\mathbf{x}} + \mathbf{u}^T \mathbf{R} \mathbf{u}\right) dt, \qquad \mathbf{Q} \succeq 0,\; \mathbf{R} \succ 0$$

其中 $\tilde{\mathbf{x}} = \mathbf{x} - \mathbf{x}_{\text{ref}}$ 为状态偏差。通过离线求解代数黎卡提方程（CARE / DARE）得到正定解 $\mathbf{P}$ 后，最优反馈增益矩阵为：

$$\mathbf{K} = \mathbf{R}^{-1}\mathbf{B}^T\mathbf{P} \quad (\text{连续域}), \qquad \mathbf{K} = (\mathbf{R} + \mathbf{B}_d^T\mathbf{P}\mathbf{B}_d)^{-1}\mathbf{B}_d^T\mathbf{P}\mathbf{A}_d \quad (\text{离散域})$$

### 1.2 在线控制律与符号约定

本模块在线执行的控制律为：

$$\mathbf{u}_{\text{raw}} = \mathbf{K}(\mathbf{x}_{\text{ref}} - \mathbf{x}_{\text{now}}) = -\mathbf{K}(\mathbf{x}_{\text{now}} - \mathbf{x}_{\text{ref}})$$

随后逐通道执行限幅：

$$u_i = \operatorname{clip}\!\left(\sum_{j=0}^{n-1} K_{ij}\bigl(x_{\text{ref}, j} - x_{\text{now}, j}\bigr),\; u_{\min, i},\; u_{\max, i}\right), \quad i = 0, \dots, m - 1$$

> **与 MATLAB / Python `control` 的符号一致性**：MATLAB `K = lqr(A, B, Q, R)` / `dlqr(Ad, Bd, Q, R)` 求得的 `K` 对应 $\mathbf{u} = -\mathbf{K}(\mathbf{x} - \mathbf{x}_{\text{ref}}) = +\mathbf{K}(\mathbf{x}_{\text{ref}} - \mathbf{x})$，与本模块完全一致，**无需对 `K` 取负号**。

---

## 2. 类接口与容量常量（`alg::Lqr`）

### 2.1 编译期容量上限

| 常量 / 宏 | 默认值 | 含义 |
| :--- | :--- | :--- |
| `Lqr::kMaxStateDim`（可通过 `-DALG_LQR_MAX_STATE_DIM=...` 覆盖） | `8` | 静态分配支持的最大状态维度 $n$ |
| `Lqr::kMaxCtrlDim`（可通过 `-DALG_LQR_MAX_CTRL_DIM=...` 覆盖） | `4` | 静态分配支持的最大控制维度 $m$ |

### 2.2 成员函数一览

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `Lqr() = default;` / `Lqr(int state_dim, int control_dim, const float *gain_k, const float *u_min, const float *u_max)` | 默认构造或参数构造 |
| 初始化 | `bool init(int state_dim, int control_dim, const float *gain_k, const float *u_min, const float *u_max)` | 校验维度、`gain_k`（行优先 $m \times n$）及 `u_min <= u_max` |
| 在线改增益 | `bool setGain(const float *gain_k)` | 运行时在线更新增益矩阵 $\mathbf{K}$（不清空 `x_ref`/`x_now`），适合增益调度 |
| 设置状态 | `void setRef(const float *x_ref)` / `void setNow(const float *x_now)` | 写入期望参考状态与当前实际状态（长度不少于 `stateDim()`） |
| 反馈计算 | `bool calculate()` | 执行一次矩阵乘加与限幅；异常时全部输出安全置为限幅后的 `0` 并返回 `false` |
| 只读查询 | `stateDim()`, `controlDim()`, `isInitialized()`, `const float *out() const`, `float out(int idx) const`, `outArray()`, `xRef()`, `xNow()` | 查询维度、状态与限幅后控制输出 |

---

## 3. C++20 使用示例

### 平衡车 4 状态 1 输入 LQR 控制（1 kHz）

状态向量 $\mathbf{x} = [s,\; \dot{s},\; \theta,\; \dot{\theta}]^T$（位移、速度、倾角、角速度），控制输入 $u = \tau$（轮毂力矩）：

```cpp
#include "alg_lqr.hpp"

static alg::Lqr balance_lqr;

bool balanceLqrInit()
{
    // MATLAB dlqr(Ad, Bd, Q, R) 离线求得的 1x4 行优先增益矩阵
    constexpr float kGainMat[1 * 4] = { -1.2f, -3.5f, -28.0f, -4.8f };
    constexpr float kUMin[1]        = { -12.0f }; // 力矩下限 (N·m)
    constexpr float kUMax[1]        = {  12.0f }; // 力矩上限 (N·m)

    return balance_lqr.init(4, 1, kGainMat, kUMin, kUMax);
}

float balanceLqrStep1ms(float target_pos, float target_vel,
                        float pos, float vel, float pitch, float pitch_rate)
{
    const float x_ref[4] = { target_pos, target_vel, 0.0f, 0.0f };
    const float x_now[4] = { pos, vel, pitch, pitch_rate };

    balance_lqr.setRef(x_ref);
    balance_lqr.setNow(x_now);

    if (!balance_lqr.calculate())
    {
        // 出现 NaN/Inf 时内部已将 out 安全置 0
        return 0.0f;
    }
    return balance_lqr.out(0);
}
```

---

## 4. 工程调参步骤与常见坑点

### 推荐调参步骤（Bryson 准则起手）

1. **按 Bryson 准则设定初始权重 $\mathbf{Q}, \mathbf{R}$**：
   $$Q_{ii} = \frac{1}{x_{i,\max}^2}, \qquad R_{jj} = \frac{1}{u_{j,\max}^2}$$
   其中 $x_{i,\max}$ 和 $u_{j,\max}$ 分别是各状态允许的最大偏差与执行器最大输出，这一步可自动消除不同物理量纲（如米与弧度）带来的量级失衡。
2. **离散化再求解**：嵌入式控制周期为 $T_s$（如 $1\text{ ms}$ 或 $2\text{ ms}$），优先使用 `dlqr` 而非 `lqr`，避免较高延迟下连续域设计失稳。
3. **定向微调**：
   - 响应慢、静差大 $\rightarrow$ 增大对应位置/角度项的 $Q_{ii}$ 或减小 $R$；
   - 超调或高频振荡 $\rightarrow$ 增大对应速度/角速度项的 $Q_{ii}$ 或增大 $R$；
   - 执行器频繁饱和 $\rightarrow$ 增大对应通道的 $R_{jj}$。
4. **工况变化大时采用多项式拟合 + `setGain()`**：例如轮腿机器人可离线计算多个腿长 $L_0$ 下的 $\mathbf{K}(L_0)$，用二次多项式拟合每个元素 $K_{ij}(L_0)$，每周期在线更新。

### 常见坑点

- **角度状态未做最短路径归一化**：当 $\mathbf{x}$ 中包含偏航角 $\psi \in (-\pi, \pi]$ 时，直接相减 `x_ref - x_now` 会在 $\pm\pi$ 处产生 $2\pi$ 跳变！调用 `setRef`/`setNow` 前应把误差归一化（例如令 `x_ref[yaw] = x_now[yaw] + wrap_pi(yaw_ref - yaw_now)`）。
- **状态/控制单位与建模单位不一致**：MATLAB 建模通常用 SI 单位（`m`, `rad`, `rad/s`, `N·m`），若传感器喂入 `deg` 或 `rpm` 而未换算，增益会差出几十倍导致瞬间发散。
- **速度项噪声未滤波**：LQR 的速度/角速度状态反馈本质上等价于微分项，若直接喂入未经滤波的编码器差分速度，电机容易高频啸叫。
- **LQR 本身不含积分项**：面对恒定外扰（如斜坡重力、重心偏置）会产生稳态静差；工程上可附加增广积分状态 $\int e\,dt$，或叠加前馈补偿 $\mathbf{u} = \mathbf{u}_{\text{LQR}} + \mathbf{u}_{\text{ff}}$。
