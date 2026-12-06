# `alg_mpc` — 定长线性 MPC（缓存 Riccati 递推 + 盒约束 ADMM）

本模块为纯 C++20 实现（头文件 `alg_mpc.hpp`、实现文件 `alg_mpc.cpp`，命名空间 `alg`），提供 `alg::Mpc` 类。零动态内存分配、零硬件与 RTOS 依赖、无 `static` 局部状态，适用于离散线性时不变（LTI）系统的有限时域最优控制（如位置-速度双积分伺服、平衡车/倒立摆、云台/机械臂关节跟踪、小维度多变量耦合控制等）。

---

## 1. 核心特性

1. **离线缓存 Riccati 递推（Cached Riccati）**：初始化时在双精度下求解离散代数 Riccati 方程（DARE）与有限时域尾部增益并存入缓存；在线每拍无需任何矩阵求逆，仅做向量-矩阵乘加。
2. **双套缓存无缝切换**：`Mpc::init()` 一次性构建无状态约束（$\rho_x = 0$）与有状态约束（$\rho_x = \rho$）两套缓存，运行时调用 `setStateBounds()` 开关状态约束无需重新分解。
3. **带超松弛的盒约束 ADMM**：利用交替方向乘子法（ADMM）把线性动力学等式约束与输入/状态盒约束解耦；开启状态约束时自动启用 $\alpha = 1.5$ 超松弛加速收敛。
4. **严格可行性认证与三级回退**：ADMM 结束后强制执行实际单精度前向仿真校验，必要时自动触发 **1D/2D 半平面最小距离几何修复 → 上拍计划左移回退 → 稳态 LQR 反馈回退 → 凸混合逼近**，杜绝“未完全收敛时吐出越界指令”。
5. **热启动（Warm Start）**：每拍成功后将控制/状态投影与对偶变量左移一拍供下周期复用，稳态或平滑跟踪场景下通常 1~5 次迭代即可收敛。
6. **全链路数值安全**：初始化阶段采用对角归一化 Cholesky 严格校验 $Q, P_N \succeq 0$ 与 $R \succ 0$；在线求解任何步骤出现 `NaN`/`Inf` 立即中止并把 `out()` 钳位至距 0 最近的合法输入。

---

## 2. 核心原理与求解流程

### 2.1 优化问题建模

给定离散线性系统 $x_{k+1} = A x_k + B u_k$、当前状态 $x_0$ 与常值参考 $x_{\mathrm{ref}}$，本模块求解如下 $N$ 步有限时域二次规划（QP）：

$$
\min_{u_{0..N-1},\, x_{1..N}} \;\;
\frac{1}{2} \sum_{k=0}^{N-1} \Big( (x_k - x_{\mathrm{ref}})^T Q (x_k - x_{\mathrm{ref}}) + u_k^T R u_k \Big)
+ \frac{1}{2} (x_N - x_{\mathrm{ref}})^T P_N (x_N - x_{\mathrm{ref}})
$$

约束条件：
- 系统动力学：$x_{k+1} = A x_k + B u_k$，$k = 0, \dots, N-1$
- 输入盒约束（始终启用）：$u_{\min} \le u_k \le u_{\max}$
- 状态盒约束（按 `state_mask` 掩码按分量可选启用）：$x_{\min,i} \le x_{k+1,i} \le x_{\max,i}$

> 注意：参考状态 $x_{\mathrm{ref}}$ 在整个预测时域内视为常数，状态盒约束作用于**预测状态** $x_1, \dots, x_N$（不含已发生的测量值 $x_0$）。

### 2.2 缓存 Riccati 递推（离线阶段）

引入 ADMM 分裂变量 $(z_u, z_x)$ 与缩放对偶变量 $(y_u, y_x)$ 后，原始子问题等价于在代价矩阵上叠加对角惩罚项 $Q_{\mathrm{aug}} = Q + \rho_x I$、$P_{N,\mathrm{aug}} = P_N + \rho_x I$、$R_{\mathrm{aug}} = R + \rho_u I$ 的无约束线性二次调节器（LQR）问题，其二次项 Hessian 在整个生命周期内保持不变：

```text
1. 从 P = 0 开始在 double 精度下迭代增广 Riccati 方程（最多 32768 步，相对变化 <= 1e-11）：
     H     = (R + ρ_u I) + B^T P B
     C1    = H^{-1}                         （针对 nu = 1 或 2 做闭式 LDL^T 求逆）
     K     = C1 * B^T P A
     P_new = (Q + ρ_x I) + A^T P A - (B^T P A)^T K
   得到稳态解 P_∞、K_∞、C1_∞ 与稳态闭环转置矩阵 C2 = (A - B K_∞)^T。

2. 从终端 P_N + ρ_x I 反向递推 N 步：
   - 若某步 P_{step+1} 与 P_∞ 的相对误差 <= 1e-8，记录 steady_prefix = step + 1 并提前终止；
   - step < steady_prefix 的所有前缀步共享 steady（K_∞, C1_∞, C2），尾部 step >= steady_prefix 存入 stages[step]。
```

### 2.3 状态/输入盒约束 ADMM（在线迭代阶段）

每次调用 `Mpc::calculate()` 先计算参考线性梯度 `ref_grad = -Q * x_ref`、`term_grad = -P_N * x_ref`，随后最多执行 `iteration_limit_` 轮 ADMM：

1. **反向前馈递推（`backward()`）**：从 $k = N-1$ 到 $0$ 递推伴随向量 $p_k$，计算每步仿射前馈项 `feedforward_[k]`；
2. **前向仿真与盒投影（`forward()` + `project()`）**：从 $x_0$ 出发逐拍计算无约束控制量 $u_k = -(K_k x_k + ff_k)$、推演动力学 $x_{k+1} = A x_k + B u_k$、执行超松弛与盒投影（开启状态约束时松弛因子 $\alpha = 1.5$，仅输入约束时 $\alpha = 1.0$），同步统计 $L_\infty$ 原始残差与对偶残差；
3. **收敛判据**：当原始残差与对偶残差均 $\le \text{tolerance}$ 时置 `converged_ = true` 并提前退出循环。

### 2.4 可行性修复与三级回退（`certifyPrediction()`）

1. **首选 — ADMM 计划（`PlanSource::Admm`）**：用 `projected_u_` 从 $x_0$ 逐拍做真实前向推演；若某拍越出状态盒，调用 `repairInput()` 在 $n_u \in \{1, 2\}$ 输入空间中解析求取距原输入最近的合法多胞体边界点。
2. **一级回退 — 上拍计划左移（`PlanSource::Shifted`）**：若 ADMM 计划不可单步修复且存在上拍有效计划，将上拍计划左移一拍并配合单步几何修复。
3. **二级回退 — 稳态 LQR 反馈（`PlanSource::Feedback`）**：以稳态增益 $K_\infty$ 围绕原点（或盒中点）做饱和反馈并配合单步几何修复。
4. **凸混合逼近（`approachAdmmPlan()`）**：触发回退时沿“安全回退计划 → ADMM 计划”线段解析求最大不越界比例。
5. **输出与热启动移位**：认证通过后将第 0 步控制量写入 `out_`，预测轨迹写入 `prediction_`；若开启 `warm_start`，将分裂与对偶变量左移一拍。

---

## 3. 编译期维度上限、配置结构体与成员函数（`alg::Mpc`）

### 3.1 编译期上限常量（可在编译选项中用 `-D` 覆盖）

| 常量 / 宏 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `Mpc::kMaxStateDim`（`-DALG_MPC_MAX_STATE_DIM`） | `6` | 最大状态维数 $n_x$（缩小可显著降低 `alg::Mpc` 内存占用） |
| `Mpc::kMaxCtrlDim`（`-DALG_MPC_MAX_CTRL_DIM`） | `2` | 最大控制维数 $n_u$（**内部闭式求逆与几何修复仅支持 1 或 2，请勿改大于 2**） |
| `Mpc::kMaxHorizon`（`-DALG_MPC_MAX_HORIZON`） | `25` | 最大预测步数 $N$ |
| `Mpc::kMaxIterations` | `32U` | 单周期 ADMM 迭代次数硬上限 |

### 3.2 初始化配置结构体 (`alg::Mpc::Config`)

| 字段 | 含义 | 约束与要求 |
| :--- | :--- | :--- |
| `state_dim` | 实际状态维数 $n_x$ | `1 <= state_dim <= kMaxStateDim` |
| `control_dim` | 实际输入维数 $n_u$ | `1 <= control_dim <= kMaxCtrlDim`（仅 `1` 或 `2`） |
| `horizon` | 预测步数 $N$ | `1 <= horizon <= kMaxHorizon` |
| `a` / `b` | 离散状态转移矩阵 $A$ `[nx*nx]`、输入矩阵 $B$ `[nx*nu]` | 行优先，元素全部有限 |
| `q` / `r` / `terminal_weight` | 权重矩阵 $Q, R, P_N$ | 行优先；$Q, P_N$ **对称半正定**，$R$ **对称正定** |
| `u_min` / `u_max` | 输入盒约束下/上限 `[nu]` | 有限且 `u_min[i] <= u_max[i]` |
| `rho` | ADMM 惩罚系数 $\rho$ | 有限且 `> 0.0f` |
| `max_iterations` | 单周期 ADMM 最大迭代次数 | `1 <= max_iterations <= kMaxIterations` |
| `tolerance` | 原始/对偶残差收敛容差 | 有限且 `> 0.0f`（例如 `1e-3f ~ 1e-4f`） |
| `warm_start` | 是否开启热启动 | 默认 `true` |

### 3.3 成员函数一览

- `Mpc() = default;` / `explicit Mpc(const Config &cfg)`
- `bool init(const Config &cfg)`：校验参数并离线构建双套 Riccati 缓存（默认 `stateMask() == 0`）。
- `bool setInputBounds(const float *u_min, const float *u_max)`：在线更新输入上下限（会重置热启动）。
- `bool setStateBounds(const float *x_min, const float *x_max, uint32_t mask)`：设置状态盒约束；`mask` 第 $i$ 位为 `1` 表示约束 $x_i$，传 `0U` 关闭全部状态约束。
- `void setNow(const float *x_now)` / `void setRef(const float *x_ref)`：写入当前测量状态与参考状态。
- `void resetWarmStart()`：重置热启动缓存与上拍可行计划，并将 `out()` 安全归位到靠近 0 的合法输入。
- `bool calculate()`：执行一拍 ADMM 求解与可行性认证。
- `bool getPredictedState(int step, float *state_out) const`：读取最近成功求解的第 `step`（`1..horizon()`）步预测状态。
- 只读查询：`stateDim()`, `controlDim()`, `horizon()`, `stateMask()`, `iterations()`, `isInitialized()`, `isConverged()`, `isPredictionValid()`, `const float *out() const`, `float out(int idx) const`, `outArray()`。

---

## 4. C++20 使用示例

### 双积分位置-速度伺服控制示例（100 Hz，含速度状态约束）

以 1 维平动/旋转伺服为例，状态 $x = [p, v]^T$，输入 $u = a$，采样周期 $T_s = 0.01\,\text{s}$：

$$
A = \begin{bmatrix} 1 & T_s \\ 0 & 1 \end{bmatrix}, \quad
B = \begin{bmatrix} \frac{1}{2} T_s^2 \\ T_s \end{bmatrix}
$$

```cpp
#include "alg_mpc.hpp"

// 务必定义为 static / 全局变量，切勿放在任务栈上（默认配置约 7.0 KB）
static alg::Mpc axis_mpc;

bool axisMpcInit()
{
    constexpr float kDt = 0.01f; // 100 Hz 控制周期

    constexpr float kA[2 * 2] = {
        1.0f, kDt,
        0.0f, 1.0f,
    };
    constexpr float kB[2 * 1] = {
        0.5f * kDt * kDt,
        kDt,
    };
    constexpr float kQ[2 * 2] = {
        200.0f, 0.0f,
        0.0f,   10.0f,
    };
    constexpr float kR[1 * 1] = {
        0.5f,
    };
    constexpr float kPN[2 * 2] = {
        400.0f, 0.0f,
        0.0f,   20.0f,
    };
    constexpr float kUMin[1] = {-20.0f}; // 加速度下限 (m/s^2)
    constexpr float kUMax[1] = { 20.0f}; // 加速度上限 (m/s^2)

    alg::Mpc::Config cfg{};
    cfg.state_dim       = 2;
    cfg.control_dim     = 1;
    cfg.horizon         = 12;
    cfg.a               = kA;
    cfg.b               = kB;
    cfg.q               = kQ;
    cfg.r               = kR;
    cfg.terminal_weight = kPN;
    cfg.u_min           = kUMin;
    cfg.u_max           = kUMax;
    cfg.rho             = 2.0f;
    cfg.max_iterations  = 16U;
    cfg.tolerance       = 1e-3f;
    cfg.warm_start      = true;

    if (!axis_mpc.init(cfg))
    {
        return false;
    }

    // 可选：仅对状态分量 x[1]（速度）施加盒约束 [-3.0, +3.0] m/s，mask = bit1 (0x02)
    constexpr float kXMin[2] = {-100.0f, -3.0f};
    constexpr float kXMax[2] = { 100.0f,  3.0f};
    return axis_mpc.setStateBounds(kXMin, kXMax, (1U << 1));
}

float axisMpcStep10ms(float pos_ref, float pos_now, float vel_now, bool enabled)
{
    if (!enabled)
    {
        axis_mpc.resetWarmStart();
        return 0.0f;
    }

    const float x_now[2] = {pos_now, vel_now};
    const float x_ref[2] = {pos_ref, 0.0f};

    axis_mpc.setNow(x_now);
    axis_mpc.setRef(x_ref);

    if (!axis_mpc.calculate())
    {
        // 求解失败（如状态深度越界且物理上不可行）：out(0) 已自动钳位到安全值
        return axis_mpc.out(0);
    }

    // 如需监控第 1 步预测状态，可调用 getPredictedState
    float x_pred1[2]{};
    (void)axis_mpc.getPredictedState(1, x_pred1);

    return axis_mpc.out(0);
}
```

---

## 5. STM32F407 上的 RAM、算力与调参注意事项

### 5.1 RAM 与栈空间占用

- **实例体积（BSS/静态区）**：在默认常量（`kMaxStateDim=6, kMaxCtrlDim=2, kMaxHorizon=25`）下，`sizeof(alg::Mpc)` 约为 **7.0 KB**。
  - **严禁**将 `alg::Mpc` 定义为函数局部变量，否则会直接冲爆 FreeRTOS 任务栈（通常仅 512 B ~ 2 KB）。
  - 若工程实际只需 `nx <= 4, N <= 15`，可在编译选项中定义 `-DALG_MPC_MAX_STATE_DIM=4 -DALG_MPC_MAX_HORIZON=15`，实例体积可缩减至约 **2.8 KB**。
- **栈峰值占用**：`init()` 在双精度下做 DARE 递推，栈峰值约 **1.3 KB**（初始化任务栈建议预留 ≥ 2 KB）；`calculate()` 全程使用单精度 `float`，栈峰值约 **0.5 KB**。

### 5.2 STM32F407 (168 MHz, Cortex-M4F) 算力评估

- 小维度推荐配置（$n_x = 2\sim 4,\; n_u = 1\sim 2,\; N = 10\sim 15,\; \text{iter} \le 12$）：在 `-O2` + 硬件单精度 FPU 下，单拍耗时通常在 **数十至百余微秒** 量级，适合 **50 Hz ~ 500 Hz** 外环控制。
- 最大维度满载（$n_x = 6,\; n_u = 2,\; N = 25,\; \text{iter} = 32$）：单拍可达 **1 ms 以上**，不建议放进 1 kHz 高频中断中直接运行。
- `init()` 中的 DARE 迭代使用 `double`（Cortex-M4F 走软件模拟），请放在系统启动阶段，切勿在实时控制环内反复调用。

### 5.3 调参经验与常见坑点

1. **权重矩阵量纲与比例**：先用 Bryson 准则粗设对角权重 $Q_{ii} \approx 1 / e_{i,\max}^2$，$R_{jj} \approx 1 / u_{j,\max}^2$；终端权重 `terminal_weight` 建议取 $2Q \sim 10Q$ 或离线 DARE 稳态解 $P_\infty$。
2. **ADMM 惩罚系数 `rho` 的选择**：取与 $R$（及 $Q$）同量级（例如 `1.0f ~ 5.0f`），通过观察 `iterations()` 和 `isConverged()` 微调，使 `iterations()` 稳定小于 `max_iterations`。
3. **慎用过紧的状态盒约束**：只对真正需要限幅的状态置位 `mask`，并为状态上下限预留传感器噪声裕度。
4. **控制周期一致性**：矩阵 $(A, B)$ 必须按实际任务调度周期 $T_s$ 精确离散化（推荐 ZOH）。
5. **切换模式/使能恢复记得调用 `resetWarmStart()`**：避免残留的对偶变量与上拍计划导致首拍拉扯。
