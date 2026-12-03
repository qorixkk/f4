# `alg_mpc` — 定长线性 MPC（缓存 Riccati 递推 + 盒约束 ADMM）

本模块为纯 C11 实现（移植自 `MermaidFAR/H7_BSP`），零动态内存分配、零硬件与 RTOS 依赖、无 `static` 局部状态，适用于离散线性时不变（LTI）系统的有限时域最优控制（如位置-速度双积分伺服、平衡车/倒立摆、云台/机械臂关节跟踪、小维度多变量耦合控制等）。

---

## 1. 核心特性

1. **离线缓存 Riccati 递推（Cached Riccati）**：初始化时在双精度下求解离散代数 Riccati 方程（DARE）与有限时域尾部增益并存入缓存；在线每拍无需任何矩阵求逆，仅做向量-矩阵乘加。
2. **双套缓存无缝切换**：`ALG_MPC_Init` 一次性构建 `cache[0]`（无状态约束，$\rho_x = 0$）与 `cache[1]`（有状态约束，$\rho_x = \rho$），运行时调用 `ALG_MPC_SetStateBounds()` 开关状态约束无需重新分解。
3. **带超松弛的盒约束 ADMM**：利用交替方向乘子法（ADMM）把线性动力学等式约束与输入/状态盒约束解耦；开启状态约束时自动启用 $\alpha = 1.5$ 超松弛加速收敛。
4. **严格可行性认证与三级回退**：ADMM 结束后强制执行实际单精度前向仿真校验，必要时自动触发 **1D/2D 半平面最小距离几何修复 → 上拍计划左移回退 → 稳态 LQR 反馈回退 → 凸混合逼近**，杜绝“未完全收敛时吐出越界指令”。
5. **热启动（Warm Start）**：每拍成功后将控制/状态投影与对偶变量左移一拍供下周期复用，稳态或平滑跟踪场景下通常 1~5 次迭代即可收敛。
6. **全链路数值安全**：初始化阶段采用对角归一化 Cholesky 严格校验 $Q, P_N \succeq 0$ 与 $R \succ 0$；在线求解任何步骤出现 `NaN`/`Inf` 立即中止并把 `out[]` 钳位至距 0 最近的合法输入。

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
     H    = (R + ρ_u I) + B^T P B
     C1   = H^{-1}                         （针对 nu = 1 或 2 做闭式 LDL^T 求逆）
     K    = C1 * B^T P A
     P_new = (Q + ρ_x I) + A^T P A - (B^T P A)^T K
   得到稳态解 P_∞、K_∞、C1_∞ 与稳态闭环转置矩阵 C2 = (A - B K_∞)^T。

2. 从终端 P_N + ρ_x I 反向递推 N 步：
   - 若某步 P_{step+1} 与 P_∞ 的相对误差 <= 1e-8，记录 steady_prefix = step + 1 并提前终止；
   - step < steady_prefix 的所有前缀步共享 steady（K_∞, C1_∞, C2），尾部 step >= steady_prefix 存入 stages[step]。
```

### 2.3 状态/输入盒约束 ADMM（在线迭代阶段）

每次调用 `ALG_MPC_Calculate(mpc)` 先计算参考线性梯度 `ref_grad = -Q * x_ref`、`term_grad = -P_N * x_ref`，随后最多执行 `iteration_limit` 轮 ADMM：

1. **反向前馈递推（`mpc_backward`）**：从 $k = N-1$ 到 $0$ 递推伴随向量 $p_k$，计算每步仿射前馈项 `feedforward[k]`：
   - 终端：$p_N = -P_N x_{\mathrm{ref}} + \rho (y_{x,N-1} - z_{x,N-1})$（仅开启状态约束时含后项）；
   - 前馈：$ff_k = C_{1,k} \big(\rho (y_{u,k} - z_{u,k}) + B^T p_{k+1}\big)$；
   - 伴随更新：稳态前缀直接利用 $C_2 p_{k+1} - K_\infty^T \rho(y_{u,k} - z_{u,k})$，尾部使用 $A^T p_{k+1} - K_k^T \mathrm{rhs}_k$。
2. **前向仿真与盒投影（`mpc_forward` + `mpc_project`）**：从 $x_0$ 出发逐拍计算：
   - 无约束原始控制量：$u_k = -(K_k x_k + ff_k)$；
   - 动力学推演：$x_{k+1} = A x_k + B u_k$；
   - 超松弛与盒投影（开启状态约束时松弛因子 $\alpha = 1.5$，仅输入约束时 $\alpha = 1.0$）：
     ```text
     v_hat  = v + 0.5 * (v - z_old)        （启用状态约束时）
     z_new  = clamp(v_hat + y_old, min, max)
     y_new  = (v_hat + y_old) - z_new
     ```
   - 同步统计所有分量上的 $L_\infty$ 原始残差 $\max |v - z_{\mathrm{new}}|$ 与对偶残差 $\max \rho |z_{\mathrm{new}} - z_{\mathrm{old}}|$。
3. **收敛判据**：当原始残差与对偶残差均 $\le \text{tolerance}$ 时置 `converged = true` 并提前退出循环。

### 2.4 可行性修复与三级回退（`mpc_certify_prediction`）

ADMM 受限于固定最大迭代次数（例如 8~20 次），迭代结束时其投影控制序列在前向单精度积分下仍可能轻微触碰状态边界。为此引入严格认证闭环：

1. **首选 — ADMM 计划（`MPC_PLAN_ADMM`）**：用 `projected_u` 从 $x_0$ 逐拍做真实前向推演；若某拍预测状态 $x_{k+1}$ 越出状态盒，立即调用 `mpc_repair_input`：
   - 将输入盒约束 $u_{\min} \le u \le u_{\max}$ 与单步状态盒约束 $x_{\min} - A x_k \le B u \le x_{\max} - A x_k$ 写成输入空间中的半平面族 $n_i^T u \le b_i$；
   - 针对 $n_u \in \{1, 2\}$ 解析求取距原输入欧氏距离最近的可行多胞体边界点（首轮带 $8\,\mathrm{FLT\_EPSILON}$ 内缩安全裕度防舍入越界，无解再放开至精确边界）。
   - 若修复偏移超过 `tolerance`，将 `converged` 置 `false`（但计划本身合法可行）。
2. **一级回退 — 上拍计划左移（`MPC_PLAN_SHIFTED`）**：若 ADMM 计划某步无法单步修复且存在上拍有效计划，则将 `previous_plan[1..N-1, N-1]` 左移一拍并配合单步几何修复。
3. **二级回退 — 稳态 LQR 反馈（`MPC_PLAN_FEEDBACK`）**：若平移计划仍不可行，则以稳态增益 $K_\infty$ 围绕原点（若状态盒不含原点则围绕盒中点）做饱和状态反馈并配合单步几何修复。
4. **凸混合逼近（`mpc_approach_admm_plan`）**：只要触发了一级或二级回退，就沿“安全回退计划 → ADMM 计划”的线段解析求最大不越界比例 `fraction`（并做至多 3 次折半复验），在绝对满足所有约束的前提下尽量拉近最优解。
5. **输出与热启动移位**：认证通过后将第 0 步控制量写入 `mpc->out[]`，将整条预测轨迹写入 `mpc->prediction[]`；若开启 `warm_start`，将 $(z_u, y_u, z_x, y_x)$ 左移一拍供下周期使用。若三级策略均失败，则 `ALG_MPC_Calculate` 返回 `false` 并将 `out[]` 钳位至距 0 最近的合法输入。

---

## 3. 编译期维度上限与配置参数说明

### 3.1 编译期上限宏（可在编译选项中用 `-D` 覆盖）

| 宏名 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `ALG_MPC_MAX_STATE_DIM` | `6` | 最大状态维数 $n_x$（缩小可显著降低 `ALG_MPC_t` 内存占用） |
| `ALG_MPC_MAX_CTRL_DIM` | `2` | 最大控制维数 $n_u$（**内部闭式求逆与几何修复仅支持 1 或 2，请勿改大于 2**） |
| `ALG_MPC_MAX_HORIZON` | `25` | 最大预测步数 $N$ |
| `ALG_MPC_MAX_ITERATIONS` | `32U` | 单周期 ADMM 迭代次数硬上限 |

### 3.2 初始化配置结构体 (`ALG_MPC_Config_t`)

| 字段 | 含义 | 约束与要求 |
| :--- | :--- | :--- |
| `state_dim` | 实际状态维数 $n_x$ | `1 <= state_dim <= ALG_MPC_MAX_STATE_DIM` |
| `control_dim` | 实际输入维数 $n_u$ | `1 <= control_dim <= ALG_MPC_MAX_CTRL_DIM`（仅 `1` 或 `2`） |
| `horizon` | 预测步数 $N$ | `1 <= horizon <= ALG_MPC_MAX_HORIZON` |
| `a` | 离散状态转移矩阵 $A$ | 行优先 `[nx * nx]`，元素全部有限 |
| `b` | 离散输入矩阵 $B$ | 行优先 `[nx * nu]`，元素全部有限 |
| `q` | 状态跟踪权重矩阵 $Q$ | 行优先 `[nx * nx]`，**必须对称半正定** |
| `r` | 输入代价权重矩阵 $R$ | 行优先 `[nu * nu]`，**必须对称正定** |
| `terminal_weight` | 终端状态权重矩阵 $P_N$ | 行优先 `[nx * nx]`，**必须对称半正定**（常用 $Q$ 的倍数或离线 DARE 解） |
| `u_min` / `u_max` | 输入盒约束下/上限 | 长度 `nu`，有限且 `u_min[i] <= u_max[i]` |
| `rho` | ADMM 惩罚系数 $\rho$ | 有限且 `> 0.0f` |
| `max_iterations` | 单周期 ADMM 最大迭代次数 | `1 <= max_iterations <= ALG_MPC_MAX_ITERATIONS` |
| `tolerance` | 原始/对偶残差收敛容差 | 有限且 `> 0.0f`（例如 `1e-3f ~ 1e-4f`） |
| `warm_start` | 是否开启热启动 | `true`（推荐） / `false` |

---

## 4. API 与完整 C 使用示例

### 4.1 接口一览

- `bool ALG_MPC_Init(ALG_MPC_t *mpc, const ALG_MPC_Config_t *cfg)`
  校验参数与权重矩阵正定性，并离线构建两套 Riccati 缓存。默认关闭状态约束（`state_mask = 0`）。
- `bool ALG_MPC_SetInputBounds(ALG_MPC_t *mpc, const float *u_min, const float *u_max)`
  在线修改输入上下限（会自动重置热启动）。
- `bool ALG_MPC_SetStateBounds(ALG_MPC_t *mpc, const float *x_min, const float *x_max, uint32_t mask)`
  设置状态盒约束。`mask` 第 $i$ 位为 `1` 表示约束 $x_i$，传 `0U` 关闭全部状态约束。注意即使某些位为 `0`，`x_min`/`x_max` 全数组仍须满足有限且 `x_min[i] <= x_max[i]`。
- `void ALG_MPC_SetNow(ALG_MPC_t *mpc, const float *x_now)`
  写入当前测量/估计状态 $x_0$。
- `void ALG_MPC_SetRef(ALG_MPC_t *mpc, const float *x_ref)`
  写入目标参考状态 $x_{\mathrm{ref}}$。
- `void ALG_MPC_ResetWarmStart(ALG_MPC_t *mpc)`
  清空热启动缓存与上拍可行计划，并将 `out[]` 钳位至靠近 0 的安全输入（停机/切模式时必调）。
- `bool ALG_MPC_Calculate(ALG_MPC_t *mpc)`
  执行一拍 ADMM 求解与可行性认证。返回 `true` 时读取 `mpc->out[0..nu-1]` 下发执行器；返回 `false` 时 `mpc->out[]` 已安全归位。
- `bool ALG_MPC_GetPredictedState(const ALG_MPC_t *mpc, int step, float *state_out)`
  读取最近一次成功求解的第 `step` 步预测状态（`step` 取 `1..horizon`），常用于调试、轨迹监测或前馈配合。

### 4.2 双积分位置-速度伺服控制示例（100 Hz，含速度状态约束）

以 1 维平动/旋转伺服为例，状态 $x = [p, v]^T$，输入 $u = a$（加速度/力矩折算），采样周期 $T_s = 0.01\,\text{s}$：

$$
A = \begin{bmatrix} 1 & T_s \\ 0 & 1 \end{bmatrix}, \quad
B = \begin{bmatrix} \frac{1}{2} T_s^2 \\ T_s \end{bmatrix}
$$

```c
#include "alg_mpc.h"

/* 务必定义为 static / 全局变量，切勿放在任务栈上（默认配置约 7.0 KB） */
static ALG_MPC_t axis_mpc;

bool Axis_MPC_Init(void)
{
    const float dt = 0.01f; /* 100 Hz 控制周期 */

    const float A[2 * 2] = {
        1.0f, dt,
        0.0f, 1.0f,
    };
    const float B[2 * 1] = {
        0.5f * dt * dt,
        dt,
    };
    const float Q[2 * 2] = {
        200.0f, 0.0f,
        0.0f,   10.0f,
    };
    const float R[1 * 1] = {
        0.5f,
    };
    const float P_N[2 * 2] = {
        400.0f, 0.0f,
        0.0f,   20.0f,
    };

    const float u_min[1] = {-20.0f}; /* 加速度下限 (m/s^2) */
    const float u_max[1] = { 20.0f}; /* 加速度上限 (m/s^2) */

    ALG_MPC_Config_t cfg = {
        .state_dim       = 2,
        .control_dim     = 1,
        .horizon         = 12,
        .a               = A,
        .b               = B,
        .q               = Q,
        .r               = R,
        .terminal_weight = P_N,
        .u_min           = u_min,
        .u_max           = u_max,
        .rho             = 2.0f,
        .max_iterations  = 16U,
        .tolerance       = 1e-3f,
        .warm_start      = true,
    };

    if (!ALG_MPC_Init(&axis_mpc, &cfg))
    {
        return false;
    }

    /* 可选：仅对状态分量 x[1]（速度）施加盒约束 [-3.0, +3.0] m/s，mask = bit1 (0x02) */
    const float x_min[2] = {-100.0f, -3.0f};
    const float x_max[2] = { 100.0f,  3.0f};
    return ALG_MPC_SetStateBounds(&axis_mpc, x_min, x_max, (1U << 1));
}

float Axis_MPC_Step_10ms(float pos_ref, float pos_now, float vel_now, bool enabled)
{
    if (!enabled)
    {
        ALG_MPC_ResetWarmStart(&axis_mpc);
        return 0.0f;
    }

    const float x_now[2] = {pos_now, vel_now};
    const float x_ref[2] = {pos_ref, 0.0f};

    ALG_MPC_SetNow(&axis_mpc, x_now);
    ALG_MPC_SetRef(&axis_mpc, x_ref);

    if (!ALG_MPC_Calculate(&axis_mpc))
    {
        /* 求解失败（如状态深度越界且物理上不可行）：out[0] 已自动钳位到安全值 */
        return axis_mpc.out[0];
    }

    /* 如需监控第 1 步预测状态，可调用 GetPredictedState */
    float x_pred1[2];
    (void)ALG_MPC_GetPredictedState(&axis_mpc, 1, x_pred1);

    return axis_mpc.out[0];
}
```

---

## 5. STM32F407 上的 RAM、算力与调参注意事项

### 5.1 RAM 与栈空间占用

- **实例体积（BSS/静态区）**：在默认宏（`MAX_STATE_DIM=6, MAX_CTRL_DIM=2, MAX_HORIZON=25`）下，`sizeof(ALG_MPC_t)` 约为 **7.0 KB**（其中双套 `RiccatiCache` 约 3.9 KB，ADMM 投影/对偶/预测数组约 2.6 KB）。
  - **严禁**将 `ALG_MPC_t` 定义为函数局部变量，否则会直接冲爆 FreeRTOS 任务栈（通常仅 512 B ~ 2 KB）。
  - 若工程实际只需 `nx <= 4, N <= 15`，可在编译选项中定义 `-DALG_MPC_MAX_STATE_DIM=4 -DALG_MPC_MAX_HORIZON=15`，实例体积可缩减至约 **2.8 KB**。
- **栈峰值占用**：
  - `ALG_MPC_Init()` 内部在双精度下做 DARE 递推，栈峰值约 **1.3 KB**（初始化任务栈建议预留 ≥ 2 KB）；
  - `ALG_MPC_Calculate()` 全程使用单精度 `float`（STM32F407 硬件 FPU 加速），栈峰值约 **0.5 KB**。

### 5.2 STM32F407 (168 MHz, Cortex-M4F) 算力评估

- **在线计算量**：单次 ADMM 迭代（1 次 `mpc_backward` + 1 次 `mpc_forward`）的浮点乘加次数约与 $N \cdot (2 n_x^2 + 3 n_x n_u + n_u^2)$ 成正比：
  - 小维度推荐配置（$n_x = 2\sim 4,\; n_u = 1\sim 2,\; N = 10\sim 15,\; \text{iter} \le 12$）：在 `-O2` + 硬件单精度 FPU 下，单拍耗时通常在 **数十至百余微秒** 量级，适合 **50 Hz ~ 500 Hz** 外环控制。
  - 最大维度满载（$n_x = 6,\; n_u = 2,\; N = 25,\; \text{iter} = 32$）：单拍可达 **1 ms 以上**，不建议放进 1 kHz 高频中断中直接运行。
- **初始化耗时**：`ALG_MPC_Init` 中的 DARE 迭代使用 `double`（Cortex-M4F 无双精度硬件 FPU，走软件模拟），若系统接近临界稳定，初始化可能需要数毫秒至数十毫秒，请放在系统启动/初始化阶段，切勿在实时控制环内反复调用 `ALG_MPC_Init`。

### 5.3 调参经验与常见坑点

1. **权重矩阵量纲与比例**：
   - 先用 Bryson 准则粗设对角权重：$Q_{ii} \approx 1 / e_{i,\max}^2$，$R_{jj} \approx 1 / u_{j,\max}^2$，保证 $Q, R$ 数量级相对均衡，避免条件数过大导致 ADMM 收敛缓慢。
   - 终端权重 `terminal_weight` 建议取 $2Q \sim 10Q$ 或直接填入离线 MATLAB/Python 算出的 DARE 稳态解 $P_\infty$（此时缓存 `steady_prefix` 会直接等于 `horizon`，在线计算更快且闭环稳定性最好）。
2. **ADMM 惩罚系数 `rho` 的选择**：
   - `rho` 决定了原始残差与对偶残差的收敛平衡：太小则约束拉回慢、易触发可行性修复；太大则目标跟踪步子变小、需要更多迭代。
   - 经验起点：取 `rho` 与 $R$（若启用状态约束，同时兼顾 $Q$）的几何平均或特征值同量级（例如 $R \approx 1$ 时先试 `rho = 1.0f ~ 5.0f`），通过观察 `mpc->iterations` 和 `mpc->converged` 微调，目标是在典型工况下让 `iterations` 稳定小于 `max_iterations`。
3. **慎用过紧的状态盒约束**：
   - 当传感器噪声或外部冲击使当前测量状态 $x_0$ 已经落在 $[x_{\min}, x_{\max}]$ 外部且单步最大控制量 $B u_{\max}$ 也无法在一拍内拉回盒内时，硬状态约束在物理上即**不可行**，此时 `ALG_MPC_Calculate` 会返回 `false`。
   - 工程上建议：只对真正需要限幅的状态（如速度、倾角）置位 `mask`，并为状态上下限预留传感器噪声裕度；若发生外部强扰动导致返回 `false`，上层应有合理的降级/保护逻辑。
4. **控制周期一致性**：
   - 矩阵 $(A, B)$ 必须按实际任务调度周期 $T_s$ 精确离散化（推荐零阶保持 ZOH）；若实际调用周期与 $T_s$ 偏差较大，预测轨迹会失真，进而引发超调或频繁触发可行性修复。
5. **切换模式/使能恢复记得调用 `ALG_MPC_ResetWarmStart`**：
   - 电机断电、急停或目标发生大幅跳变时，上一拍遗留的对偶变量与 `previous_plan` 已不再有效，复位热启动可避免首拍出现多余拉扯或无谓回退。
