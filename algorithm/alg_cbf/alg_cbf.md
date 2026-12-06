# `alg_cbf` — 控制障碍函数（CBF）安全滤波器

本模块为纯 C++20 实现（头文件 `alg_cbf.hpp`、实现文件 `alg_cbf.cpp`，命名空间 `alg`），无动态内存分配，用于在名义控制器（PID / LQR / 人工遥控）与底层执行器之间充当**最小侵入式安全护栏**：在尽可能保持名义控制量 $\mathbf{u}_{\text{nom}}$ 的前提下，保证系统状态前向不变地留在安全集合内。

模块包含两套独立类：
1. **标量解析 CBF（`alg::CbfScalar`）**：针对单输入一阶/二阶系统的双边状态限位 $[x_{\min}, x_{\max}]$，解析求解无迭代，微秒级耗时。
2. **多约束软松弛 CBF-QP（`alg::CbfQp`）**：支持最多 4 维控制输入、8 条线性安全约束，带二次松弛变量避免冲突无解，采用「对偶 Nesterov 加速投影梯度 + 原始投影牛顿精修」两阶段求解。

---

## 1. 核心原理与数学公式

### 1.1 标量一阶 CBF（相对阶 1）

设系统动力学为 $\dot{x} = f_0 + b_0 u$（$b_0 \ne 0$），安全集合 $\mathcal{C} = \{x \mid x_{\min} \le x \le x_{\max}\}$。定义下界与上界障碍函数：

$$h_{\min}(x) = x - x_{\min} \ge 0, \qquad h_{\max}(x) = x_{\max} - x \ge 0$$

施加线性类 $\mathcal{K}$ 条件 $\dot{h} + \alpha h \ge 0$（$\alpha > 0$）：

$$\alpha(x_{\min} - x) - f_0 \;\le\; b_0 u \;\le\; \alpha(x_{\max} - x) - f_0$$

### 1.2 标量二阶 HOCBF（相对阶 2）

设系统动力学为 $\dot{x} = v,\; \dot{v} = f_0 + b_0 u$，选取两个正极点 $\alpha_1, \alpha_2 > 0$ 构造高阶控制障碍函数（HOCBF / ECBF）：

$$\ddot{h} + (\alpha_1 + \alpha_2)\dot{h} + (\alpha_1 \alpha_2) h \ge 0$$

展开后与一阶形式完全统一（令 $k_d = \alpha_1 + \alpha_2,\; k_p = \alpha_1 \alpha_2$）：

$$k_p(x_{\min} - x) - k_d v - f_0 \;\le\; b_0 u \;\le\; k_p(x_{\max} - x) - k_d v - f_0$$

两边除以 $b_0$（当 $b_0 < 0$ 时上下界自动互换）得到安全区间 $[u_{\text{safe,min}}, u_{\text{safe,max}}]$，再与执行器限幅 $[u_{\min}, u_{\max}]$ 求交集 $[u_L, u_U]$：

- 若 $u_L \le u_U$：最优安全控制为解析欧氏投影 $u^* = \operatorname{clip}(u_{\text{nom}}, u_L, u_U)$；
- 若 $u_L > u_U$（交集为空，例如初速度过大超出刹车能力）：返回 `false` 并沿安全方向输出极限控制量（$u_{\min}$ 或 $u_{\max}$）。

---

### 1.3 多约束软松弛 CBF-QP

对于多输入仿射非线性系统 $\dot{\mathbf{x}} = \mathbf{f}(\mathbf{x}) + \mathbf{g}(\mathbf{x})\mathbf{u}$，每条 CBF 约束 $\dot{h}_i + \alpha(h_i) = L_f h_i + L_g h_i \mathbf{u} + \alpha(h_i) \ge 0$ 都可写成线性不等式 $\mathbf{a}_i^T \mathbf{u} \ge b_i$（其中 $\mathbf{a}_i = (L_g h_i)^T,\; b_i = -L_f h_i - \alpha(h_i)$）。

为防止多条约束与执行器盒约束冲突导致 QP 不可行，引入非负松弛变量 $\boldsymbol{\delta} \ge \mathbf{0}$ 与惩罚权重 $w > 0$：

$$\min_{\mathbf{u} \in [\mathbf{u}_{\min}, \mathbf{u}_{\max}],\; \boldsymbol{\delta} \ge \mathbf{0}} \; \frac{1}{2}\|\mathbf{u} - \mathbf{u}_{\text{nom}}\|_2^2 + \frac{w}{2}\|\boldsymbol{\delta}\|_2^2 \qquad \text{s.t.} \quad \mathbf{a}_i^T \mathbf{u} + \delta_i \ge b_i$$

**两阶段求解策略：**
1. **对偶加速投影梯度（FISTA）**：由 KKT 条件 $\mathbf{u}(\boldsymbol{\lambda}) = \operatorname{clip}(\mathbf{u}_{\text{nom}} + \sum_i \lambda_i \mathbf{a}_i, \mathbf{u}_{\min}, \mathbf{u}_{\max})$，对偶梯度为 $r_i = b_i - \mathbf{a}_i^T \mathbf{u}(\boldsymbol{\lambda}) - \lambda_i / w$。以 Gershgorin 行和估计 Lipschitz 常数 $L$，步长 $1/L$，动量 $\beta_k = k/(k+3)$ 迭代。
2. **原始投影牛顿精修（Active-Set Newton）**：若阶段 1 未收敛，直接最小化等价罚函数 $\Phi(\mathbf{u}) = w^{-1}\|\mathbf{u} - \mathbf{u}_{\text{nom}}\|_2^2 + \sum_i \max(0, b_i - \mathbf{a}_i^T\mathbf{u})^2$，对自由变量构造广义 Hessian $\mathbf{H} = w^{-1}\mathbf{I} + \sum_{v_k > 0} \mathbf{a}_k \mathbf{a}_k^T$ 并用 Cholesky 分解 + 折半线搜索快速收敛。

---

## 2. 类接口、枚举与参数表

### 2.1 `alg::CbfScalar`

嵌套枚举 `CbfScalar::Mode : uint8_t`：
- `Mode::Uninitialized`：未初始化状态
- `Mode::FirstOrder`：一阶系统 $\dot{x} = f_0 + b_0 u$
- `Mode::SecondOrder`：二阶系统 $\dot{x} = v,\; \dot{v} = f_0 + b_0 u$

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 一阶初始化 | `bool initFirstOrder(float x_min, float x_max, float alpha, float b0, float u_min, float u_max)` | 要求 $x_{\min} < x_{\max},\; \alpha > 0,\; b_0 \ne 0,\; u_{\min} \le u_{\max}$ |
| 二阶初始化 | `bool initSecondOrder(float x_min, float x_max, float alpha1, float alpha2, float b0, float u_min, float u_max)` | 要求 $\alpha_1 > 0,\; \alpha_2 > 0$ |
| 动态改界 | `bool setStateBounds(float x_min, float x_max)` / `bool setInputBounds(float u_min, float u_max)` | 运行时动态更新状态/执行器安全边界 |
| 一阶滤波 | `bool filterFirstOrder(float u_nom, float x, float drift_f0 = 0.0f)` | 安全区间与执行器限幅交集非空返回 `true` |
| 二阶滤波 | `bool filterSecondOrder(float u_nom, float x, float v, float drift_f0 = 0.0f)` | 可行且求解成功返回 `true`，否则输出尽力保护值 |
| 只读查询 | `mode()`, `xMin()`, `xMax()`, `uMin()`, `uMax()`, `rate()`, `stiffness()`, `inputGain()`, `out()`, `isActive()` | 查询参数、安全控制输出及约束介入标志 |

### 2.2 `alg::CbfQp`

静态常量：
- `CbfQp::kMaxCtrlDim = 4`（最大控制维度）
- `CbfQp::kMaxConstraints = 8`（最大线性约束条数）
- `CbfQp::kMaxIterations = 64U`（允许配置的最大迭代次数上限）

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 / 初始化 | `CbfQp(int control_dim, int max_constraints, const float *u_min, const float *u_max, float slack_weight, uint32_t max_iterations, float tolerance)` / `bool init(...)` | `control_dim` `1~4`，`max_constraints` `1~8`，`slack_weight > 0`（常用 `100~10000`），`max_iterations` `1~64`，`tolerance > 0` |
| 清空约束 | `void clearConstraints()` | 清空本周期已添加的所有线性安全约束 |
| 追加约束 | `bool addConstraint(const float *a, float b)` | 追加一条线性约束 $\mathbf{a}^T \mathbf{u} + \delta \ge b$ |
| 求解 | `bool solve(const float *u_nom)` | 求解当前约束集下的最优安全控制量，异常时 `out()` 安全回零 |
| 只读查询 | `controlDim()`, `maxConstraints()`, `constraintCount()`, `isInitialized()`, `isActive()`, `isConverged()` | 查询维度、约束数、约束介入与收敛状态 |
| 输出查询 | `const float *out() const` / `float out(int idx) const` / `const std::array<float, kMaxCtrlDim> &outArray() const` | 读取求解得到的安全控制输出 |

---

## 3. C++20 使用示例

### 3.1 示例 A：云台 Pitch 轴二阶 HOCBF 软限位保护

假设云台转动惯量 $J = 0.02\text{ kg}\cdot\text{m}^2$（故 $b_0 = 1/J = 50$），允许俯仰角 $[-0.45, +0.45]\text{ rad}$，最大力矩 $\pm 2.5\text{ N}\cdot\text{m}$：

```cpp
#include "alg_cbf.hpp"

static alg::CbfScalar pitch_cbf;

bool gimbalPitchCbfInit()
{
    // alpha1 = 12, alpha2 = 12 => 临界阻尼式靠近软限位，无反弹
    return pitch_cbf.initSecondOrder(-0.45f, 0.45f, // 角度安全范围 (rad)
                                     12.0f, 12.0f,  // alpha1, alpha2
                                     50.0f,         // b0 = 1 / J
                                     -2.5f, 2.5f);  // 力矩限幅 (N·m)
}

float gimbalPitchCbfStep(float torque_nom, float pitch_rad, float pitch_vel, float gravity_acc)
{
    // gravity_acc 为已知重力角加速度漂移项 f0
    (void)pitch_cbf.filterSecondOrder(torque_nom, pitch_rad, pitch_vel, gravity_acc);
    return pitch_cbf.out();
}
```

### 3.2 示例 B：二维平面底盘多障碍物软松弛 CBF-QP（2 维速度输入）

设底盘质点模型 $\dot{p}_x = v_x,\; \dot{p}_y = v_y$，安全障碍为与障碍物 $(o_x, o_y)$ 距离不小于 $R$：$h = (p_x - o_x)^2 + (p_y - o_y)^2 - R^2 \ge 0$，则 $\dot{h} + \alpha h \ge 0 \iff 2(p_x - o_x) v_x + 2(p_y - o_y) v_y \ge -\alpha h$：

```cpp
#include "alg_cbf.hpp"

static alg::CbfQp chassis_qp;

bool chassisCbfInit()
{
    constexpr float kUMin[2] = { -3.0f, -3.0f }; // vx, vy 下限 (m/s)
    constexpr float kUMax[2] = {  3.0f,  3.0f }; // vx, vy 上限 (m/s)
    return chassis_qp.init(2, 4, kUMin, kUMax,
                           1000.0f, // slack_weight
                           32U,     // max_iterations
                           1e-4f);  // tolerance
}

void chassisCbfStep(const float v_nom[2], float px, float py,
                    float ox, float oy, float safe_radius, float v_safe[2])
{
    constexpr float kAlpha = 3.0f;
    const float dx = px - ox;
    const float dy = py - oy;
    const float h  = dx * dx + dy * dy - safe_radius * safe_radius;

    // 每周期先清空旧约束，再按当前位姿重新构建线性 CBF 约束
    chassis_qp.clearConstraints();

    const float a[2] = { 2.0f * dx, 2.0f * dy };
    const float b    = -kAlpha * h;
    chassis_qp.addConstraint(a, b);

    if (chassis_qp.solve(v_nom))
    {
        v_safe[0] = chassis_qp.out(0);
        v_safe[1] = chassis_qp.out(1);
    }
    else
    {
        v_safe[0] = 0.0f;
        v_safe[1] = 0.0f;
    }
}
```

---

## 4. 工程调参步骤与常见坑点

### 推荐调参步骤

1. **先准确辨识 $b_0$（或 $L_g h$）与漂移项 $f_0$**：$b_0$ 估计偏大会导致 CBF 高估刹车能力而冲过边界；工程上宁可略微低估 $|b_0|$（留出 10%～20% 安全裕量）。
2. **标量二阶极点 $\alpha_1, \alpha_2$ 整定**：
   - 推荐先设 $\alpha_1 = \alpha_2 = \omega_b$（二重实极点，对应临界阻尼，靠近边界时平滑减速无振荡）；
   - $\omega_b$ 越小越保守（离边界很远就开始减速）；$\omega_b$ 越大越激进，但过大时容易触发执行器饱和导致 `filterSecondOrder` 返回 `false`。
3. **QP 的 `slack_weight` 整定**：
   - 先从 `100.0f ~ 1000.0f` 试起；
   - 权重过小（如 `< 10`）会导致约束被明显“压软”而轻微越界；权重过大（如 `> 1e6`）会让单精度浮点条件数变差、对偶步长变小，建议结合 `isConverged()` 监控收敛情况。
4. **约束归一化**：添加多条不同物理量纲的 QP 约束（如距离约束与功率约束）前，先将各条约束两边除以 $\|\mathbf{a}_i\|_2$ 做单位化，可显著改善 FISTA 与牛顿法的数值条件数。

### 常见坑点

- **每周期忘记调用 `clearConstraints()`**：如果不清空，上一周期的约束会持续残留并迅速填满 `maxConstraints()`，导致后续 `addConstraint()` 失败并触发安全回零！
- **把 `a^T u <= b` 直接传入 `addConstraint`**：本模块约定约束方向为 **`a^T u + delta >= b`**（大于等于）。若推导出的不等式是 $\mathbf{a}^T \mathbf{u} \le b$，务必两边取反传 `(-a, -b)`。
- **速度信号噪声过大导致二阶 CBF 抖振**：二阶 HOCBF 直接依赖速度 $v$（乘以 $\alpha_1 + \alpha_2$），高频噪声会直接映射到输出边界；应对 $v$ 先做适当低通滤波。
- **忽略离散采样延迟**：CBF 理论基于连续时间推导；若控制周期较大或执行器有通信延迟，应适当收紧 $x_{\min}/x_{\max}$ 留出物理缓冲余量。
