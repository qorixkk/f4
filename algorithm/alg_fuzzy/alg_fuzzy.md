# `alg_fuzzy` — 双输入多输出零阶 Sugeno 模糊推理器

本模块为纯 C++20 实现（头文件 `alg_fuzzy.hpp`、实现文件 `alg_fuzzy.cpp`，命名空间 `alg`），提供 `alg::FuzzySugeno` 类。无动态内存分配、无运行时内部可变状态（初始化完成后可被多任务并发只读调用），实现基于非均匀三角形隶属函数的**双输入、多输出零阶 Takagi-Sugeno 模糊推理**，典型用于模糊自适应 PID 参数在线整定（如同时输出 $\Delta K_p, \Delta K_i, \Delta K_d$）或非线性二维增益调度。

---

## 1. 核心原理与数学公式

### 1.1 非均匀三角形 Ruspini 划分（模糊化）

设输入 $x_1$ 的节点向量为严格递增序列 $p_0 < p_1 < \dots < p_{M-1}$（$M \ge 2$），输入 $x_2$ 的节点向量为 $q_0 < q_1 < \dots < q_{N-1}$（$N \ge 2$）。每个节点对应一个三角形隶属函数（端点处为半梯形饱和），且任意输入点最多只落入相邻两个模糊集合中，二者隶属度之和恒为 $1$（Ruspini 划分）。

通过 $O(\log M)$ 二分查找定位 $x_1 \in [p_i, p_{i+1}]$ 后，右端点隶属度 $r_1$ 与左端点隶属度 $1 - r_1$ 为：

$$r_1 = \begin{cases} 0, & x_1 \le p_0 \quad (i = 0) \\ \dfrac{x_1 - p_i}{p_{i+1} - p_i}, & p_i < x_1 < p_{i+1} \\ 1, & x_1 \ge p_{M-1} \quad (i = M - 2) \end{cases}$$

同理对 $x_2$ 定位区间 $[q_j, q_{j+1}]$ 并得到 $r_2 \in [0, 1]$。

### 1.2 乘积推理与加权平均解模糊

对激活的 4 条规则 $(i, j), (i, j+1), (i+1, j), (i+1, j+1)$，采用乘积 T-范数计算触发强度：

$$w_{00} = (1 - r_1)(1 - r_2), \quad w_{01} = (1 - r_1) r_2, \quad w_{10} = r_1 (1 - r_2), \quad w_{11} = r_1 r_2$$

由于 $w_{00} + w_{01} + w_{10} + w_{11} \equiv 1$，零阶 Sugeno 的加权平均解模糊对第 $k$ 个输出通道 $y_k$ 精确化简为**二维双线性插值**：

$$y_k = \frac{\sum w_{ab} R_{i+a,\, j+b,\, k}}{\sum w_{ab}} = (1 - r_2)\Bigl[(1 - r_1) R_{i,j,k} + r_1 R_{i+1,j,k}\Bigr] + r_2\Bigl[(1 - r_1) R_{i,j+1,k} + r_1 R_{i+1,j+1,k}\Bigr]$$

这种实现的工程优势：
- **计算确定且极快**：每拍仅需 2 次二分查找 + 每通道 6 次乘加，无除法（仅区间归一化 2 次除法）；
- **输出严格连续平滑**：跨节点边界 $C^0$ 连续，且单调区间内保凸、不会出现 Mamdani 面积法常见的阶梯抖动；
- **支持非均匀分档**：零点附近可以加密节点（提高稳态微调分辨率），大误差区域拉宽节点。

---

## 2. 类接口与参数表（`alg::FuzzySugeno`）

### 2.1 `alg::FuzzySugeno::Config`

| 字段 | 类型 | 含义 | 约束 |
| :--- | :--- | :--- | :--- |
| `input_1_nodes` | `const float *` | 输入 1 的隶属函数顶点数组 | 非空、全部有限、严格单调递增 |
| `input_2_nodes` | `const float *` | 输入 2 的隶属函数顶点数组 | 非空、全部有限、严格单调递增 |
| `rule_table` | `const float *` | 扁平化规则后件表 `[i1][i2][out]` | 非空、全部有限 |
| `input_1_count` | `uint16_t` | 输入 1 节点数 $M$ | $M \ge 2$ |
| `input_2_count` | `uint16_t` | 输入 2 节点数 $N$ | $N \ge 2$ |
| `output_count` | `uint16_t` | 输出通道数 $K$ | $K \ge 1$ |
| `rule_table_length` | `uint32_t` | 规则表总浮点数个数 | 必须严格等于 $M \times N \times K$ |

### 2.2 规则表内存排布说明

规则表按三维数组 `float table[M][N][K]` 的行优先顺序展开，索引公式为：

$$\text{index}(i_1, i_2, k) = (i_1 \cdot N + i_2) \cdot K + k$$

### 2.3 成员函数一览

| 成员函数 | 签名 | 说明 |
| :--- | :--- | :--- |
| 构造 | `FuzzySugeno() = default;` / `explicit FuzzySugeno(const Config &config)` | 默认构造或带配置构造 |
| 初始化 | `bool init(const Config &config)` | 校验节点递增性、表长与全部数值有效性，并绑定配置 |
| 推理计算 | `bool calculate(float input_1, float input_2, float *out) const` | 根据 `(input_1, input_2)` 计算全部 `outputCount()` 路输出写入 `out` |
| 只读查询 | `config()`, `input1Count()`, `input2Count()`, `outputCount()`, `isInitialized()` | 查询配置与初始化状态 |

---

## 3. C++20 使用示例

### 模糊自适应 PID（3×3 规则表同时输出 `dKp`, `dKd`）

```cpp
#include "alg_fuzzy.hpp"

// 静态常量节点：建议非均匀分布（小误差区更密），存放在 Flash 中
static constexpr float kENodes[3]  = { -10.0f, 0.0f, 10.0f }; // 误差 e: NB, ZO, PB
static constexpr float kEcNodes[3] = { -50.0f, 0.0f, 50.0f }; // 误差变化率 ec: NB, ZO, PB

// 规则表 [3][3][2]：每个网格点给出 { dKp, dKd }
static constexpr float kPidRules[3][3][2] = {
    // e = NB (-10)
    { {  2.0f,  0.00f }, {  1.5f,  0.01f }, {  0.8f,  0.03f } },
    // e = ZO (  0)
    { {  0.5f,  0.02f }, {  0.0f,  0.00f }, {  0.5f,  0.02f } },
    // e = PB (+10)
    { {  0.8f,  0.03f }, {  1.5f,  0.01f }, {  2.0f,  0.00f } },
};

static alg::FuzzySugeno fuzzy_tuner;

bool fuzzyPidTunerInit()
{
    alg::FuzzySugeno::Config cfg{};
    cfg.input_1_nodes     = kENodes;
    cfg.input_2_nodes     = kEcNodes;
    cfg.rule_table        = &kPidRules[0][0][0];
    cfg.input_1_count     = 3U;
    cfg.input_2_count     = 3U;
    cfg.output_count      = 2U;
    cfg.rule_table_length = 3U * 3U * 2U;
    return fuzzy_tuner.init(cfg);
}

void fuzzyPidTunerUpdate(float err, float err_rate, float &kp_out, float &kd_out)
{
    float delta[2] = { 0.0f, 0.0f };
    if (fuzzy_tuner.calculate(err, err_rate, delta))
    {
        kp_out = 4.0f + delta[0];
        kd_out = 0.05f + delta[1];
    }
}
```

---

## 4. 工程调参步骤与常见坑点

### 推荐调参步骤

1. **先用固定参数调好基础控制器**：模糊调度只能做“锦上添花”的增益微调，先保证基准参数全工况稳定。
2. **实测输入论域范围**：采集典型阶跃与扰动下的 `e`、`ec` 分布，将首尾节点设在 90% 分位附近，内部节点按“零点附近密、外围疏”布置（常见 5 档或 7 档，如 `NB, NS, ZO, PS, PB`）。
3. **先小网格、再细化**：先从 $3 \times 3$ 或 $5 \times 5$ 规则表起步，验证方向性正确（例如大误差时适当加大 $K_p$、抑制积分；接近目标且速率大时加大 $K_d$ 阻尼），再按需扩充到 $7 \times 7$。
4. **限制输出增量幅值**：确保基准增益与规则表极值叠加后，不会出现负增益或超出系统稳定裕度。

### 常见坑点

- **局部数组悬空指针（极常见！）**：`FuzzySugeno::init()` 对 `input_1_nodes`、`input_2_nodes`、`rule_table` 只保存指针（浅拷贝）。若把这些数组定义在初始化函数的栈上，函数返回后推理将读取野内存！务必声明为 `static constexpr` / `static const` 或全局常量。
- **节点未严格递增导致 `init()` 返回 `false`**：出现重复节点（如 `{ -1, 0, 0, 1 }`）或降序排列都会被拦截。
- **规则表维度顺序写反**：展开顺序必须是 `[input_1_idx][input_2_idx][output_idx]`；若把 `input_1` 和 `input_2` 维度对调，推理结果会完全错乱。
- **把未滤波的原始差分直接作为 `ec` 输入**：高频测量噪声会让 `ec` 在正负边界剧烈跳动，导致模糊输出的增益高频抖振。建议先对 `ec` 做一阶 IIR 低通滤波再送入 `calculate()`。
