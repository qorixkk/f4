# `user_lib` — 通用数学、限幅、向量运算与工具函数库

本模块为工程中各传感器驱动（如 `BMI088`）、姿态解算（`ins_task`）及控制任务提供轻量级基础数学工具、限幅与角度折叠函数、三维向量代数运算、滑窗均值滤波以及 ARM CMSIS-DSP 矩阵/三角函数封装。

---

## 1. 模块用途与核心功能分类

1. **CMSIS-DSP 快速数学与矩阵封装**：将 `arm_sin_f32` / `arm_cos_f32` 以及 `arm_matrix_instance_f32` 加减乘转置求逆映射为简洁别名，并提供自动分配清零内存的 `MatInit()`。
2. **限幅、死区与周期归一化**：提供区间饱和限幅、绝对值对称限幅、死区清零，以及角度（`[-180°, 180°]`）/ 弧度（`[-π, π]`）的周期折叠函数，广泛用于云台/底盘云台跟随、电机编码器过零处理。
3. **三维向量代数**：提供模长计算、单位化、点乘与叉乘，常用于 IMU 加速度计重力矢量对齐、坐标系旋转等几何运算。
4. **轻量级滤波与内存工具**：提供定长滑窗均值滤波器 `AverageFilter()` 和自动清零堆内存分配 `zmalloc()`。

---

## 2. 关键宏与函数说明

### 2.1 常用宏与矩阵别名

| 名称 | 作用说明 |
| :--- | :--- |
| `user_malloc` | 启用 CMSIS-OS 时映射到 `pvPortMalloc`，否则映射到 `malloc` |
| `msin(x)` / `mcos(x)` | 调用 CMSIS-DSP `arm_sin_f32` / `arm_cos_f32`（单位：弧度） |
| `mat` | `arm_matrix_instance_f32` 类型别名 |
| `MatAdd` / `MatSubtract` / `MatMultiply` / `MatTranspose` / `MatInverse` | CMSIS-DSP 浮点矩阵基础运算别名 |
| `VAL_LIMIT(val, min, max)` | 原地将左值 `val` 限制在 `[min, max]` |
| `VAL_MIN(a, b)` / `VAL_MAX(a, b)` | 取两数较小值 / 较大值 |
| `ANGLE_LIMIT_360(val, angle)` | 将角度按 `360°` 取模并保留小数部分 |
| `ANGLE_LIMIT_360_TO_180(val)` | 将 `[0, 360]` 的角度原地转换为 `(-180, 180]` |
| `rad_format(Ang)` | 将弧度折叠到 `[-PI, PI]`（等价于 `loop_float_constrain((Ang), -PI, PI)`） |

### 2.2 核心函数一览

| 函数签名 | 核心原理 / 说明 |
| :--- | :--- |
| `void *zmalloc(size_t size)` | 调用 `malloc` 分配内存并 `memset` 清零 |
| `void MatInit(mat *m, uint8_t row, uint8_t col)` | 设置矩阵行列并用 `zmalloc` 分配 `row * col * sizeof(float)` 缓冲区 |
| `float Sqrt(float x)` | 牛顿-拉夫森迭代求平方根，收敛容差 `0.001 * x`；`x <= 0` 返回 `0` |
| `float abs_limit(float num, float Limit)` | 将 `num` 限幅到 `[-Limit, +Limit]` |
| `float sign(float value)` | `value >= 0` 返回 `1.0f`，否则返回 `-1.0f` |
| `float float_deadband(float Value, float minValue, float maxValue)` | 开区间 `(minValue, maxValue)` 内输出 `0.0f`，区间外原样返回 |
| `float float_constrain(float Value, float minValue, float maxValue)` | 单精度浮点饱和限幅到 `[minValue, maxValue]` |
| `int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue)` | 16 位有符号整数饱和限幅到 `[minValue, maxValue]` |
| `float loop_float_constrain(float Input, float minValue, float maxValue)` | 按周期 `maxValue - minValue` 循环折叠到 `[minValue, maxValue]` |
| `float theta_format(float Ang)` | 将角度（度）折叠到 `[-180.0f, 180.0f]` |
| `int float_rounding(float raw)` | 对非负浮点数做四舍五入取整（负数按向零截断） |
| `float NormOf3d(float *v)` | 返回三维向量欧几里得模长 $\sqrt{v_x^2 + v_y^2 + v_z^2}$ |
| `float *Norm3d(float *v)` | 原地归一化三维向量为单位向量并返回 `v` |
| `void Cross3d(float *v1, float *v2, float *res)` | 计算三维叉乘 $\mathbf{res} = \mathbf{v}_1 \times \mathbf{v}_2$ |
| `float Dot3d(float *v1, float *v2)` | 计算三维点乘 $\mathbf{v}_1 \cdot \mathbf{v}_2$ |
| `float AverageFilter(float new_data, float *buf, uint8_t len)` | 滑窗均值滤波：丢弃 `buf[0]`、左移窗口、追加 `new_data` 到 `buf[len-1]` 并返回均值 |

---

## 3. 工程中的典型用法示例

### 3.1 云台/底盘角度过零处理与限幅

```c
#include "user_lib.h"

// 计算云台偏航最短路径误差（避免 179° -> -179° 跨界时反转一圈）
float yaw_err = theta_format(target_yaw - current_yaw);

// 限制期望底盘功率或速度指令
float vx_cmd = float_constrain(raw_vx, -3.5f, 3.5f);
vx_cmd = float_deadband(vx_cmd, -0.05f, 0.05f); // 去除遥控器零点微抖
```

### 3.2 IMU 初始姿态向量计算（参考 `modules/imu/ins_task.c`）

```c
#include "user_lib.h"

float acc_vec[3] = {ax, ay, az};
float z_axis[3]  = {0.0f, 0.0f, 1.0f};
float rot_axis[3];

Norm3d(acc_vec);                     // 单位化重力测量向量
Cross3d(acc_vec, z_axis, rot_axis);  // 求旋转轴
float cos_theta = Dot3d(acc_vec, z_axis);
```

### 3.3 传感器滑窗均值滤波

```c
static float dist_buf[8] = {0};

float Smooth_Distance(float raw_dist)
{
    return AverageFilter(raw_dist, dist_buf, 8);
}
```

---

## 4. 注意事项与常见坑点

1. **`zmalloc()` 使用的是标准 `malloc` 而非 `pvPortMalloc`**：`user_lib.c` 中虽然定义了 `user_malloc`，但 `zmalloc()` 内部实际调用的是标准库 `malloc()` 且未检查 `NULL`。在 FreeRTOS 工程中使用时需确认链接脚本中的 C 堆（`_Min_Heap_Size`）充足，并避免在任务运行期间频繁动态分配。
2. **`float_rounding()` 非线程安全且不支持负数四舍五入**：函数内部使用 `static` 变量，多任务并发调用会产生竞态；同时对负数（如 `-1.7f`）其小数部分为 `-0.7f`，不会触发 `decimal > 0.5f`，结果是 `-1` 而非 `-2`。推荐在标准 C 环境中优先使用 `lroundf()` / `roundf()`。
3. **`Norm3d()` 未做零向量保护**：若输入 `[0, 0, 0]` 会导致除以 `0` 产生 `NaN`，调用前请确保 `NormOf3d(v) > 1e-6f`。
4. **`Cross3d(v1, v2, res)` 不支持原地写入**：`res` 不能与 `v1` 或 `v2` 指向同一数组，否则中间分量会被提前覆盖导致结果错误。
5. **`Sqrt()` 精度与 Cortex-M4 FPU 硬件开方对比**：STM32F407 带有硬件单精度 FPU（`VSQRT.F32` 指令），在开启硬件 FPU 且使用 `-ffast-math` 或 `arm_sqrt_f32()` 时，硬件开方比软件牛顿迭代 `Sqrt()` 更快且精度更高。
6. **`loop_float_constrain()` 极大输入耗时**：内部使用 `while` 循环加减周期 `len`，若传入极大异常值（如 `1e7f`）或 `NaN`，会导致长时间循环甚至卡死，调用前应确保输入数值有效。
