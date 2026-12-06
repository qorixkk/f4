# `user_lib` — 通用数学、限幅、向量运算与工具函数库

本模块为纯 C++20 实现（头文件 `user_lib.hpp`、实现文件 `user_lib.cpp`，命名空间 `alg`），依赖 `alg_common.hpp` 与 ARM CMSIS-DSP，为工程中各传感器驱动（如 `BMI088`）、姿态解算（`ins_task`）及控制任务提供轻量级基础数学工具、限幅与角度折叠函数、三维向量代数运算、滑窗均值滤波以及 CMSIS-DSP 矩阵/三角函数封装。

---

## 1. 模块用途与核心功能分类

1. **CMSIS-DSP 快速数学与矩阵封装**：类型别名 `alg::Mat = arm_matrix_instance_f32`，提供内联函数 `alg::sin` / `alg::cos`、`alg::matAdd` / `matSubtract` / `matMultiply` / `matTranspose` / `matInverse` 及重载 `alg::matInit`。
2. **限幅、死区与周期归一化**：提供模板原地限幅 `limit<T>`、区间饱和限幅、绝对值对称限幅、死区清零，以及角度（`[-180°, 180°]`）/ 弧度（`[-π, π]`）的周期折叠函数，广泛用于云台/底盘跟随、电机编码器过零处理。
3. **三维向量代数**：提供模长计算、单位化、点乘与叉乘，常用于 IMU 加速度计重力矢量对齐、坐标系旋转等几何运算。
4. **轻量级滤波与内存工具**：提供定长滑窗均值滤波器 `averageFilter()`、RTOS 适配内存分配 `userMalloc()` 和清零分配 `zmalloc()`。

---

## 2. 接口一览（`namespace alg`）

### 2.1 CMSIS-DSP 快速三角函数、矩阵与内存工具

| 签名 | 作用说明 |
| :--- | :--- |
| `using Mat = arm_matrix_instance_f32;` | CMSIS-DSP 单精度浮点矩阵类型别名 |
| `float sin(float x)` / `float cos(float x)` | 调用 `arm_sin_f32` / `arm_cos_f32`（输入单位：弧度） |
| `arm_status matAdd/matSubtract/matMultiply(const Mat *a, const Mat *b, Mat *dst)` | 矩阵加、减、乘法 |
| `arm_status matTranspose/matInverse(const Mat *src, Mat *dst)` | 矩阵转置与求逆 |
| `void matInit(Mat *m, uint16_t rows, uint16_t cols, float *data)` | 使用外部缓冲区初始化矩阵句柄 |
| `void matInit(Mat *m, uint8_t row, uint8_t col)` | 设置矩阵行列并用 `zmalloc` 动态分配清零后的浮点缓冲区 |
| `void *userMalloc(size_t size)` | 启用 FreeRTOS/CMSIS-OS 时调用 `pvPortMalloc`，否则调用 `std::malloc` |
| `void *zmalloc(size_t size)` | 分配并清零指定字节数的堆内存 |

### 2.2 限幅、死区、角度归一化与基础数学

| 签名 | 说明 |
| :--- | :--- |
| `template <typename T> void limit(T &val, T min_val, T max_val)` | 原地将 `val` 限制在 `[min_val, max_val]` |
| `template <typename T> T valMin(T a, T b)` / `T valMax(T a, T b)` | 返回两数较小值 / 较大值 |
| `float angleLimit360(float angle)` | 将角度（度）按 `360°` 取模并保留小数部分 |
| `void angleLimit360To180(float &val)` | 将 `[0, 360]` 的角度原地转换为 `(-180, 180]` |
| `float sqrt(float x)` | 快速牛顿迭代开方（相对误差约 0.1%，`x <= 0` 返回 `0`） |
| `float absLimit(float num, float limit_val)` | 对称绝对值限幅到 `[-limit_val, +limit_val]` |
| `float sign(float value)` | `value >= 0` 返回 `1.0f`，`value < 0` 返回 `-1.0f` |
| `float floatDeadband(float value, float min_value, float max_value)` | 开区间 `(min_value, max_value)` 内输出 `0.0f`，否则原样返回 |
| `int16_t int16Deadband(int16_t value, int16_t min_value, int16_t max_value)` | 16 位有符号整数死区处理 |
| `float floatConstrain(float value, float min_value, float max_value)` | 单精度浮点饱和限幅到 `[min_value, max_value]` |
| `int16_t int16Constrain(int16_t value, int16_t min_value, int16_t max_value)` | 16 位有符号整数饱和限幅到 `[min_value, max_value]` |
| `float loopFloatConstrain(float input, float min_value, float max_value)` | 按周期 `max_value - min_value` 循环折叠到 `[min_value, max_value]` |
| `float thetaFormat(float ang)` | 将角度（度）折叠到 `[-180.0f, 180.0f]` |
| `float radFormat(float ang)` | 将弧度折叠到 `[-kPi, kPi]` |
| `int floatRounding(float raw)` | 对非负数四舍五入取整，负数向零截断（线程安全） |

### 2.3 三维向量代数与滑窗均值滤波

| 签名 | 说明 |
| :--- | :--- |
| `float normOf3d(const float *v)` | 返回三维向量欧几里得模长 $\sqrt{v_x^2 + v_y^2 + v_z^2}$ |
| `float *norm3d(float *v)` | 原地归一化三维向量为单位向量并返回 `v` |
| `void cross3d(const float *v1, const float *v2, float *res)` | 计算三维叉乘 $\mathbf{res} = \mathbf{v}_1 \times \mathbf{v}_2$ |
| `float dot3d(const float *v1, const float *v2)` | 计算三维点乘 $\mathbf{v}_1 \cdot \mathbf{v}_2$ |
| `float averageFilter(float new_data, float *buf, uint8_t len)` | 滑窗均值滤波：丢弃 `buf[0]`、左移窗口、追加 `new_data` 到 `buf[len-1]` 并返回均值 |

---

## 3. C++20 使用示例

### 3.1 云台/底盘角度过零处理与限幅

```cpp
#include "user_lib.hpp"

// 计算云台偏航最短路径误差（避免 179° -> -179° 跨界时反转一圈）
const float yaw_err = alg::thetaFormat(target_yaw - current_yaw);

// 限制期望底盘速度指令并去除零点死区
float vx_cmd = alg::floatConstrain(raw_vx, -3.5f, 3.5f);
vx_cmd = alg::floatDeadband(vx_cmd, -0.05f, 0.05f);
```

### 3.2 IMU 初始姿态向量计算

```cpp
#include "user_lib.hpp"

float acc_vec[3] = {ax, ay, az};
constexpr float kZAxis[3] = {0.0f, 0.0f, 1.0f};
float rot_axis[3]{};

alg::norm3d(acc_vec);                     // 单位化重力测量向量
alg::cross3d(acc_vec, kZAxis, rot_axis);  // 求旋转轴
const float cos_theta = alg::dot3d(acc_vec, kZAxis);
```

### 3.3 传感器滑窗均值滤波

```cpp
static float dist_buf[8]{};

float smoothDistance(float raw_dist)
{
    return alg::averageFilter(raw_dist, dist_buf, 8);
}
```

---

## 4. 注意事项与常见坑点

1. **`norm3d()` 未做零向量保护**：若输入 `[0, 0, 0]` 会导致除以 `0` 产生 `NaN`，调用前请确保 `alg::normOf3d(v) > 1e-6f`。
2. **`cross3d(v1, v2, res)` 不支持原地写入**：`res` 不能与 `v1` 或 `v2` 指向同一数组，否则中间分量会被提前覆盖导致结果错误。
3. **`floatRounding()` 对负数采用向零截断**：对非负数四舍五入，对负数（如 `-1.7f`）返回 `-1` 而非 `-2`；若需标准四舍五入，请使用 `<cmath>` 中的 `std::lround()`。
4. **`sqrt()` 精度与硬件 FPU 对比**：STM32F407 带有硬件单精度 FPU（`VSQRT.F32` 指令），在开启硬件 FPU 时 `std::sqrt()` 或 `arm_sqrt_f32()` 比软件牛顿迭代 `alg::sqrt()` 更快且精度更高。
5. **`loopFloatConstrain()` 极大输入耗时**：内部循环加减周期 `len`，若传入极大异常值或 `NaN`，会导致长时间循环，调用前应确保输入数值有效。
