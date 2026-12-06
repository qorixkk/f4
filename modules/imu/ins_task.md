# INS（惯性导航与姿态解算模块）

`modules/imu/` 统一提供板载 BMI088 驱动（`BMI088driver.hpp` / `BMI088Middleware.hpp` / `BMI088reg.hpp`）以及基于 `alg::VqfFilter` / `alg::QuaternionEkf` 姿态解算与 `alg::Pid` 恒温控制的惯导单例 `mod::Ins`（`ins_task.hpp` / `ins_task.cpp`）。

## 核心类型与接口

- **头文件**：`#include "ins_task.hpp"`
- **命名空间**：`mod`
- **默认配置**：
  - 任务周期：`mod::Ins::kTaskPeriodMs = 1U`（1 kHz 姿态更新，500 Hz 恒温控制）
  - 默认解算算法：`mod::Ins::kDefaultAlgorithm = mod::InsAlgorithm::Vqf`（可选 `InsAlgorithm::Ekf`）
  - 默认恒温目标：`mod::Ins::kDefaultRefTemp = 40.0f`（℃）

### 主要数据结构

```cpp
enum class InsAlgorithm : uint8_t {
    Ekf = 0,
    Vqf = 1,
};

struct AttitudeData {
    float gyro[3];
    float accel[3];
    float roll;
    float pitch;
    float yaw;
    float yaw_total_angle;
};

struct ImuMountParam {
    bool dirty;
    float scale[3];
    float yaw;
    float pitch;
    float roll;
};
```

### `mod::Ins` 常用方法

```cpp
// 获取单例
static mod::Ins &mod::Ins::instance() noexcept;

// 初始化 BMI088、恒温加热 PWM/PID 与姿态解算器，返回姿态数据常引用
const mod::AttitudeData &init(mod::InsAlgorithm algorithm = kDefaultAlgorithm);

// 1 kHz RTOS 周期任务入口
void task();

// 姿态与原始 IMU 数据查询
const mod::AttitudeData &data() const noexcept;
const mod::ImuData &imuData() const noexcept;
const float *quaternion() const noexcept;
const float *motionAccelBody() const noexcept;
const float *motionAccelEarth() const noexcept;
const float *bodyXInEarth() const noexcept;
const float *bodyYInEarth() const noexcept;
const float *bodyZInEarth() const noexcept;
bool isInitialized() const noexcept;
mod::InsAlgorithm algorithm() const noexcept;
float dt() const noexcept;
float elapsedTime() const noexcept;

// 参数与回调设置
void setRefTemp(float ref_temp) noexcept;
void setAttitudeCallback(AttitudeCallback cb) noexcept;

// 静态四元数与坐标系变换工具函数
static void quaternionUpdate(float *q, float gx, float gy, float gz, float dt) noexcept;
static void quaternionToEulerAngle(const float *q, float &yaw, float &pitch, float &roll) noexcept;
static void eulerAngleToQuaternion(float yaw, float pitch, float roll, float *q) noexcept;
static void bodyFrameToEarthFrame(const float *vec_bf, float *vec_ef, const float *q) noexcept;
static void earthFrameToBodyFrame(const float *vec_ef, float *vec_bf, const float *q) noexcept;
```

## 使用范例（C++20）

```cpp
#include "ins_task.hpp"

// 1. 初始化（默认使用 VQF，也可传入 mod::InsAlgorithm::Ekf）
const mod::AttitudeData &att = mod::Ins::instance().init(mod::InsAlgorithm::Vqf);

// 2. 在 1 kHz RTOS 任务中周期更新
void insTaskLoop() {
    mod::Ins::instance().task();
    float yaw   = att.yaw;
    float pitch = att.pitch;
    float roll  = att.roll;
    (void)yaw; (void)pitch; (void)roll;
}
```

## 硬触发流程

![硬触发流程](.assets/image-20221113212706633.png)

`times % 10` 用于将相机硬触发采集频率固定为 100 Hz，请根据视觉算法实际能达到的最大帧率进行调整。

## 算法解析

- **VQF（默认）**：基于 `algorithm/VQF_filter.hpp` 中的 `alg::VqfFilter`，零偏收敛快、动态抗加速度干扰表现优异。
- **Quaternion EKF**：基于 `algorithm/QuaternionEKF.hpp` 中的 `alg::QuaternionEkf`，算法原理参考：[四元数 EKF 姿态更新算法](https://zhuanlan.zhihu.com/p/454155643)。
