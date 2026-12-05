# Module 层（功能模块层）

`modules/` 层基于底层 `bsp/` 外设封装与独立 `algorithm/` 算法层构建，将电机、传感器、通信协议与系统服务抽象为硬件无关的模块供 `application/` 层调用。

> **架构变更说明**：
> - 原 `modules/algorithm/` 已独立抽离至工程根目录 [algorithm/](../algorithm/)。
> - 原未启用的重复目录 `modules/BMI088/` 已清理，板载 IMU 统一由 [modules/imu/](imu/) 提供（默认启用 `VQF` 姿态解算与 `alg_pid` 恒温控制）。

## 模块索引

| 类别 | 目录 | 说明 |
|---|---|---|
| **电机与功率** | `motor/` | DJI（M3508/M2006/GM6020）、DM 达妙、HT 海泰、LK 瓴控、舵机、张大头 ZDT 步进电机及底盘功率控制（均已接入 `alg_pid`） |
| **惯导与传感器** | `imu/`、`ist8310/`、`encoder/`、`TFminiPlus/` | BMI088 驱动 + VQF/EKF 姿态解算 + 恒温控制、磁力计、编码器、激光测距 |
| **通信与交互** | `remote/`、`referee/`、`master_machine/`、`can_comm/`、`unicomm/`、`standard_cmd/`、`bluetooth/` | DT7/DR16 遥控器、裁判系统 v2.0.0（含图传与 UI）、视觉上位机、CAN 板间通信、蓝牙 |
| **系统与外设服务** | `message_center/`、`daemon/`、`super_cap/`、`alarm/`、`oled/` | 应用间发布-订阅中心、离线守护线程、超级电容、蜂鸣器报警、OLED 显示 |
| **通用定义** | `general_def.h` | 常用物理量单位换算与公共宏 |

## 开发约定

1. **按需实例化**：不在 `modules/` 层执行全局自动初始化，所有模块均由 `application/` 层通过 `XXXInit()` / `XXXRegister()` 按需构造。
2. **禁止反向依赖**：`modules/` 可依赖 `bsp/` 和 `algorithm/`，不得 `#include` `application/` 层的头文件。
3. **回调解耦**：通信接收与定时事件优先通过注册函数指针（回调函数）通知上层或模块内部解码，避免轮询阻塞。
