# Module 层（功能模块层）

`modules/` 层基于底层 `bsp/` 外设封装（`namespace bsp`）与独立 `algorithm/` 算法层（`namespace alg`）构建，全部采用 **C++20** 实现并统一归属 **`namespace mod`**，零动态内存分配（支持成员对象 `init()` 或静态池 `registerInstance()`），将电机、传感器、通信协议与系统服务抽象为硬件无关的模块供 `application/` 层调用。

## 核心架构特性

1. **统一命名空间与类型安全**：所有模块类与配置结构体位于 `namespace mod`，配合 `enum class`、`std::array` 与 `constexpr` 常量消除裸宏与 `void*` 强转。
2. **电机多态继承体系（`mod::MotorBase`）**：`modules/motor/motor_def.hpp` 定义抽象基类 `mod::MotorBase`（统一提供 `enable()`、`stop()`、`setRef(float)`、`isOnline()`、`isEnabled()` 接口），`DjiMotor`、`PowerMotor`、`DmMotor`、`HtMotor`、`LkMotor` 均继承自 `mod::MotorBase`，并由 `mod::MotorTask::control()` 统一周期调度。
3. **编译期类型安全消息中心（`mod::Topic<T, Tag>`）**：`modules/message_center/message_center.hpp` 提供零堆分配的头文件模板话题，取代早期基于字符串与链表的 C 消息中心。
4. **独立模块解耦**：原 `modules/algorithm/` 已独立至根目录 [algorithm/](../algorithm/)；板载 IMU 统一由 [modules/imu/](imu/) 提供（默认启用 `alg::VqfFilter` 姿态解算与 `alg::Pid` 恒温控制）。

## 模块索引

| 类别 | 目录 / 文件 | 核心类（`namespace mod`） | 说明 |
|---|---|---|---|
| **电机与功率** | `motor/` | `MotorBase`、`MotorTask`、`DjiMotor`、`PowerMotor`、`DmMotor`、`HtMotor`、`LkMotor`、`ServoMotor`、`StepMotor` | DJI（M3508/M2006/GM6020）、底盘二次功率限制、DM 达妙、HT 海泰、LK 瓴控、总线/PWM 舵机、ZDT 步进电机（均已接入 `alg::Pid`） |
| **惯导与传感器** | `imu/`、`ist8310/`、`TFminiPlus/`、`encoder/` | `Ins`、`Bmi088`、`Ist8310`、`TfMiniPlus` | BMI088 驱动 + VQF/EKF 姿态解算 + 恒温控制、IST8310 磁力计、TFmini Plus 激光测距、编码器（规划中） |
| **通信与交互** | `remote/`、`referee/`、`master_machine/`、`can_comm/`、`unicomm/`、`standard_cmd/`、`bluetooth/` | `RemoteControl`、`Referee`、`RefereeUi`、`RefereeUiTask`、`RefereeVt`、`RefereeVtTask`、`RefereeCustom`、`MasterProcess`、`SeaskyProtocol`、`CanComm`、`UniComm`、`StdCmd` | DT7/DR16 & FlySky SBUS 遥控器、裁判系统常规/图传双链路与 UI、视觉上位机、CAN 多机通信、硬件无关通用帧协议、标准命令容器、蓝牙 |
| **系统与调试服务** | `message_center/`、`daemon/`、`super_cap/`、`alarm/`、`oled/`、`erictool/` | `Topic<T, Tag>`、`Daemon`、`SuperCap`、`Buzzer`、`Oled`、`EricTool` | 发布-订阅中心、离线守护监测、超级电容 CAN 通信、多级蜂鸣器报警、SSD1306 OLED、VOFA+ JustFloat 波形与在线调参 |
| **通用数学常量** | `general_def.hpp` | `kPi`、`kTwoPi`、`kRad2Deg`、`kDeg2Rad`、`kRpm2DegPerSec`、`kRpm2RadPerSec` | 常用物理量单位换算 `inline constexpr` 常量 |

## 开发约定

1. **按需初始化与零堆分配**：不在 `modules/` 层执行全局自动初始化，所有模块均由 `application/` 层通过对象 `init(const Config &)`、静态池 `registerInstance(const Config &)` 或单例 `instance()` 按需初始化。
2. **禁止反向依赖**：`modules/` 可依赖 `bsp/` 与 `algorithm/`，不得 `#include` `application/` 层的头文件。
3. **回调与话题解耦**：通信接收与离线事件通过回调与 `mod::Daemon` 处理；应用间数据交换优先使用 `mod::Topic<T, Tag>`，避免轮询阻塞与全局状态耦合。
