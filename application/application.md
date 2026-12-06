# application

这是 `application` 层（命名空间 `app`，C++20 面向对象架构）的总览说明。

## 文件结构

```
application/
├── robot.h / robot.cpp        整车装配 app::Robot 与 C 桥接函数 RobotInit() / RobotTask()
├── robot_def.hpp              全局板型宏、constexpr 机械参数、控制模式 enum class、消息结构体
├── robot_task.hpp             五个 FreeRTOS 任务统一创建与调度（app::RobotTasks）
├── cmd/                       核心指令应用 app::RobotCmd
├── chassis/                   底盘应用 app::Chassis
├── gimbal/                    云台应用 app::Gimbal
└── shoot/                     发射机构应用 app::Shoot
```

## 使用说明

在 CubeMX 生成的 `Src/main.c`（C11）中包含 `robot.h`，在启动 FreeRTOS 调度器（`MX_FREERTOS_Init()` / `osKernelStart()`）之前调用 `RobotInit()` 即可完成整车初始化。`robot.h` 通过 `extern "C"` 将 C++ 入口 `app::Robot::init()` / `app::Robot::task()` 桥接给 C 代码：

```cpp
// application/robot.cpp
void Robot::init() {
    __disable_irq();
    bsp::init();
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    RobotCmd::instance().init();
    // Gimbal::instance().init();
    // Shoot::instance().init();
#endif
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    Chassis::instance().init();
#endif
    RobotTasks::init(); // 统一创建 5 个 FreeRTOS 任务
    __enable_irq();
}
```

> **注意**：在 `Robot::init()` 执行期间全局中断处于关闭状态，请勿在各应用的 `init()` 中调用依赖中断的延时（如 `HAL_Delay()`）；若必须延时，仅允许使用 `bsp::Dwt::delay()`。

### FreeRTOS 任务配置（`robot_task.hpp`）

`app::RobotTasks::init()` 会自动创建以下 5 个常驻任务（无需手动在 `freertos.c` 中重复创建），并调用 `mod::HtMotor::controlInit()`：

| 任务名 | 入口函数 | 优先级 | 栈大小 | 运行频率 | 说明 |
|---|---|---|---|---|---|
| `instask` | `app::RobotTasks::insTask` | `osPriorityAboveNormal` | 1024 | 1 kHz (`osDelay(1)`) | 阻塞读取 BMI088 并执行姿态解算，同时调用 `mod::MasterProcess::instance().visionSend()` |
| `motortask` | `app::RobotTasks::motorTask` | `osPriorityNormal` | 256 | 1 kHz (`osDelay(1)`) | 调用 `mod::MotorTask::control()` 完成全部电机闭环计算与 CAN 发送 |
| `daemontask` | `app::RobotTasks::daemonTask` | `osPriorityNormal` | 128 | 100 Hz (`osDelay(10)`) | 调用 `mod::Daemon::task()`、`bsp::UsartDevice::recoverTask()`、`mod::Buzzer::task()` |
| `robottask` | `app::RobotTasks::robotTask` | `osPriorityNormal` | 1024 | 200 Hz (`osDelay(5)`) | 调用 `app::Robot::task()` 驱动各应用主循环（平衡车等高动态场景可提升至 1 kHz） |
| `uitask` | `app::RobotTasks::uiTask` | `osPriorityNormal` | 512 | 按帧挂起 | 初始化并周期刷新裁判系统 UI（`mod::RefereeUiTask::instance().task()`） |

各任务均内置基于 `bsp::Dwt::getTimelineMs()` 的超时检测，若单次执行耗时超过周期阈值，会通过 `bsp::log::error()` 输出告警。

### 单双板与全局参数配置（`robot_def.hpp`）

在 `application/robot_def.hpp` 中通过宏切换硬件拓扑（三选一，多选会触发 `#error`）：

- `#define ONE_BOARD`：单板控制整车（应用间走 `mod::Topic<T>` 内存消息中心）
- `#define CHASSIS_BOARD`：双板方案之底盘板（通过 `mod::CanComm` 与云台板通信）
- `#define GIMBAL_BOARD`：双板方案之云台板（通过 `mod::CanComm` 与底盘板通信）

同时可选择视觉通信链路（`VISION_USE_VCP` 或 `VISION_USE_UART`）。使用双板时，两块开发板挂载在同一条 CAN 总线上，配置其他 CAN 设备时务必注意**避免 ID 冲突**与**控制总线负载**。

此外，机器人的物理标定参数均以 `inline constexpr` 定义在 `namespace app` 中（如 `kYawChassisAlignEcd`、`kPitchHorizonEcd`、`kWheelBase`、`kTrackWidth`、`kRadiusWheel`、`kReductionRatioWheel`、`kReductionRatioLoader`、`kNumPerCircle` 等），更换车体结构时必须同步修改。

## 封装总览

`app::Robot` 是整车的统一装配入口，其下包含 4 个平行单例应用（均禁用拷贝与移动，通过 `instance()` 获取唯一实例，提供 `init()` 和 `task()`）：

- `app::RobotCmd`：整车控制中枢，汇总遥控器（`mod::RemoteControl`）、键鼠、视觉上位机（`mod::MasterProcess`）及各应用反馈，解析出具体控制指令并统一处理急停逻辑。
- `app::Chassis`：底盘运动控制，接收控制指令完成坐标旋转、麦轮运动学解算及功率限制（`mod::PowerMotor`）。
- `app::Gimbal`：云台控制，结合 `mod::Ins` 姿态数据与 `mod::DjiMotor` 实现 yaw / pitch 双轴串级闭环。
- `app::Shoot`：发射机构控制，管理左右摩擦轮与拨盘电机（单发 / 三连发 / 连发 / 反转）及弹舱盖。

为彻底解耦应用间的依赖，4 个应用之间**不存在任何相互包含关系**，统一通过 `modules/message_center/message_center.hpp` 提供的类型安全模板 `mod::Topic<T>` 进行发布-订阅通信（零动态内存分配）。

## 整车程序流程

```mermaid
graph TD
    A["main() 调用 RobotInit()"] --> B["app::Robot::init() 关闭中断并调用 bsp::init()"]
    B --> C["各 app 单例执行 init(): 注册外设/电机与 Topic 发布订阅"]
    C --> D["app::RobotTasks::init() 创建 5 个 FreeRTOS 任务并开启中断"]
    D --> E["osKernelStart() 启动调度器，各任务按周期运行"]
```

调度器启动后，`robottask` 中各应用间的交互流程如下：

```mermaid
graph LR
    CMD["app::RobotCmd"] -- "Topic<ChassisCtrlCmd> / CanComm" --> CH["app::Chassis"]
    CMD -- "Topic<GimbalCtrlCmd>" --> GM["app::Gimbal"]
    CMD -- "Topic<ShootCtrlCmd>" --> SH["app::Shoot"]
    CH -- "Topic<ChassisUploadData> / CanComm" --> CMD
    GM -- "Topic<GimbalUploadData>" --> CMD
    SH -- "Topic<ShootUploadData>" --> CMD
```

各应用的具体实现细节，请参见其子目录下的独立说明文档：
- [robot_cmd.md](cmd/robot_cmd.md)
- [chassis.md](chassis/chassis.md)
- [gimbal.md](gimbal/gimbal.md)
- [shoot.md](shoot/shoot.md)

## 开发要点

1. 应用之间务必通过 `mod::Topic<T>`（单板）或 `mod::CanComm`（双板）交换数据，**禁止互相 include 头文件或使用全局变量**。
2. 所有应用与模块均遵循**零堆分配（Zero-Malloc）**原则，电机、传感器、订阅/发布者应作为应用类的成员变量或静态对象初始化。
3. 编写新应用或适配新兵种时，可参考 [APP层应用编写指引.md](APP层应用编写指引.md)。
