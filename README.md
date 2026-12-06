# RoboMaster 电控基础框架（STM32F407 / 大疆 C 板）

基于 **STM32F407IGH6** 的全 **C++20 面向对象** 机器人电控框架，采用 **bsp / algorithm / module / application** 四层解耦架构，与 CubeMX 生成的 **C11** 底层代码（`Src/`、`Drivers/`、`Middlewares/`）混合编译，支持多兵种机器人快速部署与移植。

构建系统为 **CMake + Ninja**，工具链 **arm-none-eabi-gcc / arm-none-eabi-g++**（C++20 + C11，启用 `-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit` 与 `-flto`），调试走 **OpenOCD（DAPLink/ST-Link）** 或 J-Link。

> 本工程源自 [HNUYueLuRM/basic_framework](https://github.com/HNUYueLuRM/basic_framework)，在此基础上完成 **全栈 C++20 OOP 重构**、独立算法层抽离与扩充（参考 [MermaidFAR/H7_BSP](https://github.com/MermaidFAR/H7_BSP)）、`alg::Pid` 全面替换、零动态内存分配静态对象池、类型安全 `mod::Topic<T>` 发布-订阅、步进电机接入、VQF 姿态解算、CAN 循环队列发送重构等改动，详见 [本工程的改动](#本工程的改动)。

***==别忘了仓库根目录下的 `.Doc` 文件夹中有关于配置环境和开发更详尽的说明！==***

---

## 目录结构

```
basic_framework/
├── application/              应用层（namespace app，C++20）
│   ├── chassis/              底盘应用 app::Chassis（chassis.hpp/.cpp，含麦轮/全向/舵轮/平衡扩展头）
│   ├── cmd/                  核心指令应用 app::RobotCmd（robot_cmd.hpp/.cpp）
│   ├── gimbal/               云台应用 app::Gimbal（gimbal.hpp/.cpp，yaw / pitch）
│   ├── shoot/                发射机构应用 app::Shoot（shoot.hpp/.cpp）
│   ├── robot.h / robot.cpp   整车装配 app::Robot（提供 extern "C" RobotInit/RobotTask 桥接 main.c）
│   ├── robot_def.hpp         全局配置：板型宏、constexpr 机械参数、enum class 模式、通信结构体
│   └── robot_task.hpp        五个 FreeRTOS 任务统一管理（app::RobotTasks）
├── bsp/                      板级支持包（namespace bsp，C++20，11 类外设 + bsp_init.hpp）
├── algorithm/                独立算法层（namespace alg，C++20，共 20 个模块，均含 .md 学习文档）
│   ├── alg_common.hpp        通用单精度安全数学与 NaN/Inf 校验
│   ├── alg_pid/              带一阶 IIR 微分滤波的增强版 PID（alg::Pid，全工程默认 PID）
│   ├── alg_adrc/             二阶 LADRC + 临界阻尼线性跟踪微分器 TD
│   ├── alg_eso/              一阶 / 二阶线性扩张状态观测器 LESO
│   ├── alg_dob/              一阶名义模型 Q 滤波扰动观测器 DOB
│   ├── alg_smc/              边界层滑模控制 SMC
│   ├── alg_filter_iir/       一阶低通 / 二阶陷波 / 二阶低通 IIR 滤波器
│   ├── alg_filter_one_euro/  One Euro 自适应低通滤波器
│   ├── alg_filter_alpha_beta/ 固定周期与变步长 Alpha-Beta 滤波器
│   ├── alg_filter_polynomial/ 滑动多项式滤波与 1~3 阶微分器
│   ├── alg_fuzzy/            双输入多输出零阶 Sugeno 模糊推理
│   ├── alg_lqr/              定长全状态反馈 LQR
│   ├── alg_cbf/              控制障碍函数安全滤波（标量解析 + 软松弛 QP）
│   ├── alg_mpc/              定长线性 MPC（缓存 Riccati + 盒约束 ADMM）
│   ├── alg_slope/            非对称步长斜坡规划器（支持真实值优先）
│   ├── alg_trajectory/       单轴三阶 S 曲线在线轨迹生成器
│   ├── crc/                  CRC8 / CRC16 查表校验
│   ├── ekf/                  四元数扩展卡尔曼滤波（QuaternionEKF）
│   ├── kalman_filter/        通用线性/扩展卡尔曼滤波框架
│   ├── user_lib/             常用数学、限幅与三维向量库
│   └── vqf/                  VQF 惯性姿态解算
├── modules/                  模块层（namespace mod，C++20）
│   ├── motor/                mod::MotorBase 基类及 DJI / DM / HT / LK / 舵机 / 步进 / PowerMotor
│   ├── message_center/       类型安全零堆分配发布-订阅模板 mod::Topic<T, Tag>
│   └── ...                   通信、传感器、UI、守护线程（均含 .hpp/.cpp/.md）
├── Inc/ & Src/               CubeMX 生成代码（纯 C11，HAL 外设与 FreeRTOS 初始化）
├── Drivers/                  CMSIS + STM32F4xx HAL（C11）
├── Middlewares/              FreeRTOS + CMSIS-DSP + SEGGER RTT（C11）
├── .Doc/                     开发文档（9 篇）
├── CMakeLists.txt            C++20 + C11 混合构建脚本（递归包含头文件与 GLOB_RECURSE 收集源码）
└── basic_framework.ioc       CubeMX 工程
```

## 架构与核心特性

框架按四层划分独立命名空间，全链路实现 **零堆分配（Zero-Malloc）**：

| 层级 | 目录 | 命名空间 | 核心职责与设计 |
|---|---|---|---|
| 板级支持层 | `bsp/` | `bsp` | 封装 STM32 HAL 外设（CAN/USART/SPI/IIC/GPIO/PWM/ADC/USB/Flash/DWT/Log），统一入口 `bsp::init()`，静态池管理外设实例 |
| 独立算法层 | `algorithm/` | `alg` | 纯数学与控制算法库，零反向依赖，不引用 `bsp`/`mod`/`app`，所有状态与缓冲区均定长静态分配 |
| 功能模块层 | `modules/` | `mod` | 电机（继承自统一基类 `mod::MotorBase`）、传感器、通信协议、裁判系统与 UI、守护线程 `mod::Daemon`、消息中心 `mod::Topic<T>` |
| 机器人应用层 | `application/` | `app` | 整车装配 `app::Robot`、任务调度 `app::RobotTasks` 及四大平行单例应用（`RobotCmd` / `Chassis` / `Gimbal` / `Shoot`） |

### 关键设计亮点

1. **C++20 + C11 混合工程**：`Src/`、`Drivers/`、`Middlewares/` 保持 CubeMX 原生 C11 代码不受侵入；`bsp/`、`algorithm/`、`modules/`、`application/` 全面采用 C++20（`enum class`、`inline constexpr`、模板、`[[nodiscard]]`、指定初始化器等）。`application/robot.h` 通过 `extern "C"` 导出 `RobotInit()` 与 `RobotTask()` 供 `Src/main.c` 调用。
2. **零动态内存分配（Zero-Malloc）**：全局不使用 `malloc` / `new`；所有外设、电机、模块均支持以类成员变量形式直接 `init(config)`，或通过静态对象池（`std::array<T, kMaxCount>` + `registerInstance()`）分配，杜绝内存碎片与运行时堆溢出。
3. **类型安全发布-订阅 `mod::Topic<T, Tag>`**：取代原有字符串匹配 + `void*` 拷贝的 C 版消息中心，在编译期完成消息类型校验，单元素最新值覆盖队列，零堆分配。
4. **统一电机抽象 `mod::MotorBase`**：所有电机驱动统一提供 `enable()`、`stop()`、`setRef(float)`、`isOnline()` 等接口，通过 `mod::MotorTask::control()` 在 1 kHz 任务中集中闭环计算与 CAN 分组发送。

## 功能清单

### bsp（板级支持包，`namespace bsp`）

| 类别 | 模块 |
|---|---|
| 通信 | usart、spi、iic、can、usb |
| 数据 | log、flash |
| 功能 | gpio(exti)、pwm、adc |
| 辅助 | dwt（微秒级计时） |

### algorithm（算法层，`namespace alg`）

全部模块均为纯 C++20 实现，每个子目录均配有 `.md` 学习文档（含公式推导、参数说明、C++20 代码示例与调参注意事项）：

| 类别 | 模块 | 说明 |
|---|---|---|
| 经典与现代控制 | **[alg_pid](algorithm/alg_pid/alg_pid.md)**、**[alg_adrc](algorithm/alg_adrc/alg_adrc.md)**、**[alg_smc](algorithm/alg_smc/alg_smc.md)**、**[alg_fuzzy](algorithm/alg_fuzzy/alg_fuzzy.md)**、**[alg_lqr](algorithm/alg_lqr/alg_lqr.md)**、**[alg_mpc](algorithm/alg_mpc/alg_mpc.md)** | 全工程电机与温控已统一迁移至 `alg::Pid`；其余控制律按需选用 |
| 扰动观测与安全滤波 | **[alg_eso](algorithm/alg_eso/alg_eso.md)**、**[alg_dob](algorithm/alg_dob/alg_dob.md)**、**[alg_cbf](algorithm/alg_cbf/alg_cbf.md)** | 一/二阶 LESO、Q 滤波 DOB、标量/QP 控制障碍函数安全滤网 |
| 规划与轨迹生成 | **[alg_slope](algorithm/alg_slope/alg_slope.md)**、**[alg_trajectory](algorithm/alg_trajectory/alg_trajectory.md)** | 真实值优先斜坡规划、单轴 7 段三阶 S 曲线在线轨迹生成 |
| 滤波与姿态解算 | **[alg_filter_iir](algorithm/alg_filter_iir/alg_filter_iir.md)**、**[alg_filter_one_euro](algorithm/alg_filter_one_euro/alg_filter_one_euro.md)**、**[alg_filter_alpha_beta](algorithm/alg_filter_alpha_beta/alg_filter_alpha_beta.md)**、**[alg_filter_polynomial](algorithm/alg_filter_polynomial/alg_filter_polynomial.md)**、**[kalman_filter](algorithm/kalman_filter/kalman_filter.md)**、**[ekf](algorithm/ekf/ekf.md)**、**[vqf](algorithm/vqf/vqf.md)** | IIR / One Euro / Alpha-Beta / 多项式微分、通用 KF、四元数 EKF 与 VQF 姿态解算 |
| 基础数学与校验 | `alg_common.hpp`、**[user_lib](algorithm/user_lib/user_lib.md)**、**[crc](algorithm/crc/crc.md)** | 单精度安全数学、三维向量、CRC8 / CRC16 校验 |

### module（模块层，`namespace mod`）

| 类别 | 模块 |
|---|---|
| 电机 | **DJI**（`mod::DjiMotor`）、**DM 达妙**、**HT 海泰**（`mod::HtMotor`）、**LK 瓴控**、**servo 舵机**、**step_motor 步进（张大头 ZDT，CAN，`mod::StepMotor`）**、**power_control**（`mod::PowerMotor`） |
| 通信 | can_comm（`mod::CanComm` 多板通信）、unicomm、standard_cmd、master_machine（`mod::MasterProcess`）、referee（裁判系统 v2.0.0 与 `mod::RefereeUiTask`）、bluetooth、remote（`mod::RemoteControl`，DT7/DR16） |
| 传感器 | imu（BMI088 驱动 + VQF/EKF 姿态解算 + 恒温控制，`mod::Ins`）、ist8310、encoder、TFminiPlus |
| 功能 | super_cap（`mod::SuperCap` 超级电容）、oled、alarm（`mod::Buzzer` 蜂鸣器）、daemon（`mod::Daemon` 守护线程）、message_center（`mod::Topic<T>` 发布订阅）、erictool（VOFA+ JustFloat 波形与在线调参） |

### application（应用层，`namespace app`）

| 应用类 | 说明 |
|---|---|
| `app::RobotCmd` | 从遥控器 / 键鼠 / 上位机 / 其他应用反馈获取信号，解析成执行单元目标并发布 |
| `app::Chassis` | 麦克纳姆 / 全向 / 平衡底盘控制，含坐标变换、逆运动学与 `mod::PowerMotor` 功率控制 |
| `app::Gimbal` | 云台 yaw / pitch 双轴串级控制（支持 IMU 与电机编码器反馈切换） |
| `app::Shoot` | 双摩擦轮 + 拨盘电机（单发 / 三连发 / 连发 / 反转）+ 弹舱盖控制 |

## 快速上手示例

### 1. 使用 `mod::DjiMotor` 与 `alg::Pid`

```cpp
#include "dji_motor.hpp"
#include "can.h"

mod::DjiMotor motor;

void motorDemoInit() {
    mod::MotorInitConfig cfg{};
    cfg.can_init_config.can_handle = &hcan1;
    cfg.can_init_config.tx_id = 1;
    cfg.motor_type = mod::MotorType::M3508;
    cfg.controller_param_init_config.speed_pid = {
        .k_p = 4.5f,
        .k_i = 0.0f,
        .k_d = 0.0f,
        .i_out_max = 3000.0f,
        .out_max = 15000.0f,
        .d_t = 0.001f,
        .d_first = alg::Pid::DFirst::Enable,
    };
    cfg.controller_setting_init_config = {
        .outer_loop_type = mod::CloseLoopType::SpeedLoop,
        .close_loop_type = mod::CloseLoopType::SpeedLoop,
        .motor_reverse_flag = mod::MotorDirection::Normal,
        .angle_feedback_source = mod::FeedbackSource::MotorFeed,
        .speed_feedback_source = mod::FeedbackSource::MotorFeed,
    };
    motor.init(cfg);
    motor.enable();
    motor.setRef(3000.0f);
}
```

### 2. 使用 `mod::Topic<T>` 跨应用通信

```cpp
#include "message_center.hpp"
#include "robot_def.hpp"

// 发布端（例如 app::RobotCmd）
auto pub = mod::Topic<app::GimbalCtrlCmd>::instance().createPublisher();
app::GimbalCtrlCmd cmd{};
cmd.gimbal_mode = app::GimbalMode::GyroMode;
pub.publish(cmd);

// 订阅端（例如 app::Gimbal）
auto *sub = mod::Topic<app::GimbalCtrlCmd>::instance().createSubscriber();
app::GimbalCtrlCmd recv{};
if (sub != nullptr && sub->pop(recv)) {
    // 处理最新控制指令
}
```

## 硬件配置

当前 `application/robot_def.hpp` 的配置为**单板标准步兵**：

| 宏 / 常量 | 当前值 | 说明 |
|---|---|---|
| `ONE_BOARD` | 启用 | 单板控制整车（另有 `CHASSIS_BOARD` / `GIMBAL_BOARD` 双板方案） |
| `VISION_USE_VCP` | 启用 | 视觉数据走 USB 虚拟串口（另有 `VISION_USE_UART`） |
| `app::kYawChassisAlignEcd` | `2711` | 云台与底盘同向时的 yaw 编码器值 |
| `app::kPitchHorizonEcd` | `3412` | 云台水平时 pitch 编码器值 |
| `app::kWheelBase` / `app::kTrackWidth` | `350.0f` / `300.0f` mm | 纵向轴距 / 横向轮距 |
| `app::kRadiusWheel` | `60.0f` mm | 轮半径 |
| `app::kReductionRatioWheel` | `19.0f` | M3508 减速比 |
| `app::kReductionRatioLoader` | `36.0f` | M2006 拨盘减速比 |
| `app::kNumPerCircle` | `10.0f` | 拨盘一圈装载量 |

改动机械结构后，**标定值（`kYawChassisAlignEcd` / `kPitchHorizonEcd`）和几何参数（轮距、轴距、半径、减速比）必须同步修改**，否则姿态解算和底盘运动学都会出错。

当前 CubeMX 已启用的外设：

```
CAN1 / CAN2        SPI1 / SPI2        USART1 / USART3 / USART6
I2C2 / I2C3        ADC1               DAC
TIM1 / TIM4 / TIM5 / TIM8 / TIM10
RNG / RTC / CRC    DMA                USB (CDC)
```

## 构建

### 依赖

| 工具 | 版本 | 备注 |
|---|---|---|
| CMake | ≥ 3.16（建议 ≥ 3.22） | |
| Ninja | 任意近期版本 | 推荐构建后端，编译速度快 |
| arm-none-eabi-gcc / g++ | 建议 10.3 以上（支持 C++20） | ARM GNU Toolchain 官方安装包即可 |

本工程**不使用** mingw32-make / Msys2。

### 命令行方式

```powershell
cmake -S . -B build -G Ninja
cmake --build build
```

`CMakeLists.txt` 默认配置 `CMAKE_C_STANDARD 11` 与 `CMAKE_CXX_STANDARD 20`（`CMAKE_CXX_STANDARD_REQUIRED ON`），并为 C++ 自动启用 `-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit`。

链接阶段由 `-Wl,--print-memory-usage` 打印各内存区占用，`POST_BUILD` 自动调用 `arm-none-eabi-objcopy` 生成 `.hex` / `.bin` 并通过 `arm-none-eabi-size` 报告大小。

### VSCode 方式

安装 **CMake Tools** 插件 → 选择 Ninja / `arm-none-eabi` 工具链 → 点击底部状态栏 Build（或 `Ctrl+Shift+B`）。

### 新增源文件说明

`CMakeLists.txt` 会自动递归包含 `Drivers/`、`Middlewares/`、`bsp/`、`algorithm/`、`modules/`、`application/`、`Inc/` 下的子目录，并通过 `file(GLOB_RECURSE ... CONFIGURE_DEPENDS)` 收集 `.c` 与 `.cpp` 文件。新建 `.c`/`.cpp` 文件后直接重新编译即可触发配置刷新；若新建了子目录，建议重新执行一次 `cmake -S . -B build -G Ninja` 确保头文件目录被纳入。

## 烧录与调试

把调试器接到开发板，按 **F5** 开始调试：`launch.json` 里的 `DAPlink (cppdbg)` 会自动启动 OpenOCD、烧录固件并停在 `main`。

只想烧录不调试：

```powershell
openocd -f openocd_dap.cfg -c "program build/basic_framework.elf verify reset exit"
```

OpenOCD 与 `arm-none-eabi-gdb` 不在 PATH 里时，在 `launch.json` 里显式写全路径（`serverpath` / `gdbPath`）。

J-Link 的配置保留在 `openocd_jlink.cfg` 与 `stm32.jflash`。

## 任务结构

`application/robot_task.hpp` 中的 `app::RobotTasks::init()` 创建五个 FreeRTOS 任务：

| 任务名 | 入口函数 | 优先级 / 栈深度 | 频率 | 职责 |
|---|---|---|---|---|
| `instask` | `app::RobotTasks::insTask` | `osPriorityAboveNormal` / 1024 | 1 kHz | 惯性导航与姿态解算（BMI088 → VQF / QuaternionEKF）与视觉发送 |
| `motortask` | `app::RobotTasks::motorTask` | `osPriorityNormal` / 256 | 1 kHz | 调用 `mod::MotorTask::control()` 执行电机闭环与 CAN 收发 |
| `daemontask` | `app::RobotTasks::daemonTask` | `osPriorityNormal` / 128 | 100 Hz | 守护线程离线检测、串口异常恢复与蜂鸣器报警 |
| `robottask` | `app::RobotTasks::robotTask` | `osPriorityNormal` / 1024 | 200 Hz | 调用 `app::Robot::task()` 运行应用层主循环（cmd / chassis / gimbal / shoot） |
| `uitask` | `app::RobotTasks::uiTask` | `osPriorityNormal` / 512 | 事件/周期 | 调用 `mod::RefereeUiTask::instance().task()` 绘制裁判系统 UI |

## 设计约定

1. **分层单向依赖**：`app → mod → bsp`，反向不成立；`alg` 作为独立的纯算法层，不反向依赖 `bsp` / `mod` / `app`，可供上层各模块按需调用。底层需要通知上层时，通过初始化时注册的**回调函数指针 + `owner` 上下文指针**完成，不在 `bsp` 里 include 上层头文件。
2. **零堆分配面向对象风格**：外设与模块均为不可拷贝的 C++ 类，优先作为成员/静态对象调用 `init(config)`，也支持从内部静态池 `registerInstance(config)` 获取指针，严禁运行期 `malloc` / `new`。
3. **app 之间用 `mod::Topic<T>` 解耦**：四大应用之间严禁互相 include 或使用全局变量共享状态，统一通过 `mod::Topic<T>` 发布-订阅。
4. **配置集中在 `robot_def.hpp`**：板型切换宏、`constexpr` 机械参数、控制模式 `enum class` 及通信结构体都在此集中维护。

## 本工程的改动

相对上游 `basic_framework`：

- **全栈 C++20 OOP 架构重构**：将 `bsp/`、`algorithm/`、`modules/`、`application/` 全部重构为现代 C++20 面向对象实现（独立命名空间 `bsp`/`alg`/`mod`/`app`、零堆分配静态池、`mod::MotorBase` 抽象基类、`mod::Topic<T>` 类型安全消息中心），与 CubeMX C11 底层代码无缝混合编译
- **算法层独立与控制算法扩充**：将 `algorithm/` 从 `modules/` 抽离为顶层独立目录；参考 [MermaidFAR/H7_BSP](https://github.com/MermaidFAR/H7_BSP) 移植 `alg_pid`、`alg_adrc`、`alg_eso`、`alg_dob`、`alg_smc`、`alg_filter_iir`、`alg_fuzzy`、`alg_lqr`、`alg_cbf`、`alg_mpc` 等模块，并为全部 20 个算法模块补齐 UTF-8 中文注释与 `.md` 学习文档
- **PID 全面升级**：使用 `alg::Pid`（支持一阶 IIR 微分滤波、连续死区、变速积分、积分分离、前馈与 NaN 原子提交保护）全面替换原有控制器，并同步适配所有电机驱动、IMU 温控与应用层配置
- **步进电机接入**：新增 `modules/motor/step_motor`（`mod::StepMotor`），支持张大头（ZDT）系列，走 CAN 通信
- **姿态解算与 IMU 精简**：引入 VQF（`algorithm/vqf/`），与原有 `QuaternionEKF` 并存（默认启用 VQF）；清理重复驱动目录，统一由 `modules/imu/`（`mod::Ins`）管理
- **CAN 发送重构**：发送改为循环队列，不再忙等；开启 CAN1_TX / CAN2_TX / SCE 中断；`bsp::CanDevice` 重新封装并做上层适配
- **裁判系统**：协议更新至 v2.0.0，封装图传链路与 `mod::RefereeUiTask`
- **构建系统**：由 Makefile 迁移到 CMake + Ninja，支持 C++20 + C11 混合编译与 `CONFIGURE_DEPENDS` 自动源收集
- **文档**：README 及各层模块文档全面更新至 C++20 架构

## 文档

`.Doc` 目录下有 **9** 篇 markdown：

- [Bug_Report](.Doc/Bug_Report.md) — 提交 issue 的模板范例
- [TODO](.Doc/TODO.md) — 框架后续开发计划
- **[VSCode+Ozone使用方法](.Doc/VSCode+Ozone使用方法.md)** — **上手必看**，环境配置与工具链原理
- [合理地进行PID参数整定](.Doc/合理地进行PID参数整定.md) — 经验准则、前馈控制、扰动消除
- [如何定位bug](.Doc/如何定位bug.md) — 调试器技巧与错误复现
- [必须做&禁止做](.Doc/必须做&禁止做.md) — 字如其名
- **[架构介绍与开发指南](.Doc/架构介绍与开发指南.md)** — **开发必看**，编码与命名规范、文件树
- [让VSCode成为更称手的IDE](.Doc/让VSCode成为更称手的IDE.md) — 插件与个性化配置
- [版本更替](.Doc/版本更替.md) — 各版本改动记录

每个 `algorithm/`、`bsp/`、`modules/` 和 `application/` 的子目录里还有各自的说明/学习文档，包含原理、接口说明和代码示例。

## 运行单个 bsp/module 测试

硬件查错、连线检查、新人教学时可以脱离整车单独测某个模块：

1. 在 `Src/main.c` 中注释掉 `RobotInit()`（或保留 `RobotInit()` 并在 `application/robot.cpp` 中按需裁剪各 `app::*::instance().init()`）
2. 包含对应模块头文件，调用 `bsp::init()` 与该模块的 `init(config)`
3. 可注释掉 RTOS 初始化，直接在 `while(1)` 中轮询测试；也可在 FreeRTOS 任务中运行
4. 编译、下载、运行

## 后续计划

- `.Doc/TODO.md` 里的功能增强项
- 完善平衡底盘与舵轮底盘应用实现
- 为四个层级补齐入门级独立测试示例
- 持续优化任务调度与事件驱动机制
- 为框架编写 ROS driver，通过 USB 连接 NUC，合并视觉与电控工作流

## 致谢

框架设计与实现源自 **[HNUYueLuRM/basic_framework](https://github.com/HNUYueLuRM/basic_framework)**（湖南大学岳麓电控）。

其上游参考了哈尔滨工业大学（深圳）南工骁鹰战队的 EC_framework 与 RoboMaster 官方 RoboRTS-firmware；姿态解算改进自哈尔滨工程大学创梦之翼的四元数 EKF；裁判系统数据解析移植自深圳大学 RoboPilot 2021 年电控英雄开源代码；独立算法层中的进阶控制与滤波模块（PID/ADRC/ESO/DOB/SMC/IIR/Fuzzy/LQR/CBF/MPC）参考并移植自 **[MermaidFAR/H7_BSP](https://github.com/MermaidFAR/H7_BSP)**（基于 USTC-RoboWalker `damiao_mc02_bsp`）。
