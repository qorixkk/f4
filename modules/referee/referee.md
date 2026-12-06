# Referee（裁判系统与客户端 UI 模块）

`modules/referee/` 实现了 RoboMaster 裁判系统常规链路与图传链路双链路通信、客户端自定义 UI 绘制与增量刷新、以及自定义控制器交互，全部定义在 `namespace mod` 下。

## 文件与类索引

| 文件 | 核心类 / 结构 | 说明 |
|---|---|---|
| `rm_referee.hpp` / `.cpp` | `mod::Referee`、`mod::RefereeInfo`、`mod::RefereeId` | 常规链路裁判系统串口 DMA+IDLE 接收、CRC 校验解析、发送限流与 `mod::Daemon` 离线监控 |
| `referee_UI.hpp` / `.cpp` | `mod::RefereeUi` | 客户端 UI 图形/字符构造器与变参批量发送器（内置包序号 `seq_`，无全局状态） |
| `referee_task.hpp` / `.cpp` | `mod::RefereeUiTask`、`DisplayState` | 机器人状态 UI 增量刷新任务管理器（与 `application/` 解耦） |
| `referee_vt.hpp` / `.cpp` | `mod::RefereeVt`、`mod::RefereeVtInfo` | 图传链路独立收发器，可与常规链路同时运行 |
| `referee_vt_task.hpp` / `.cpp` | `mod::RefereeVtTask` | 图传链路任务封装 |
| `referee_custom.hpp` / `.cpp` | `mod::RefereeCustom` | 机器人向自定义控制器发送数据（`cmd_id = 0x0309`） |
| `referee_protocol.hpp` | `RefereeCmdId`、`UiGraphOperate`、`UiGraphColor` 等 | 2026 裁判系统串口协议帧头、命令码与紧凑数据结构定义 |
| `crc_ref.hpp` / `.cpp` | CRC8 / CRC16 校验函数 | 裁判系统标准查表 CRC 校验 |

## 运行流程

1. 在底盘或机器人初始化中，调用 `mod::RefereeUiTask::instance().init(&huart6, &ui_state)`（或先 `mod::Referee::instance().init(&huart6)` 再绑定 `RefereeUiTask`），返回 `mod::RefereeInfo *` 用于读取裁判系统功率、热量、血量等反馈。
2. 等待收到 `GameRobotState` 后，`initUi()` 会根据 `robot_id` 确定客户端 ID 并绘制所有静态 UI 与动态 UI 初始帧。
3. 在 RTOS 任务中以 10 Hz 左右周期调用 `mod::RefereeUiTask::instance().task()`，内部检测 `DisplayState` 中各模式和功率值的变化，仅对发生变化的 UI 元素下发 `UiGraphOperate::Change` 增量刷新帧。

## 自定义 UI 绘制示例（以超级电容能量条为例）

UI 绘制分为 **初始化（`UiGraphOperate::Add`）** 和 **动态刷新（`UiGraphOperate::Change`）** 两部分，由 `mod::RefereeUi` 的静态图形构造方法和成员发送方法配合完成。

### 1. 初始化静态与初始动态 UI

```cpp
#include "referee_UI.hpp"

mod::RefereeUi ui(&mod::Referee::instance());
const mod::RefereeId &id = mod::Referee::instance().info().referee_id;

// 绘制静态文字 "Power:"
mod::StringData power_label{};
mod::RefereeUi::drawChar(power_label, "ss5", mod::UiGraphOperate::Add, 7,
                         mod::UiGraphColor::Green, 18, 2, 620, 230, "Power:");
ui.refreshChar(id, power_label);

// 绘制能量条外框（矩形）
mod::GraphData energy_box{};
mod::RefereeUi::drawRectangle(energy_box, "ss6", mod::UiGraphOperate::Add, 7,
                              mod::UiGraphColor::Green, 20, 720, 220, 820, 240);
ui.refreshGraphs(id, energy_box);

// 绘制功率初始数值与初始能量条，并打包为 2 图形一帧发送
mod::GraphData energy_val{};
mod::GraphData energy_bar{};
mod::RefereeUi::drawFloat(energy_val, "sd5", mod::UiGraphOperate::Add, 8,
                          mod::UiGraphColor::Green, 18, 2, 2, 750, 230, 24000);
mod::RefereeUi::drawLine(energy_bar, "sd6", mod::UiGraphOperate::Add, 8,
                         mod::UiGraphColor::Pink, 30, 720, 160, 1020, 160);
ui.refreshGraphs(id, energy_val, energy_bar); // 编译期校验数量为 1/2/5/7
```

### 2. 动态变化检测与增量刷新

`mod::RefereeUiTask::DisplayState` 内置了模式字段、上一拍记录字段及 `DirtyFlags` 位域（`chassis_flag`、`gimbal_flag`、`shoot_flag`、`lid_flag`、`friction_flag`、`power_flag`）。应用层只需更新 `DisplayState`：

```cpp
auto &ui_task = mod::RefereeUiTask::instance();
if (auto *state = ui_task.displayState(); state != nullptr) {
    state->chassis_mode     = mod::RefereeUiTask::ChassisMode::FollowGimbalYaw;
    state->chassis_power_mx = cap_voltage;
}
// 周期调用 task() 会自动比对变化并发送 UiGraphOperate::Change 帧
ui_task.task();
```

如需手动更新自定义动态图形，使用 `UiGraphOperate::Change` 重绘同名图形并调用 `refreshGraphs()`：

```cpp
mod::RefereeUi::drawFloat(energy_val, "sd5", mod::UiGraphOperate::Change, 8,
                          mod::UiGraphColor::Green, 18, 2, 2, 750, 230,
                          static_cast<int32_t>(cap_voltage * 1000.0f));
mod::RefereeUi::drawLine(energy_bar, "sd6", mod::UiGraphOperate::Change, 8,
                         mod::UiGraphColor::Pink, 30, 720, 160,
                         750 + static_cast<uint32_t>(cap_voltage * 30.0f), 160);
ui.refreshGraphs(id, energy_val, energy_bar);
```

## 图传链路与自定义控制器

```cpp
#include "referee_vt_task.hpp"
#include "referee_custom.hpp"

// 1. 初始化图传链路串口
mod::RefereeVtInfo *vt_info = mod::RefereeVtTask::instance().init(&huart1);

// 2. 向自定义控制器发送 30 字节数据（cmd_id 0x0309）
mod::Robot2CustomData custom_tx{};
mod::RefereeCustom::instance().bind(mod::RefereeVt::instance());
mod::RefereeCustom::instance().refresh(custom_tx);
```

> **发送速率注意**：`mod::Referee::send()` 内部带 `osDelay(34)` 限流；`mod::RefereeVt::sendSelfClient()` 带 `osDelay(20)`；`mod::RefereeVt::sendCustom()` 带 `osDelay(100)`，请在独立的 RTOS 任务中调用，切勿在高频控制任务中直接调用。
