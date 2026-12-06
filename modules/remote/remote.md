# RemoteControl（遥控器接收模块）

`modules/remote/remote_control.hpp` / `remote_control.cpp` 定义在 `namespace mod` 下的 `mod::RemoteControl` 类中，基于 `bsp::UsartDevice`（DMA + IDLE 乒乓接收）与 `mod::Daemon` 超时检测，支持 **DJI DBUS（DT7/DR16，18 字节）** 与 **富斯 FlySky SBUS（25 字节）** 遥控器协议，零动态内存分配。

## 核心接口

- **头文件**：`#include "remote_control.hpp"`
- **单例与实例化**：既可通过 `mod::RemoteControl::instance()` 获取全局单例，也可自行声明成员对象。
- **初始化**：
  - `bool init(UART_HandleTypeDef *rc_usart_handle)`：初始化 DJI DBUS（C 板通常为 `&huart3`）。
  - `bool initFs(UART_HandleTypeDef *rc_usart_handle)`：初始化 FlySky SBUS。
- **状态与数据访问**：
  - `bool isOnline() const noexcept` / `bool isInitialized() const noexcept`
  - DJI DBUS：`const RcData &data() const noexcept`、`const RcData &lastData() const noexcept`、`RcData *dataPair() noexcept`
  - FlySky SBUS：`const FsRcData &fsData() const noexcept`、`const FsRcData &fsLastData() const noexcept`、`FsRcData *fsDataPair() noexcept`
- **开关状态辅助函数**：
  - DJI：`isSwitchUp(s)`、`isSwitchMid(s)`、`isSwitchDown(s)`（对应 `SwitchState::Up = 1`、`Down = 2`、`Mid = 3`）
  - FlySky：`isFsSwitchUp(s)`、`isFsSwitchMid(s)`、`isFsSwitchDown(s)`（对应 `FsSwitchState::Up = 0`、`Mid = 1`、`Down = 2`）
- **键盘索引**：`mod::RemoteControl::KeyIndex`（`W/S/D/A/Shift/Ctrl/Q/E/R/F/G/Z/X/C/V/B`）及组合键索引常量 `kKeyPress`（0）、`kKeyPressWithCtrl`（1）、`kKeyPressWithShift`（2）。

## 使用范例（C++20）

```cpp
#include "remote_control.hpp"
#include "usart.h"

void rcInit() {
    mod::RemoteControl::instance().init(&huart3);
}

void rcTask() {
    auto &rc = mod::RemoteControl::instance();
    if (!rc.isOnline()) {
        // 遥控器离线保护
        return;
    }

    const auto &cur = rc.data();
    int16_t vx_raw = cur.rc.rocker_l1;
    int16_t vy_raw = cur.rc.rocker_l_;

    if (mod::RemoteControl::isSwitchUp(cur.rc.switch_left)) {
        // 键鼠模式，读取 W 键按下状态
        bool w_pressed = cur.key[mod::RemoteControl::kKeyPress].w != 0;
        (void)w_pressed;
    }
    (void)vx_raw; (void)vy_raw;
}
```

## DT7 / DR16 协议与通道定义

```text
/*************************发射机DT7***************************
 *                                                            *
 *   -----------------------------------------------------    *
 *   |     (上-1)                               (上-1)   |    *
 *   |SW_L|(中-3)                          SW_R|(中-3)   |    *
 *   |     (下-2)                               (下-2)   |    *
 *   |                                                   |    *
 *   |    | ^ |                                | ^ |     |    *
 *   |    | 3 |左摇杆                     右摇杆| 1 |     |    *
 *   | ---     ---                          ---     ---  |    *
 *   |<           2>                       <           0>|    *
 *   | ---     ---                          ---     ---  |    *
 *   |    |   |                                |   |     |    *
 *   |    |   |                                |   |     |    *
 *   |                                                   |    *
 *   -----------------------------------------------------    *
 *                                                            *
 **************************遥控器信息**************************
 *域            通道0      通道1   通道2   通道3   S1     S2  *
 *偏移            0          11      22      33    44     46  *
 *长度(bit)      11          11      11      11     2      2  *
 *符号位         无          无      无      无    无     无  *
 *范围           ***********最大值1684*********    *最大值3*  *
 *               *          中间值1024        *    *最小值1*  *
 *               ***********最小值364**********               *
 *功能                                            1:上   1:上 *
 *                                                2:下   2:下 *
 *                                                3:中   3:中 *
 *                                                            *
 ***************************鼠标信息***************************
 *域         鼠标x轴   鼠标y轴   鼠标z轴   鼠标左键   鼠标右键*
 *偏移         48        64        80        86        94   *
 *长度         16        16        16        8         8    *
 *符号位       有        有        有        无         无   *
 *范围         ******最大值32767*****        ***最大值1***   *
 *             *     最小值-32768   *        ***最小值0***   *
 *             ******静止值0*********                        *
 *功能       ***鼠标在XYZ轴的移动速度***   *鼠标左右键是否按下*
 *           *  负值表示往左移动       *   *    0:没按下      *
 *           ***正值表示往右移动********   *****1:按下*********
 *                                                           *
 ***************************键盘信息***************************
 *域              按键                                       *
 *偏移            102                                        *
 *长度            16                                         *
 *符号位          无                                          *
 *范围            位值标识                                    *
 *功能            每个按键对应一个bit                          *
 *                Bit 0:W键     Bit 1:S键     Bit 2:D键       *
 *                Bit 3:A键     Bit 4:Shift   Bit 5:Ctrl      *
 *                Bit 6:Q键     Bit 7:E键     Bit 8:R键       *
 *                Bit 9:F键     Bit10:G键     Bit11:Z键       *
 *                Bit12:X键     Bit13:C键     Bit14:V键       *
 *                Bit15:B键                                   *
 **************************************************************/
```

## 默认按键/拨杆映射约定

- **侧边拨轮（`dial`）**：向下打到底进入紧急停止模式（配合 `mod::Daemon` 离线保护）；向上打开启摩擦轮，超过一半开始发射（速度环连发）。
- **左侧开关（`switch_left`）**：
  - 上（`Up`）：键鼠控制
  - 中（`Mid`）：视觉控制（未识别到目标时仍可使用遥控器控制云台）
  - 下（`Down`）：遥控器控制
- **右侧开关（`switch_right`）**：
  - 上（`Up`）：弹舱开
  - 中（`Mid`）：底盘云台分离（底盘不旋转，全向移动）
  - 下（`Down`）：底盘跟随云台
