# MasterProcess（视觉上位机通信模块）

`modules/master_machine/master_process.hpp` / `master_process.cpp` 封装了与视觉上位机的双向通信（支持 UART 与 USB VCP 两种传输通道）、协议编解码（基于 `mod::SeaskyProtocol`）以及基于 `mod::Daemon` 的离线检测，定义在 `namespace mod` 下的 `mod::MasterProcess` 类中。

> TODO：
> 1. 补全 `flags_register` 标志位解析与发送设置逻辑。
> 2. 增加发送给视觉数据的时间戳用于数据对齐。

## 代码结构

- `master_process.hpp` / `master_process.cpp`：定义视觉状态枚举、`VisionRecvData` / `VisionSendData` 紧凑结构体以及 `mod::MasterProcess` 管理类。
- `seasky_protocol.hpp` / `seasky_protocol.cpp`：定义 `mod::SeaskyProtocol` 帧打包、解析与 CRC8/CRC16 校验（协议格式详见 [上位机通信协议.md](上位机通信协议.md)）。

## 类型定义（`namespace mod`）

```cpp
enum class FireMode : uint8_t    { NoFire = 0, AutoFire = 1, AutoAim = 2 };
enum class TargetState : uint8_t { NoTarget = 0, Converging = 1, ReadyToFire = 2 };
enum class TargetType : uint8_t  {
    NoTarget = 0, Hero1 = 1, Engineer2 = 2, Infantry3 = 3,
    Infantry4 = 4, Infantry5 = 5, Outpost = 6, Sentry = 7, Base = 8,
};
enum class EnemyColor : uint8_t  { None = 0, Blue = 1, Red = 2 };
enum class WorkMode : uint8_t    { Aim = 0, SmallBuff = 1, BigBuff = 2 };
enum class BulletSpeed : uint8_t {
    None = 0, BigAmu10 = 10, SmallAmu15 = 15,
    BigAmu16 = 16, SmallAmu18 = 18, SmallAmu30 = 30,
};

#pragma pack(push, 1)
struct VisionRecvData {
    FireMode fire_mode       = FireMode::NoFire;
    TargetState target_state = TargetState::NoTarget;
    TargetType target_type   = TargetType::NoTarget;
    float pitch = 0.0f;
    float yaw   = 0.0f;
};

struct VisionSendData {
    EnemyColor enemy_color   = EnemyColor::None;
    WorkMode work_mode       = WorkMode::Aim;
    BulletSpeed bullet_speed = BulletSpeed::None;
    float yaw   = 0.0f;
    float pitch = 0.0f;
    float roll  = 0.0f;
};
#pragma pack(pop)
```

## `mod::MasterProcess` 核心接口

- **常量**：`kVisionRecvSize = 18`、`kVisionSendSize = 36`、`kDefaultCmdId = 0x02`、`kUartDaemonReload = 10`、`kVcpDaemonReload = 5`
- **传输方式**：`mod::MasterProcess::Transport::Uart` / `mod::MasterProcess::Transport::Vcp`
- **配置结构体**：
  ```cpp
  struct Config {
      Transport transport              = Transport::Vcp;
      UART_HandleTypeDef *usart_handle = nullptr;
      uint16_t daemon_reload_count     = 0; // 0 表示使用默认重载值（UART=10 / VCP=5）
  };
  ```
- **主要方法**：
  - `static MasterProcess &instance() noexcept`：获取全局默认单例。
  - `VisionRecvData *visionInit(const Config &config)`：按显式配置初始化。
  - `VisionRecvData *visionInit(UART_HandleTypeDef *handle = nullptr)`：便捷初始化（`handle != nullptr` 使用 UART，否则使用 USB VCP）。
  - `void visionSend()`：打包并发送当前 `VisionSendData`。
  - `void setFlag(EnemyColor enemy_color, WorkMode work_mode, BulletSpeed bullet_speed) noexcept`
  - `void setAltitude(float yaw, float pitch, float roll) noexcept`
  - `VisionRecvData &recvData() noexcept` / `const VisionSendData &sendData() const noexcept`
  - `bool isOnline() const noexcept` / `bool isInitialized() const noexcept`
  - `Transport transport() const noexcept` / `uint16_t lastFlagsRegister() const noexcept`

## 使用范例（C++20）

```cpp
#include "master_process.hpp"

// 1. 初始化（USB VCP 模式；若改用串口则传入 &huart1）
auto &vision = mod::MasterProcess::instance();
mod::VisionRecvData *rx = vision.visionInit(); // 默认 VCP

// 2. 周期更新发送数据并发送
void visionTask() {
    vision.setFlag(mod::EnemyColor::Red, mod::WorkMode::Aim, mod::BulletSpeed::SmallAmu30);
    vision.setAltitude(imu_yaw, imu_pitch, imu_roll);
    vision.visionSend();

    if (vision.isOnline() && rx != nullptr) {
        float target_yaw   = rx->yaw;
        float target_pitch = rx->pitch;
        (void)target_yaw; (void)target_pitch;
    }
}
```
