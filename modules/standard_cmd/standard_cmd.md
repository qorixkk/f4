# StdCmd（标准控制命令容器）

`modules/standard_cmd/std_cmd.hpp` / `std_cmd.cpp` 定义在 `namespace mod` 下的 `mod::StdCmd` 类中，用于将异构控制输入源（遥控器、键鼠、视觉上位机、游戏手柄、图传链路）统一归一化为标准的底盘、云台与发射控制命令，供 `RobotCMD` 及下游执行模块消费，从而避免为每台机器人或每种控制器重复编写转换逻辑。

## 核心类型与接口

- **头文件**：`#include "std_cmd.hpp"`

```cpp
namespace mod {

class StdCmd {
public:
    enum class Source : uint8_t {
        None = 0,
        RemoteControl,
        KeyMouse,
        MasterMachine,
        PsHandle,
        VideoLink,
    };

    struct ChassisCmd {
        float vx = 0.0f;
        float vy = 0.0f;
        float wz = 0.0f;
    };

    struct GimbalCmd {
        float yaw        = 0.0f;
        float pitch      = 0.0f;
        float yaw_rate   = 0.0f;
        float pitch_rate = 0.0f;
    };

    struct ShootCmd {
        float fire_rate  = 0.0f;
        bool fire        = false;
        bool friction_on = false;
    };

    struct Command {
        ChassisCmd chassis{};
        GimbalCmd gimbal{};
        ShootCmd shoot{};
        Source source = Source::None;
    };

    void reset() noexcept;
    void setSource(Source source) noexcept;
    void setChassis(float vx, float vy, float wz) noexcept;
    void setGimbal(float yaw, float pitch, float yaw_rate = 0.0f, float pitch_rate = 0.0f) noexcept;
    void setShoot(bool fire, float fire_rate = 0.0f, bool friction_on = false) noexcept;
    void setCommand(const Command &cmd) noexcept;

    [[nodiscard]] const Command &command() const noexcept;
    [[nodiscard]] const ChassisCmd &chassis() const noexcept;
    [[nodiscard]] const GimbalCmd &gimbal() const noexcept;
    [[nodiscard]] const ShootCmd &shoot() const noexcept;
    [[nodiscard]] Source source() const noexcept;
};

} // namespace mod
```

## 使用范例（C++20）

```cpp
#include "std_cmd.hpp"

mod::StdCmd std_cmd;
std_cmd.setSource(mod::StdCmd::Source::RemoteControl);
std_cmd.setChassis(1.2f, 0.0f, 0.5f);
std_cmd.setGimbal(0.0f, 0.1f);
std_cmd.setShoot(true, 12.0f, true);

const auto &chassis = std_cmd.chassis();
const auto &shoot   = std_cmd.shoot();
(void)chassis; (void)shoot;
```

## 规划中的控制输入适配源

- `RemoteControl`：DJI DT7/DR16 或 FlySky SBUS 遥控器
- `KeyMouse`：键鼠输入
- `MasterMachine`：视觉/导航上位机
- `PsHandle`：PS 游戏手柄
- `VideoLink`：图传链路键鼠数据（协议与键鼠一致，通过串口接收）
