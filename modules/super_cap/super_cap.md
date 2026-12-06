# SuperCap（超级电容 CAN 通信模块）

`modules/super_cap/super_cap.hpp` / `super_cap.cpp` 封装了与超级电容控制器的 CAN 双向通信以及基于 `mod::Daemon` 的离线检测，定义在 `namespace mod` 下的 `mod::SuperCap` 类中。

## 核心类型与接口

- **头文件**：`#include "super_cap.hpp"`
- **最大静态池容量**：`mod::SuperCap::kMaxCount = 2`

```cpp
namespace mod {

class SuperCap {
public:
    static constexpr std::size_t kMaxCount = 2;

#pragma pack(push, 1)
    struct Msg {
        float cap_vol       = 0.0f; // 电容电压（V，典型 8.5V ~ 23V）
        float power_in      = 0.0f; // 裁判系统输入功率（W）
        float power_chassis = 0.0f; // 底盘实时功率（W）
    };
#pragma pack(pop)

    struct Config {
        bsp::CanDevice::Config can_config{};
        uint16_t daemon_count = 100;
    };

    bool init(const Config &config);
    static SuperCap *registerInstance(const Config &config);

    void send(const uint8_t *data);                   // 发送 8 字节控制帧
    void send(const uint8_t *data, uint8_t length);   // 发送 0..8 字节控制帧

    [[nodiscard]] Msg get() const noexcept;
    [[nodiscard]] const Msg &msg() const noexcept;
    [[nodiscard]] bool isOnline() const noexcept;
    [[nodiscard]] bool isInitialized() const noexcept;
};

} // namespace mod
```

## 代码结构

- `super_cap.hpp`：定义 `mod::SuperCap` 类、`Msg` 反馈数据结构与 `Config` 配置结构体。
- `super_cap.cpp`：实现 CAN 接收中断回调 `rxCallback()` 协议解析、离线回调 `lostCallback()` 与静态池管理。

## 使用范例（C++20）

```cpp
#include "super_cap.hpp"
#include "can.h"

// 1. 初始化并注册实例（也可声明为类成员并调用 cap.init(cfg)）
mod::SuperCap::Config cfg{
    .can_config = {
        .can_handle = &hcan1,
        .tx_id      = 0x302,
        .rx_id      = 0x301,
    },
    .daemon_count = 100,
};
mod::SuperCap *cap = mod::SuperCap::registerInstance(cfg);

// 2. 下发功率限制数据
uint16_t power_limit_cmd = 0x321;
cap->send(reinterpret_cast<const uint8_t *>(&power_limit_cmd), sizeof(power_limit_cmd));

// 3. 读取电容反馈
if (cap->isOnline()) {
    const mod::SuperCap::Msg &fb = cap->msg();
    float vol = fb.cap_vol;
    (void)vol;
}
```
