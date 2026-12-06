# TfMiniPlus（北醒单点激光测距模块）

`modules/TFminiPlus/tfminiplus.hpp` / `tfminiplus.cpp` 提供北醒 TFmini Plus 单点激光雷达的 I2C 驱动与基于 `mod::Daemon` 的在线监测，定义在 `namespace mod` 下的 `mod::TfMiniPlus` 类中。

## 核心类型与接口

- **头文件**：`#include "tfminiplus.hpp"`
- **默认常量**：
  - `kDefaultI2cAddress = 0x10`
  - `kInitDelaySec = 0.5f`
  - `kCmdLen = 5`、`kRxFrameLen = 11`

```cpp
namespace mod {

class TfMiniPlus {
public:
    struct Config {
        I2C_HandleTypeDef *hi2c                  = nullptr;
        uint8_t dev_address                      = kDefaultI2cAddress;
        uint16_t daemon_reload_count             = 100;
        Daemon::OfflineCallback offline_callback = nullptr;
    };

    bool init(const Config &config);
    bool init(I2C_HandleTypeDef *hi2c); // 使用默认地址 0x10 的便捷重载

    float getDistance();                // 触发一次 I2C 测距并返回距离（cm）

    uint16_t distance() const noexcept;
    uint32_t strength() const noexcept;
    uint8_t mode() const noexcept;
    bool isOnline() const noexcept;
    bool isInitialized() const noexcept;
};

} // namespace mod
```

## 使用范例（C++20）

```cpp
#include "tfminiplus.hpp"
#include "i2c.h"

static mod::TfMiniPlus lidar;

void lidarInit() {
    lidar.init(&hi2c2);
}

void lidarTask() {
    float dist_cm = lidar.getDistance();
    if (lidar.isOnline()) {
        uint32_t strength = lidar.strength();
        (void)dist_cm; (void)strength;
    }
}
```

> **注意**：当前使用 I2C 阻塞通信耗时较高，后续可结合 `bsp::I2cDevice` 的中断/DMA 非阻塞接口优化读取效率。
