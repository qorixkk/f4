# Oled（SSD1306 I2C 显示屏模块）

`modules/oled/oled.hpp` / `oled.cpp`（字库定义见 `oledfont.hpp`）基于 `bsp::I2cDevice` 实现了 SSD1306 `128×64` I2C OLED 驱动，定义在 `namespace mod` 下的 `mod::Oled` 类中，主要用于本地调试、日志与错误状态显示。

## 核心类型与接口

- **头文件**：`#include "oled.hpp"`
- **关键常量**：
  - `kDefaultI2cAddress = 0x3C`（7-bit I2C 地址，对应 8-bit `0x78`）
  - `kWidth = 128`、`kHeight = 64`、`kPages = 8`
  - `kCharWidth = 6`、`kCharHeight = 12`
  - `kMaxCols = 21`（列范围 `0..20`）、`kMaxRows = 5`（行范围 `0..4`）
- **画笔模式枚举**：`mod::Oled::Pen::Clear`、`mod::Oled::Pen::Write`、`mod::Oled::Pen::Inversion`
- **配置结构体**：
  ```cpp
  struct Config {
      I2C_HandleTypeDef *i2c_handle      = nullptr;
      uint8_t dev_address                = kDefaultI2cAddress;
      bsp::I2cDevice::WorkMode work_mode = bsp::I2cDevice::WorkMode::Block;
  };
  ```

### 主要方法

- `bool init(const Config &config)`：初始化 I2C 外设并配置 SSD1306。
- `void displayOn()` / `void displayOff()`：开关显示。
- `void operateGram(Pen pen)` / `void clear()`：填充、清空或反显本地 GRAM 缓存。
- `void setPos(uint8_t x, uint8_t y)`：设置列（`0..127`）与页（`0..7`）。
- `void drawPoint(int16_t x, int16_t y, Pen pen)` / `void drawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, Pen pen)`：像素与 Bresenham 直线绘制。
- `void showChar(uint8_t row, uint8_t col, char chr)` / `void showString(uint8_t row, uint8_t col, const char *str)` / `void printf(uint8_t row, uint8_t col, const char *fmt, ...)`：文本渲染到 GRAM。
- `void refreshGram()`：将 `128×8` 本地 GRAM 刷新到屏幕。
- `void showLogo()`：绘制 RoboMaster Logo 并刷新屏幕。
- `bool isInitialized() const noexcept`

## 使用范例（C++20）

```cpp
#include "oled.hpp"
#include "i2c.h"

static mod::Oled oled;

void oledInit() {
    mod::Oled::Config cfg{
        .i2c_handle  = &hi2c2,
        .dev_address = mod::Oled::kDefaultI2cAddress,
        .work_mode   = bsp::I2cDevice::WorkMode::Block,
    };
    if (oled.init(cfg)) {
        oled.showLogo();
    }
}

void oledUpdate(float yaw, float voltage) {
    oled.clear();
    oled.printf(0, 0, "YAW: %.1f", yaw);
    oled.printf(1, 0, "BAT: %.2fV", voltage);
    oled.refreshGram();
}
```

> 后续可结合字库软件定制图标与多字号 ASCII，或引入轻量图形库与编码器旋钮交互，方便视觉与机械调试。
