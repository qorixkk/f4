# bsp_adc

> TODO：后续可按需补充中断（IT）与 DMA 连续采样接口及转换完成回调支持。

## 文件组成

- `bsp/adc/bsp_adc.hpp`：`bsp::Adc` 类声明。
- `bsp/adc/bsp_adc.cpp`：成员函数实现。

## 设计说明

`bsp::Adc` 是对 STM32 HAL ADC 轮询采样接口的轻量级 C++20 封装（值语义持有 `ADC_HandleTypeDef*`，无动态内存分配，无需全局静态注册表）。适用于电池电压监测、温度采样等单次阻塞读取场景。

## 类定义与接口

```cpp
namespace bsp {

class Adc {
public:
    static constexpr uint32_t kDefaultTimeoutMs = 10u;
    static constexpr uint32_t kMaxRaw12Bit      = 4095u;

    explicit Adc(ADC_HandleTypeDef *hadc) noexcept;

    HAL_StatusTypeDef start() noexcept;
    HAL_StatusTypeDef stop() noexcept;
    HAL_StatusTypeDef pollForConversion(uint32_t timeout_ms = kDefaultTimeoutMs) noexcept;
    uint32_t getRawValue() const noexcept;
    uint32_t readRaw(uint32_t timeout_ms = kDefaultTimeoutMs) noexcept;
    float readVoltage(float vref = 3.3f, uint32_t timeout_ms = kDefaultTimeoutMs) noexcept;

    ADC_HandleTypeDef *handle() const noexcept;
};

} // namespace bsp
```

### 接口说明

- `start()` / `stop()` / `pollForConversion(timeout_ms)` / `getRawValue()`：对应 HAL 层的 `HAL_ADC_Start`、`HAL_ADC_Stop`、`HAL_ADC_PollForConversion`、`HAL_ADC_GetValue`，内部会对空句柄进行保护并返回 `HAL_ERROR` 或 `0u`。
- `readRaw(timeout_ms)`：一键完成 `start() -> pollForConversion() -> getRawValue() -> stop()` 完整单次采样流程，超时或启动失败返回 `0u`。
- `readVoltage(vref, timeout_ms)`：调用 `readRaw()` 并按 12 位满量程（`kMaxRaw12Bit = 4095`）换算为电压值（单位：V），默认参考电压 `vref = 3.3f`。

## C++20 使用示例

```cpp
#include "bsp_adc.hpp"

bsp::Adc battery_adc(&hadc3);

void SampleBattery() {
    const uint32_t raw = battery_adc.readRaw();
    const float pin_voltage = battery_adc.readVoltage(3.3f);
    // 若存在分压电路，按硬件分压比换算实际母线电压
    const float vbus = pin_voltage * 11.0f;
}
```

## 注意事项

- 当前实现采用轮询阻塞模式，调用前需确保已在 CubeMX 中完成对应 `ADC_HandleTypeDef` 的初始化。
- `readVoltage()` 默认按 12 位 ADC 分辨率（4095）换算；若 CubeMX 修改了采样分辨率，请使用 `readRaw()` 后自行换算。
