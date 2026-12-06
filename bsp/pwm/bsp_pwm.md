# bsp_pwm

## 文件组成

- `bsp/pwm/bsp_pwm.hpp`：`bsp::PwmChannel` 类与 `Config` 结构体定义。
- `bsp/pwm/bsp_pwm.cpp`：静态通道注册表、定时器时钟自动推导、周期/占空比配置与 `extern "C"` DMA 脉冲完成回调分发。

## 设计特性

- **零动态内存分配**：`bsp::PwmChannel` 禁用拷贝与移动，直接作为模块成员变量或静态对象定义，通过 `init(const Config&)` 登记到静态注册表 `instances_`（最大容量 `kMaxDevices = 16`）。
- **自动推导定时器时钟 `tclk_`** ：内部 `selectTclk(htim)` 根据定时器外设基地址判断其位于 APB1 还是 APB2，并结合 `RCC->CFGR` 分频系数自动计算定时器输入时钟频率，用于根据秒级周期计算 `ARR`。
- **`extern "C"` HAL 回调分发**：`bsp_pwm.cpp` 重写了 `HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)`，调用 `bsp::PwmChannel::handlePulseFinishedCallback(htim)` 匹配 `htim_` 与当前触发中断的通道号，并执行对应的 `callback_`。

## 类定义与接口

```cpp
namespace bsp {

class PwmChannel {
public:
    static constexpr std::size_t kMaxDevices = 16;

    using Callback = void (*)(PwmChannel *);

    struct Config {
        TIM_HandleTypeDef *htim = nullptr;
        uint32_t channel        = 0;    // TIM_CHANNEL_1 .. TIM_CHANNEL_4
        float period            = 0.0f; // 周期，单位：秒（s）
        float duty_ratio        = 0.0f; // 占空比，范围 0.0f ~ 1.0f
        Callback callback       = nullptr;
        void *owner             = nullptr;
    };

    void init(const Config &config); // 自动启动 PWM 并应用初始周期与占空比

    void start();
    void stop();
    void setPeriod(float period);
    void setDutyRatio(float duty_ratio);
    void startDma(uint32_t *data, uint32_t size);

    void *owner() const;
    TIM_HandleTypeDef *handle() const;
    uint32_t channel() const;
    uint32_t tclk() const;
    float period() const;
    float dutyRatio() const;

    static void handlePulseFinishedCallback(TIM_HandleTypeDef *htim);
};

} // namespace bsp
```

## C++20 使用示例

```cpp
#include "bsp_pwm.hpp"

class Heater {
public:
    void init() {
        pwm_.init(bsp::PwmChannel::Config{
            .htim       = &htim10,
            .channel    = TIM_CHANNEL_1,
            .period     = 0.001f, // 1 kHz
            .duty_ratio = 0.0f,
            .callback   = nullptr,
            .owner      = this,
        });
    }

    void setPower(float ratio) {
        pwm_.setDutyRatio(ratio);
    }

private:
    bsp::PwmChannel pwm_{};
};
```

## 注意事项

- **同一定时器共享 `ARR`**：修改 `setPeriod()` 会更新整个定时器的 `ARR` 寄存器。若同一定时器下挂载了多个 PWM 通道实例，修改周期会同时影响其他通道，请注意规避冲突。
- **DMA 脉冲完成中断**：使用 `startDma()` 并依赖 `HAL_TIM_PWM_PulseFinishedCallback` 时，注意占空比不能设为 `0`，否则不会进入脉冲完成中断。
- **预分频器配置**：默认 `TIM` 的 `Prescaler`（PSC）已在 CubeMX 中配置完成，详情参考工程 `.ioc` 文件；`setPeriod()` 会依据当前 `htim_->Init.Prescaler` 与 `tclk_` 动态计算 `ARR`。
