# bsp_gpio

可以作为普通数字 IO 接口使用，也可以处理 EXTI 外部中断。

![image-20230202151939109](../../.assets/image-20230202151939109.png)

![img](../../.assets/00937839b59a4c039ee8ecb8a5136e3c.png)

## 文件组成

- `bsp/gpio/bsp_gpio.hpp`：`bsp::GpioPin` 类、`ExtiMode` 枚举与 `Config` 结构体定义。
- `bsp/gpio/bsp_gpio.cpp`：静态注册表、GPIO 读写实现与 `extern "C"` EXTI 中断回调分发。

## 设计特性

- **零动态内存分配**：`bsp::GpioPin` 禁用拷贝与移动，直接作为模块成员变量或静态对象定义，通过 `init(const Config&)` 注册至类内静态数组 `instances_`（最大容量 `kMaxDevices = 10`）。
- **重复初始化安全**：对同一 `GpioPin` 实例重复调用 `init()` 会更新其成员配置而不会重复占用注册表槽位。
- **`extern "C"` EXTI 中断分发**：`bsp_gpio.cpp` 重写 `HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)`，调用 `bsp::GpioPin::handleExtiCallback(GPIO_Pin)` 遍历静态注册表并匹配 `pin_`，触发对应实例的 `callback_(gpio)`。

## 类定义与接口

```cpp
namespace bsp {

class GpioPin {
public:
    static constexpr std::size_t kMaxDevices = 10;

    enum class ExtiMode : uint8_t {
        Rising = 0,
        Falling,
        RisingFalling,
        None,
    };

    using Callback = void (*)(GpioPin *);

    struct Config {
        GPIO_TypeDef *port      = nullptr;
        uint16_t pin            = 0;
        GPIO_PinState pin_state = GPIO_PIN_RESET;
        ExtiMode exti_mode      = ExtiMode::None; // 注意与 CubeMX 中的触发边沿配置一致
        Callback callback       = nullptr;        // EXTI 中断回调函数
        void *owner             = nullptr;        // 所属模块对象指针
    };

    void init(const Config &config);

    void set() const;
    void reset() const;
    void toggle() const;
    GPIO_PinState read() const;

    void *owner() const;
    GPIO_TypeDef *port() const;
    uint16_t pin() const;
    ExtiMode extiMode() const;
    GPIO_PinState pinState() const;

    static void handleExtiCallback(uint16_t gpio_pin);
};

} // namespace bsp
```

## C++20 使用示例

```cpp
#include "bsp_gpio.hpp"

class LimitSwitch {
public:
    void init() {
        pin_.init(bsp::GpioPin::Config{
            .port      = GPIOG,
            .pin       = GPIO_PIN_6,
            .pin_state = GPIO_PIN_RESET,
            .exti_mode = bsp::GpioPin::ExtiMode::Falling, // 注意与 CubeMX 配置一致
            .callback  = &LimitSwitch::onTrigger,
            .owner     = this,
        });
    }

    bool isHigh() const { return pin_.read() == GPIO_PIN_SET; }

private:
    static void onTrigger(bsp::GpioPin *gpio) {
        auto *self = static_cast<LimitSwitch *>(gpio->owner());
        self->triggered_ = true;
    }

    bsp::GpioPin pin_{};
    volatile bool triggered_ = false;
};
```

普通输出引脚示例：

```cpp
bsp::GpioPin led_pin;
led_pin.init(bsp::GpioPin::Config{
    .port = GPIOH,
    .pin  = GPIO_PIN_10,
});
led_pin.set();
led_pin.toggle();
led_pin.reset();
```

## 注意事项

- `Config::exti_mode` 仅用于记录模式信息，实际触发边沿与 NVIC 中断使能仍需在 CubeMX 中完成配置并保持一致。
- STM32 的 EXTI 线按引脚号（`GPIO_PIN_0` ~ `GPIO_PIN_15`）共享，同一引脚号同一时刻只能映射到一个 GPIO 端口；若注册数量超过 `kMaxDevices`（10），`init()` 会进入死循环。
