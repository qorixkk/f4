# bsp_spi

> 预计后续增加软件模拟 SPI 支持。

## 文件组成

- `bsp/spi/bsp_spi.hpp`：`bsp::SpiDevice` 类、`TxRxMode` 枚举与 `Config` 结构体定义。
- `bsp/spi/bsp_spi.cpp`：静态从机注册表、总线忙闲状态同步、软件 CS 片选管理与 `extern "C"` HAL 回调分发。

## 设计特性

- **零动态内存分配**：`bsp::SpiDevice` 禁用拷贝与移动，推荐作为模块成员变量或静态对象定义，通过 `init(const Config&)` 登记到静态注册表 `instances_`（最大支持 `kMaxSlaves = 4` 个从机，覆盖 `kBusCount = 2` 条总线 `SPI1` / `SPI2`）。
- **软件片选（CS）自动管理**：
  - 发起传输前自动拉低 `cs_port_` / `cs_pin_`；
  - `TxRxMode::Block` 模式下传输结束后立即拉高 CS；
  - `TxRxMode::It` / `TxRxMode::Dma` 模式下，在接收/收发完成中断 `handleRxCpltCallback()` 中自动拉高对应从机的 CS 并释放总线标志，随后调用 `callback_`。
- **总线空闲同步**：`SPI1` 与 `SPI2` 各维护一个 `volatile uint8_t` 空闲标志 `bus_idle_[kBusCount]`，`transRecv()` 会在发起新传输前等待对应总线空闲。
- **`extern "C"` HAL 回调分发**：`bsp_spi.cpp` 重写了 `HAL_SPI_RxCpltCallback` 与 `HAL_SPI_TxRxCpltCallback`，统一分发到 `bsp::SpiDevice::handleRxCpltCallback(hspi)`，通过匹配 `spi_handle_` 且当前 CS 处于低电平（正在通信）的从机实例完成片选拉高与上层回调。

## 类定义与接口

```cpp
namespace bsp {

class SpiDevice {
public:
    static constexpr std::size_t kBusCount  = 2;
    static constexpr std::size_t kMaxSlaves = 4;

    enum class TxRxMode : uint8_t {
        Block = 0, // 阻塞收发（超时 1000 ms）
        It,        // 中断收发
        Dma,       // DMA 收发
    };

    using Callback = void (*)(SpiDevice *);

    struct Config {
        SPI_HandleTypeDef *spi_handle = nullptr; // 目前支持 SPI1 / SPI2
        GPIO_TypeDef *cs_port         = nullptr; // CS 引脚端口（如 GPIOA、GPIOB 或 CubeMX 标签宏）
        uint16_t cs_pin               = 0;       // CS 引脚号（如 GPIO_PIN_4 或 CubeMX 标签宏）
        TxRxMode work_mode            = TxRxMode::Block;
        Callback callback             = nullptr;
        void *owner                   = nullptr;
    };

    void init(const Config &config);

    void transmit(uint8_t *data, uint8_t len);
    void receive(uint8_t *data, uint8_t len);
    void transRecv(uint8_t *rx_data, uint8_t *tx_data, uint8_t len);
    void setMode(TxRxMode mode);

    void *owner() const;
    SPI_HandleTypeDef *handle() const;
    TxRxMode mode() const;
    uint8_t *rxBuffer() const;
    uint8_t rxSize() const;
    uint8_t csState() const;

    static void handleRxCpltCallback(SPI_HandleTypeDef *hspi);
};

} // namespace bsp
```

## C++20 使用示例

```cpp
#include "bsp_spi.hpp"

class Bmi088Accel {
public:
    void init() {
        spi_.init(bsp::SpiDevice::Config{
            .spi_handle = &hspi1,
            .cs_port    = CS1_ACCEL_GPIO_Port,
            .cs_pin     = CS1_ACCEL_Pin,
            .work_mode  = bsp::SpiDevice::TxRxMode::Block,
            .callback   = &Bmi088Accel::onSpiDone,
            .owner      = this,
        });
    }

    uint8_t readReg(uint8_t reg) {
        uint8_t tx[2] = {static_cast<uint8_t>(reg | 0x80u), 0x00u};
        uint8_t rx[2]{};
        spi_.transRecv(rx, tx, sizeof(tx));
        return rx[1];
    }

private:
    static void onSpiDone(bsp::SpiDevice *dev) {
        auto *self = static_cast<Bmi088Accel *>(dev->owner());
        (void)self;
    }

    bsp::SpiDevice spi_{};
};
```

## 注意事项

- `Config::cs_port`（如 `GPIOA`、`GPIOB`）和 `Config::cs_pin`（如 `GPIO_PIN_1`、`GPIO_PIN_2`）均为 HAL 库内建宏；若在 CubeMX 中为引脚分配了 User Label，直接填入对应的 `<Label>_GPIO_Port` 与 `<Label>_Pin` 即可。
- **DMA 配置要求**：若未在 CubeMX 中为对应 SPI 外设分配 DMA 通道，请勿使用 `TxRxMode::Dma`（后续计划增加检查 `hspi->hdmatx` / `hdmarx` 为空时自动降级为 `TxRxMode::It` 并输出 warning 日志）。
- **单向 `transmit()` 与中断/DMA 模式**：`bsp_spi.cpp` 当前仅重写了 `HAL_SPI_RxCpltCallback` 与 `HAL_SPI_TxRxCpltCallback`（未重写 `HAL_SPI_TxCpltCallback`），在 `It`/`Dma` 模式下进行需要自动释放 CS 的交互时，推荐使用 `transRecv()` 或 `receive()`。
