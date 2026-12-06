# bsp_iic

> 预计后续增加软件模拟 I2C 支持。

## 文件组成

- `bsp/iic/bsp_iic.hpp`：`bsp::I2cDevice` 类、`WorkMode` / `MemMode` / `SeqMode` 枚举与 `Config` 结构体定义。
- `bsp/iic/bsp_iic.cpp`：静态从机注册表、阻塞/中断/DMA 序列收发、寄存器读写与 `extern "C"` HAL 回调分发。

## 设计特性

- **零动态内存分配**：`bsp::I2cDevice` 禁用拷贝与移动，推荐作为模块成员变量或静态对象定义，通过 `init(const Config&)` 登记到静态注册表 `instances_`（最大支持 `kMaxSlaves = 8` 个从机，覆盖 `kBusCount = 2` 条 I2C 总线）。
- **自动地址左移**：`Config::dev_address` 传入**7 位原始从机地址（不需要左移）**，`init()` 内部会自动执行 `config.dev_address << 1U` 以适配 HAL 库要求。
- **`extern "C"` HAL 回调分发**：`bsp_iic.cpp` 重写了 `HAL_I2C_MasterRxCpltCallback` 与 `HAL_I2C_MemRxCpltCallback`，统一转发至 `bsp::I2cDevice::handleMasterRxCpltCallback(hi2c)`，按 `handle_` 和 `hi2c->Devaddress` 匹配对应设备并调用其 `callback_`。

## 类定义与接口

```cpp
namespace bsp {

class I2cDevice {
public:
    static constexpr std::size_t kBusCount  = 2;
    static constexpr std::size_t kMaxSlaves = 8;

    enum class WorkMode : uint8_t {
        Block = 0, // 阻塞传输（超时 100 ms）
        It,        // 中断序列传输
        Dma,       // DMA 序列传输
    };

    enum class MemMode : uint8_t {
        Read = 0,
        Write,
    };

    enum class SeqMode : uint8_t {
        Release = 0, // 单次传输后释放总线（I2C_OTHER_AND_LAST_FRAME）
        HoldOn,      // 保持总线占用，产生 Restart 条件（I2C_OTHER_FRAME）
    };

    using Callback = void (*)(I2cDevice *);

    struct Config {
        I2C_HandleTypeDef *handle = nullptr;
        uint8_t dev_address       = 0;               // 7 位从机地址（不要手动左移）
        WorkMode work_mode        = WorkMode::Block;
        Callback callback         = nullptr;
        void *owner               = nullptr;
    };

    void init(const Config &config);

    void setMode(WorkMode mode);
    void transmit(uint8_t *data, uint16_t size, SeqMode seq_mode = SeqMode::Release);
    void receive(uint8_t *data, uint16_t size, SeqMode seq_mode = SeqMode::Release);
    void accessMem(uint16_t mem_addr, uint8_t *data, uint16_t size, MemMode mem_mode, bool mem_8bit = true);

    void *owner() const;
    I2C_HandleTypeDef *handle() const;
    uint8_t devAddress() const; // 返回已左移后的 8 位 HAL 地址
    WorkMode mode() const;
    uint8_t *rxBuffer() const;
    uint16_t rxLen() const;

    static void handleMasterRxCpltCallback(I2C_HandleTypeDef *hi2c);
};

} // namespace bsp
```

## C++20 使用示例

```cpp
#include "bsp_iic.hpp"

class Magnetometer {
public:
    void init() {
        i2c_.init(bsp::I2cDevice::Config{
            .handle      = &hi2c3,
            .dev_address = 0x0E, // 直接填写 7 位地址，切勿左移
            .work_mode   = bsp::I2cDevice::WorkMode::Block,
            .callback    = &Magnetometer::onRxComplete,
            .owner       = this,
        });
    }

    void readData(uint8_t *buf, uint16_t len) {
        // 阻塞读写从机内部 8 位寄存器地址
        i2c_.accessMem(0x03, buf, len, bsp::I2cDevice::MemMode::Read, true);
    }

private:
    static void onRxComplete(bsp::I2cDevice *dev) {
        auto *self = static_cast<Magnetometer *>(dev->owner());
        (void)self;
    }

    bsp::I2cDevice i2c_{};
};
```

## 总线机制详解

关于 I2C 的序列传输、Restart condition 和总线仲裁，请参考：

- https://blog.csdn.net/NeoZng/article/details/128496694
- https://blog.csdn.net/NeoZng/article/details/128486366

使用序列通信（传入 `bsp::I2cDevice::SeqMode::HoldOn`）时，单次通信后不会释放总线，直到后续调用 `transmit()` / `receive()` 时传入 `bsp::I2cDevice::SeqMode::Release`。该功能主要在一条总线上挂载多个主机时使用。

## 注意事项

- **地址不要左移**：`Config::dev_address` 必须填写 7 位地址，切勿自行 `<< 1`。
- **阻塞模式不支持 `HoldOn`**：当 `work_mode == WorkMode::Block` 时，传入 `SeqMode::HoldOn` 会触发死循环断言；序列保持仅适用于 `WorkMode::It` 和 `WorkMode::Dma`。
- **DMA 配置检查**：CubeMX 未为对应 I2C 外设配置 DMA 通道时，请勿使用 `WorkMode::Dma`，否则行为未定义。
- `accessMem()` 当前使用阻塞方式（`HAL_I2C_Mem_Read` / `HAL_I2C_Mem_Write`，超时 100 ms），通过 `mem_8bit` 参数选择 8 位或 16 位寄存器地址宽度。
