# UniComm（硬件无关通用帧协议工具）

`modules/unicomm/unicomm.hpp` / `unicomm.cpp` 定义在 `namespace mod` 下的 `mod::UniComm` 类中，为上层通信提供与底层硬件无关的组帧与解帧工具。

## 设计定位

无论底层使用 CAN、UART、USB 还是 SPI，接收数据落入字节缓冲区后均表现为原始字节流。`mod::UniComm` 专注于对原始缓冲区的帧头查找、可变/定长解析、帧尾校验以及 CRC8/CRC16 校验，使上层模块能够自由定制通信协议，独立于具体硬件外设。

## 帧格式

```text
[header (1B)] [len (1B, 若 variable_length=true)] [payload (N B)] [checksum (0/1/2 B, LE)] [tail (1B, 若 use_tail=true)]
```

## 核心类型与接口

- **头文件**：`#include "unicomm.hpp"`
- **常量**：`kMaxPayloadSize = 128`、`kMaxFrameOverhead = 5`（`header(1) + len(1) + crc16(2) + tail(1)`）

```cpp
namespace mod {

class UniComm {
public:
    enum class ChecksumType : uint8_t {
        None  = 0,
        Crc8  = 1,
        Crc16 = 2,
    };

    struct Config {
        uint8_t header             = 0xA5;
        uint8_t tail               = 0x00;
        bool use_tail              = false;
        bool variable_length       = false;
        uint16_t fixed_payload_len = 0;
        ChecksumType checksum      = ChecksumType::Crc8;
    };

    UniComm() = default;
    explicit UniComm(const Config &config) noexcept;

    void configure(const Config &config) noexcept;
    [[nodiscard]] const Config &config() const noexcept;
    [[nodiscard]] uint16_t frameOverhead() const noexcept;

    [[nodiscard]] uint16_t pack(const uint8_t *payload, uint16_t payload_len,
                                uint8_t *out_buf, uint16_t out_capacity) const noexcept;

    [[nodiscard]] uint16_t unpack(const uint8_t *raw_buf, uint16_t raw_len,
                                  uint8_t *out_payload, uint16_t out_capacity) const noexcept;
};

} // namespace mod
```

## 使用范例（C++20）

```cpp
#include "unicomm.hpp"

mod::UniComm proto(mod::UniComm::Config{
    .header          = 0xA5,
    .tail            = 0x5A,
    .use_tail        = true,
    .variable_length = true,
    .checksum        = mod::UniComm::ChecksumType::Crc16,
});

uint8_t payload[4] = {1, 2, 3, 4};
uint8_t tx_buf[16]{};
uint16_t frame_len = proto.pack(payload, sizeof(payload), tx_buf, sizeof(tx_buf));

uint8_t rx_payload[16]{};
uint16_t rx_len = proto.unpack(tx_buf, frame_len, rx_payload, sizeof(rx_payload));
```

> 后续可逐步将 `can_comm`、`seasky_protocol` 等模块统一迁移至 `mod::UniComm` 协议层之上。
