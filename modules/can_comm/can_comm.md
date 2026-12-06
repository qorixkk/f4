# CanComm（CAN 多机通信模块）

`modules/can_comm/can_comm.hpp` / `can_comm.cpp` 提供基于 `bsp::CanDevice` 与 `mod::Daemon` 的 CAN 板间多帧通信封装，定义在 `namespace mod` 下的 `mod::CanComm` 类中。

## 重要提醒

如果传输过程中出现多次丢包或长度校验不通过（尤其是传输长度较大时），请开启 CAN 的 Auto Retransmission，并尝试修改 `mod::CanComm` 实例的发送和接收 ID（以提高在总线仲裁中的优先级）。

## 总览与封装说明

`mod::CanComm` 用于双板/多板 CAN 通信。上层无需关心拆包、组包与校验细节，**只需在配置中传入待发送/接收结构体的字节长度**（通过 `sizeof()` 获取）即可。

- 单次逻辑帧最大有效载荷默认为 `mod::CanComm::kMaxBuffSize`（`60` 字节），包含帧头、长度、CRC8 校验和帧尾后最大原始缓冲为 `kMaxRawBuffSize`（`64` 字节）。
- 内部自动完成 8 字节 bxCAN 帧分片发送、接收重组、CRC8 校验以及基于 `mod::Daemon` 的离线检测。
- 支持零动态内存分配：可直接作为成员变量调用 `init()`，也可通过 `registerInstance()` 从静态池（容量 `kMaxCount = 4`）分配。
- 注意 CAN 总线负载与发送频率，避免总线拥塞。

## 代码结构

- `can_comm.hpp`：定义 `mod::CanComm` 类、配置结构体 `Config`、协议常量及类型安全访问模板 `getAs<T>()`。
- `can_comm.cpp`：实现 CAN 分片发送、中断接收状态机 `rxCallback()`、缓冲区复位 `resetRx()` 与离线回调 `lostCallback()`。

## 外部接口

```cpp
namespace mod {

class CanComm {
public:
    static constexpr std::size_t kMaxCount   = 4;
    static constexpr uint8_t kMaxBuffSize    = 60;
    static constexpr uint8_t kHeader         = 's'; // 0x73
    static constexpr uint8_t kTail           = 'e'; // 0x65
    static constexpr uint8_t kOffsetBytes    = 4;
    static constexpr uint8_t kMaxRawBuffSize = kMaxBuffSize + kOffsetBytes;

    struct Config {
        bsp::CanDevice::Config can_config{};
        uint8_t send_data_len = 0;
        uint8_t recv_data_len = 0;
        uint16_t daemon_count = 100;
    };

    bool init(const Config& config);
    static CanComm* registerInstance(const Config& config);

    void send(const uint8_t* data);

    [[nodiscard]] void* get() noexcept;
    template <typename T>
    [[nodiscard]] const T* getAs() noexcept;

    [[nodiscard]] const uint8_t* data() const noexcept;
    [[nodiscard]] bool isOnline() const noexcept;
    [[nodiscard]] bool isUpdated() const noexcept;
    [[nodiscard]] bool isInitialized() const noexcept;
    [[nodiscard]] uint8_t sendDataLen() const noexcept;
    [[nodiscard]] uint8_t recvDataLen() const noexcept;
};

} // namespace mod
```

### 关键说明

1. **结构体字节对齐**：跨板传输的结构体必须使用 `#pragma pack(1)` 与 `#pragma pack()` 包裹，避免编译器 padding 导致结构体长度不一致。
2. **类型安全获取**：推荐使用 `getAs<T>()` 获取解包后的接收数据指针，内部带 `static_assert(sizeof(T) <= kMaxBuffSize)` 编译期检查，并在读取时自动清除更新标志；若只需只读查看而不清除标志，可使用 `data()` 配合 `isUpdated()`。

## 使用范例（C++20）

```cpp
#include "can_comm.hpp"

#pragma pack(1)
struct RecvPacket {
    float aa;
    float bb;
    float cc;
    uint16_t dd;
};
#pragma pack()

// 1. 配置并注册实例（也可将 mod::CanComm 作为成员变量并调用 comm.init(cfg)）
mod::CanComm::Config cfg{
    .can_config = {
        .can_handle = &hcan1,
        .tx_id      = 0x02,
        .rx_id      = 0x03,
    },
    .send_data_len = sizeof(float),
    .recv_data_len = sizeof(RecvPacket),
    .daemon_count  = 100,
};
mod::CanComm *comm = mod::CanComm::registerInstance(cfg);

// 2. 发送数据
float tx_val = 114.514f;
comm->send(reinterpret_cast<const uint8_t *>(&tx_val));

// 3. 接收数据（类型安全方式）
if (comm->isOnline() && comm->isUpdated()) {
    const auto *pkt = comm->getAs<RecvPacket>();
    // 使用 pkt->aa, pkt->bb ...
}
```

## 通信协议与接收解析流程

`mod::CanComm` 的逻辑帧格式如下：

| 帧头 | 数据长度 | 数据载荷 | CRC8 校验 | 帧尾 |
|---|---|---|---|---|
| `'s'` (`0x73`) | `0 ~ 255` | 最大 `60` 字节（`kMaxBuffSize`） | `crc8(payload, data_len)` | `'e'` (`0x65`) |
| 1 byte | 1 byte | n byte | 1 byte | 1 byte |

接收解析流程图如下：

![CANComm 接收流程图](../../.assets/CANcomm.png)
