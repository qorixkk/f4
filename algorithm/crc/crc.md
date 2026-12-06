# `crc` — 循环冗余校验（CRC-8 / CRC-16）模块

本模块为纯 C++20 实现（头文件 `crc8.hpp` / `crc16.hpp`，实现文件 `crc8.cpp` / `crc16.cpp`，命名空间 `alg::crc`），提供基于查表法的 8 位与 16 位循环冗余校验（CRC），用于检测通信链路（CAN 板间通信、上位机视觉串口协议等）中的数据位翻转、丢字节或帧错位。

---

## 1. 模块用途与核心原理

循环冗余校验（Cyclic Redundancy Check, CRC）本质上是将待发送的字节流视为二进制多项式，对约定的**生成多项式**做模 2 除法（即无进位异或运算），将所得余数作为校验码附加在帧头或帧尾。接收端使用完全相同的参数重新计算，若结果与报文内携带的校验码不一致，则直接丢弃该帧。

本模块统一采用**字节级 256 项编译期常量查表法**，将每次迭代简化为 1 次异或 + 1 次数组查表，时间复杂度为 `O(N)`，零 RAM 查表开销且天然线程/中断安全，非常适合 STM32 高频通信场景。

### 参数模型对比

| 模块 | 位宽 | 生成多项式 | 位序 | 初始值 | 输入/输出反转 | 结果异或 | 查表方式 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `crc8` | 8 bit | `0x31`（$x^8 + x^5 + x^4 + 1$） | MSB-first（高位优先） | `0x00`（`alg::crc::kStart8`） | 无 | `0x00` | 编译期常量表（256 B Flash，SHT75 参数） |
| `crc16` | 16 bit | `0x8005`（反转表示 `0xA001`） | LSB-first（低位优先） | `0xFFFF`（`alg::crc::kStart16` / `kStartModbus`） | 有（通过右移+反转多项式等价实现） | `0x0000` | C++20 `constexpr` 编译期常量表（512 B Flash） |

### 单字节迭代公式

- **CRC-8（高位优先）**：
  ```text
  crc = sht75_crc_table[byte ^ crc]
  ```
- **CRC-16（低位优先，CRC-16/MODBUS）**：
  ```text
  crc = (crc >> 8) ^ crc_tab16[(crc ^ byte) & 0x00FF]
  ```

---

## 2. 常量与接口说明（`namespace alg::crc`）

### 2.1 `crc8.hpp`

| 名称 | 类型 | 说明 |
| :--- | :--- | :--- |
| `kStart8` | `inline constexpr uint8_t`（`0x00`） | CRC-8 初始值 |
| `uint8_t crc8(const uint8_t *input_str, uint16_t num_bytes)` | 函数 | 计算整段缓冲区 `num_bytes` 字节的 CRC-8；若 `input_str == nullptr` 则返回 `kStart8` |
| `uint8_t updateCrc8(uint8_t crc, uint8_t val)` | 函数 | 逐字节增量更新 CRC-8，适合流式解析 |

### 2.2 `crc16.hpp`

| 名称 | 类型 | 说明 |
| :--- | :--- | :--- |
| `kStart16` | `inline constexpr uint16_t`（`0xFFFF`） | CRC-16 初始值 |
| `kStartModbus` | `inline constexpr uint16_t`（`0xFFFF`） | Modbus CRC-16 初始值（与 `kStart16` 一致） |
| `kPoly16` | `inline constexpr uint16_t`（`0xA001`） | 反转生成多项式（`0x8005` 按位反转） |
| `uint16_t crc16(const uint8_t *input_str, uint16_t num_bytes)` | 函数 | 计算整段缓冲区的 16 位 CRC（初始值 `kStart16`） |
| `uint16_t crcModbus(const uint8_t *input_str, uint16_t num_bytes)` | 函数 | 计算 Modbus CRC-16（初始值 `kStartModbus`） |
| `uint16_t updateCrc16(uint16_t crc, uint8_t c)` | 函数 | 逐字节增量更新 16 位 CRC |
| `void initCrc16Tab()` | 函数 | 空操作（C++20 查表已于编译期生成，仅保留语义兼容） |

---

## 3. C++20 使用示例

### 3.1 CAN 板间通信整包 CRC-8 校验

```cpp
#include "crc8.hpp"

// 发送端：对负载数据计算 CRC-8 并填入帧尾
uint8_t tx_payload[16]{};
const uint8_t tx_crc = alg::crc::crc8(tx_payload, sizeof(tx_payload));

// 接收端：重新计算并与收到的校验字节比对
const uint8_t rx_crc = alg::crc::crc8(rx_payload, rx_len);
if (rx_crc == recv_crc_byte)
{
    // 校验通过，拷贝有效数据
}
```

### 3.2 上位机视觉协议“帧头 CRC-8 + 整帧 CRC-16”

```cpp
#include "crc8.hpp"
#include "crc16.hpp"

void packVisionFrame(uint8_t *tx_buf, uint16_t payload_len)
{
    // 1. 对帧头前 3 字节计算 CRC-8，写入 tx_buf[3]
    tx_buf[3] = alg::crc::crc8(&tx_buf[0], 3);

    // 2. 对帧头 + 负载整段数据计算 CRC-16，小端写入帧尾 2 字节
    const uint16_t frame_body_len = static_cast<uint16_t>(4U + payload_len);
    const uint16_t checksum = alg::crc::crc16(&tx_buf[0], frame_body_len);
    tx_buf[frame_body_len]     = static_cast<uint8_t>(checksum & 0x00FFU);
    tx_buf[frame_body_len + 1] = static_cast<uint8_t>((checksum >> 8U) & 0x00FFU);
}
```

### 3.3 串口流式接收逐字节计算

```cpp
uint16_t crc = alg::crc::kStart16;
for (uint16_t i = 0; i < len; ++i)
{
    crc = alg::crc::updateCrc16(crc, rx_stream[i]);
}
```

---

## 4. 注意事项与常见坑点

1. **天然线程/中断安全**：CRC-8 与 CRC-16 查表均已在编译期生成并存放在只读常量区，无需运行前初始化，多任务与中断可安全并发调用。
2. **注意与大疆裁判系统（Referee）CRC 协议的区别**：本模块的 `crc8` 初始值为 `0x00`、多项式 `0x31`（MSB-first）；`crc16` 初始值为 `0xFFFF`、多项式 `0xA001`（CRC-16/MODBUS）。若对接大疆裁判系统（常见为 CRC-8/MAXIM 初始值 `0xFF`、CRC-16/CCITT 初始值 `0xFFFF` 多项式 `0x8408`），**不能直接混用**，需核对双方多项式、初始值与反转方式完全一致。
3. **16 位校验码的字节序**：`crc16()` 返回 `uint16_t`，收发双方必须约定好发送端按小端（低字节在前）还是大端（高字节在前）填入报文。
4. **长度参数上限**：`num_bytes` 类型为 `uint16_t`，单次校验最大长度为 `65535` 字节；若需校验更长数据，可分段配合 `updateCrc8` / `updateCrc16` 使用。
