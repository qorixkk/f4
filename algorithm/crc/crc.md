# `crc` — 循环冗余校验（CRC-8 / CRC-16）模块

本模块提供基于查表法的 8 位与 16 位循环冗余校验（CRC）实现，包含 `crc8.h/.c` 与 `crc16.h/.c`，用于检测通信链路（CAN 板间通信、上位机视觉串口协议等）中的数据位翻转、丢字节或帧错位。

---

## 1. 模块用途与核心原理

循环冗余校验（Cyclic Redundancy Check, CRC）本质上是将待发送的字节流视为二进制多项式，对约定的**生成多项式**做模 2 除法（即无进位异或运算），将所得余数作为校验码附加在帧头或帧尾。接收端使用完全相同的参数重新计算，若结果与报文内携带的校验码不一致，则直接丢弃该帧。

直接按位运算每字节需要 8 次循环与分支判断；本模块统一采用**字节级 256 项查表法**，将每次迭代简化为 1 次异或 + 1 次数组查表，时间复杂度为 `O(N)`，非常适合 STM32 高频通信场景。

### 参数模型对比

| 模块 | 位宽 | 生成多项式 | 位序 | 初始值 | 输入/输出反转 | 结果异或 | 查表方式 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `crc8` | 8 bit | `0x31`（$x^8 + x^5 + x^4 + 1$） | MSB-first（高位优先） | `0x00`（`CRC_START_8`） | 无 | `0x00` | 静态常量表（256 B，SHT75 参数） |
| `crc16` | 16 bit | `0x8005`（反转表示 `0xA001`） | LSB-first（低位优先） | `0xFFFF`（`CRC_START_16` / `CRC_START_MODBUS`） | 有（通过右移+反转多项式等价实现） | `0x0000` | 运行时懒加载生成（512 B RAM） |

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

## 2. 关键宏与接口说明

### 2.1 `crc8.h`

| 名称 | 类型 | 说明 |
| :--- | :--- | :--- |
| `CRC_START_8` | 宏（`0x00`） | CRC-8 初始值 |
| `uint8_t crc_8(const uint8_t *input_str, uint16_t num_bytes)` | 函数 | 计算整段缓冲区 `num_bytes` 字节的 CRC-8；若 `input_str == NULL` 则返回 `CRC_START_8` |
| `uint8_t update_crc_8(uint8_t crc, uint8_t val)` | 函数 | 逐字节增量更新 CRC-8，适合流式解析 |

### 2.2 `crc16.h`

| 名称 | 类型 | 说明 |
| :--- | :--- | :--- |
| `CRC_START_16` | 宏（`0xFFFF`） | CRC-16 初始值 |
| `CRC_START_MODBUS` | 宏（`0xFFFF`） | Modbus CRC-16 初始值（当前与 `CRC_START_16` 相同） |
| `CRC_POLY_16` | 宏（`0xA001`） | 反转生成多项式（`0x8005` 按位反转） |
| `void init_crc16_tab(void)` | 函数 | 在 RAM 中生成 256 项 `crc_tab16` 查表数组 |
| `uint16_t crc_16(const uint8_t *input_str, uint16_t num_bytes)` | 函数 | 计算整段缓冲区的 16 位 CRC（首次调用会自动执行 `init_crc16_tab()`） |
| `uint16_t crc_modbus(const uint8_t *input_str, uint16_t num_bytes)` | 函数 | 计算 Modbus CRC-16（当前初始值与 `crc_16` 一致，结果相同） |
| `uint16_t update_crc_16(uint16_t crc, uint8_t c)` | 函数 | 逐字节增量更新 16 位 CRC |

---

## 3. 工程中的典型用法示例

### 3.1 CAN 板间通信整包 CRC-8 校验（参考 `modules/can_comm/can_comm.c`）

```c
#include "crc8.h"

// 发送端：对负载数据计算 CRC-8 并填入帧尾
uint8_t tx_payload[16];
uint8_t tx_crc = crc_8(tx_payload, sizeof(tx_payload));

// 接收端：重新计算并与收到的校验字节比对
uint8_t rx_crc = crc_8(rx_payload, rx_len);
if (rx_crc == recv_crc_byte)
{
    // 校验通过，拷贝有效数据
}
```

### 3.2 上位机视觉协议“帧头 CRC-8 + 整帧 CRC-16”（参考 `modules/master_machine/seasky_protocol.c`）

```c
#include "crc8.h"
#include "crc16.h"

void Pack_Vision_Frame(uint8_t *tx_buf, uint16_t payload_len)
{
    // 1. 对帧头前 3 字节（帧头标识 + 长度等）计算 CRC-8，写入 tx_buf[3]
    tx_buf[3] = crc_8(&tx_buf[0], 3);

    // 2. 对帧头 + 负载整段数据计算 CRC-16，小端写入帧尾 2 字节
    uint16_t frame_body_len = 4 + payload_len;
    uint16_t crc16 = crc_16(&tx_buf[0], frame_body_len);
    tx_buf[frame_body_len]     = (uint8_t)(crc16 & 0x00FF);
    tx_buf[frame_body_len + 1] = (uint8_t)((crc16 >> 8) & 0x00FF);
}
```

### 3.3 串口流式接收逐字节计算

```c
uint16_t crc = CRC_START_16;
for (uint16_t i = 0; i < len; i++)
{
    crc = update_crc_16(crc, rx_stream[i]);
}
```

---

## 4. 注意事项与常见坑点

1. **多任务/中断并发下请主动初始化 CRC-16 查表**：`crc_16()` / `crc_modbus()` / `update_crc_16()` 采用懒加载标志 `crc_tab16_init`，该初始化过程**不是线程/中断安全的**。若中断和 FreeRTOS 任务都可能调用 CRC-16，请在系统初始化阶段（开启调度器前）显式调用一次 `init_crc16_tab()`。
2. **注意与大疆裁判系统（Referee）CRC 协议的区别**：本模块的 `crc8` 初始值为 `0x00`、多项式 `0x31`（MSB-first）；`crc16` 初始值为 `0xFFFF`、多项式 `0xA001`（CRC-16/MODBUS）。若对接大疆裁判系统（常见为 CRC-8/MAXIM 初始值 `0xFF`、CRC-16/CCITT 初始值 `0xFFFF` 多项式 `0x8408`），**不能直接混用**，需核对双方多项式、初始值与反转方式完全一致。
3. **16 位校验码的字节序**：`crc_16()` 返回 `uint16_t`，收发双方必须约定好发送端按小端（低字节在前）还是大端（高字节在前）填入报文。
4. **长度参数上限**：`num_bytes` 类型为 `uint16_t`，单次校验最大长度为 `65535` 字节；若需校验更长数据，可分段配合 `update_crc_8` / `update_crc_16` 使用。
