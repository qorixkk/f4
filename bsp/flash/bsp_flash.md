# bsp_flash

## 文件组成

- `bsp/flash/bsp_flash.hpp`：`bsp::Flash` 静态工具类及 STM32F4 扇区基地址常量定义。
- `bsp/flash/bsp_flash.cpp`：扇区擦除、32 位字写入、读取与地址到扇区号映射实现。

## 设计说明

`bsp::Flash` 为纯静态工具类（`Flash() = delete`），无动态内存分配，封装了 STM32F4 片内 Flash 的解锁/加锁、扇区擦除（`FLASH_VOLTAGE_RANGE_3`，即 2.7 V ~ 3.6 V 下 32 位并行编程）与按字（`uint32_t`）读写操作，常用于保存 IMU 零偏校准数据或掉电参数。

## 类定义与扇区地址常量

```cpp
namespace bsp {

class Flash {
public:
    static constexpr uint32_t kSector0  = 0x08000000u; // 16 KB
    static constexpr uint32_t kSector1  = 0x08004000u; // 16 KB
    static constexpr uint32_t kSector2  = 0x08008000u; // 16 KB
    static constexpr uint32_t kSector3  = 0x0800C000u; // 16 KB
    static constexpr uint32_t kSector4  = 0x08010000u; // 64 KB
    static constexpr uint32_t kSector5  = 0x08020000u; // 128 KB
    static constexpr uint32_t kSector6  = 0x08040000u; // 128 KB
    static constexpr uint32_t kSector7  = 0x08060000u; // 128 KB
    static constexpr uint32_t kSector8  = 0x08080000u; // 128 KB
    static constexpr uint32_t kSector9  = 0x080A0000u; // 128 KB
    static constexpr uint32_t kSector10 = 0x080C0000u; // 128 KB
    static constexpr uint32_t kSector11 = 0x080E0000u; // 128 KB
    static constexpr uint32_t kEndAddr  = 0x08100000u; // 1 MB Flash 末尾
    // 同时定义了 Bank2 kSector12..kSector23（0x08100000u..0x081E0000u）

    Flash() = delete;

    static void erase(uint32_t address, uint16_t sector_count) noexcept;
    static bool writeSingle(uint32_t start_address, const uint32_t *buf, uint32_t len) noexcept;
    static bool writeMulti(uint32_t start_address, uint32_t end_address, const uint32_t *buf, uint32_t len) noexcept;
    static void read(uint32_t address, uint32_t *buf, uint32_t len) noexcept;
    static constexpr uint32_t getNextAddress(uint32_t address) noexcept;
    static uint32_t getSector(uint32_t address) noexcept;
};

} // namespace bsp
```

### 接口说明

- `erase(address, sector_count)`：从 `address` 所在扇区开始擦除连续 `sector_count` 个扇区（内部自动解锁并重新上锁）。
- `writeSingle(start_address, buf, len)`：向单个扇区内连续写入 `len` 个 32 位字（`uint32_t`），写入边界由 `getNextAddress(start_address)` 自动确定；成功返回 `true`，失败自动上锁并返回 `false`。
- `writeMulti(start_address, end_address, buf, len)`：在 `[start_address, end_address]` 范围内跨扇区写入 `len` 个 32 位字。
- `read(address, buf, len)`：从 `address` 读取 `len` 个 32 位字到 `buf`（内部通过 `std::memcpy` 实现）。
- `getNextAddress(address)`：`constexpr` 函数，返回 `address` 所在扇区的下一个扇区起始地址（超出 Sector 11 返回 `kEndAddr`）。
- `getSector(address)`：将 Flash 地址映射为 HAL 宏 `FLASH_SECTOR_0` ~ `FLASH_SECTOR_11`。

## C++20 使用示例

```cpp
#include "bsp_flash.hpp"

struct CalibData {
    uint32_t magic;
    float gyro_offset[3];
};
static_assert(sizeof(CalibData) % sizeof(uint32_t) == 0);

constexpr uint32_t kCalibAddr = bsp::Flash::kSector11;

bool SaveCalibration(const CalibData &data) {
    constexpr uint32_t kWordCount = sizeof(CalibData) / sizeof(uint32_t);
    bsp::Flash::erase(kCalibAddr, 1);
    return bsp::Flash::writeSingle(
        kCalibAddr,
        reinterpret_cast<const uint32_t *>(&data),
        kWordCount);
}

void LoadCalibration(CalibData &data) {
    constexpr uint32_t kWordCount = sizeof(CalibData) / sizeof(uint32_t);
    bsp::Flash::read(
        kCalibAddr,
        reinterpret_cast<uint32_t *>(&data),
        kWordCount);
}
```

## 注意事项

- **先擦后写**：Flash 编程只能将位从 `1` 改为 `0`，写入前必须确保目标扇区已通过 `erase()` 擦除。
- **避免覆盖固件代码**：STM32F407IG 共有 1 MB Flash（Sector 0 ~ Sector 11），建议将用户参数存放在末尾未使用的扇区（如 `kSector11`，`0x080E0000`），并确认链接脚本与固件体积不会与之重叠。
- `len` 的单位是 **32 位字（word，4 字节）** 而非字节，写入地址需 4 字节对齐。
- 擦除 128 KB 扇区耗时可达数百毫秒且期间会阻塞总线取指，切勿在高频控制任务运行期间随意擦写 Flash。
