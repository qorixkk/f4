# EricTool（VOFA+ JustFloat 波形遥测与在线调参）

`modules/erictool/erictool.hpp` / `erictool.cpp` 定义在 `namespace mod` 下的 `mod::EricTool` 类中，基于 `bsp::UsartDevice` 与 `bsp::UsbVcp` 提供：

1. **上行波形绘图（VOFA+ JustFloat）**：最多绑定 `kMaxChannels`（`24`）个 `float` 变量地址，周期调用 `send()` 自动打包 `N × float + frame_tail`（默认 `0x7F800000`，IEEE-754 `+Inf`）发送；
2. **下行在线调参（`name:value#`）**：支持正负号、小数以及单包多条指令（如 `kp:12.5#ki:0.02#`），支持：
   - **自动写入**：配置 `param_ptrs`，匹配到变量名后自动写入目标 `volatile float`；
   - **任务轮询**：调用 `popParam(out_index, out_value)` 原子取出并消费最新指令；
   - **中断回调**：配置 `on_param_cb` 在接收中断上下文即时通知。

## 核心接口

- **头文件**：`#include "erictool.hpp"`
- **关键常量**：
  - `kMaxInstances = 2`（静态池容量）
  - `kMaxChannels = 24`
  - `kMaxNameLen = 64`
  - `kDefaultFrameTail = 0x7F800000U`
- **传输枚举**：`mod::EricTool::Transport::Uart`、`mod::EricTool::Transport::Usb`
- **回调类型**：`using ParamCallback = void (*)(int32_t index, float value);`

```cpp
struct Config {
    Transport transport                    = Transport::Uart;
    UART_HandleTypeDef *usart_handle       = nullptr;
    bsp::UsartDevice::TransferMode tx_mode = bsp::UsartDevice::TransferMode::Dma;
    uint16_t usart_rx_buff_size            = 128;

    uint8_t param_count                    = 0;
    const char *const *param_names         = nullptr;
    volatile float *const *param_ptrs      = nullptr;
    ParamCallback on_param_cb              = nullptr;

    uint32_t frame_tail                    = kDefaultFrameTail;
};
```

常用成员方法：
- `bool init(const Config &config)` / `static EricTool *registerInstance(const Config &config)`
- `bool setChannels(const volatile float *const *channels, uint8_t count)`（运行时可安全重绑）
- `bool send()`（非阻塞，发送忙时直接返回 `false`）
- `bool popParam(int32_t &out_index, float &out_value)`
- `void feedRxBytes(const uint8_t *data, uint16_t len)`
- `int32_t lastParamIndex() const noexcept` / `float lastParamValue() const noexcept` / `bool isInitialized() const noexcept`

## 快速接入示例（C++20 / UART DMA）

```cpp
#include "erictool.hpp"
#include "usart.h"

static mod::EricTool *vofa = nullptr;

// 待观测波形变量
static volatile float dbg_ref = 0.0f;
static volatile float dbg_fdb = 0.0f;
static volatile float dbg_out = 0.0f;

// 待在线调节的参数
static volatile float tune_kp = 8.0f;
static volatile float tune_ki = 0.2f;
static volatile float tune_kd = 0.0f;

static constexpr const char *kParamNames[] = {"kp", "ki", "kd"};
static volatile float *const kParamPtrs[]  = {&tune_kp, &tune_ki, &tune_kd};
static const volatile float *const kChannels[] = {&dbg_ref, &dbg_fdb, &dbg_out};

void debugToolInit() {
    mod::EricTool::Config cfg{
        .transport          = mod::EricTool::Transport::Uart,
        .usart_handle       = &huart1, // 按实际空闲串口修改
        .tx_mode            = bsp::UsartDevice::TransferMode::Dma,
        .usart_rx_buff_size = 128,
        .param_count        = 3,
        .param_names        = kParamNames,
        .param_ptrs         = kParamPtrs, // 收到 "kp:15.5#" 自动写入 tune_kp
        .on_param_cb        = nullptr,
        .frame_tail         = mod::EricTool::kDefaultFrameTail,
    };
    vofa = mod::EricTool::registerInstance(cfg);
    if (vofa != nullptr) {
        vofa->setChannels(kChannels, 3);
    }
}

// 在 1~5 ms 周期任务中调用
void debugToolTask() {
    if (vofa != nullptr) {
        vofa->send();
    }
}
```

## 注意事项

- **串口/USB 互斥**：若 `robot_def.hpp` 已开启 `VISION_USE_VCP`（USB 分配给视觉上位机），调参请改用空闲 UART。
- **USB 单包上限**：F407 USB Full-Speed 单包最大 64 字节，走 USB 时建议通道数 `<= 15`（`15 * 4 + 4 = 64 B`）。
- **VOFA+ 上位机设置**：数据引擎选 `JustFloat`，控件发送格式设为 `kp:%.3f#` 即可直接拖动滑块改参。
