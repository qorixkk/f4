# `erictool` — VOFA+ JustFloat 波形遥测与在线调参

本模块基于 `MermaidFAR/H7_BSP` 的 `EricTool` 以纯 C11 适配到本工程的 `bsp_usart` / `bsp_usb`，提供：

1. **上行波形绘图（VOFA+ JustFloat）**：最多绑定 24 个 `float` 变量地址，周期调用 `EricToolSend()` 自动打包 `N × float + 0x7F800000` 帧尾发送；
2. **下行在线调参（`name:value#`）**：支持正负号、小数以及单包多条指令（如 `kp:12.5#ki:0.02#`），支持：
   - **自动写入**：配置 `param_ptrs`，匹配到变量名后自动写入目标 `float`；
   - **任务轮询**：调用 `EricToolPopParam()` 原子取出并消费最新指令；
   - **中断回调**：配置 `on_param_cb` 即时通知。

---

## 1. 快速接入示例（UART DMA）

```c
#include "erictool.h"
#include "usart.h"

static EricToolInstance *vofa = NULL;

/* 待观测波形变量 */
static volatile float dbg_ref = 0.0f;
static volatile float dbg_fdb = 0.0f;
static volatile float dbg_out = 0.0f;

/* 待在线调节的参数 */
static volatile float tune_kp = 8.0f;
static volatile float tune_ki = 0.2f;
static volatile float tune_kd = 0.0f;

static const char *const kParamNames[] = {"kp", "ki", "kd"};
static volatile float *const kParamPtrs[] = {&tune_kp, &tune_ki, &tune_kd};
static const volatile float *const kChannels[] = {&dbg_ref, &dbg_fdb, &dbg_out};

void DebugToolInit(void)
{
    EricTool_Init_Config_s cfg = {
        .transport = ERICTOOL_TRANSPORT_UART,
        .usart_handle = &huart1,            /* 按实际空闲串口修改 */
        .usart_tx_mode = USART_TRANSFER_DMA,
        .usart_rx_buff_size = 128,
        .param_count = 3,
        .param_names = kParamNames,
        .param_ptrs = kParamPtrs,           /* 收到 "kp:15.5#" 自动写入 tune_kp */
        .on_param_cb = NULL,
        .frame_tail = 0,                    /* 0 表示默认 0x7F800000 */
    };
    vofa = EricToolRegister(&cfg);
    EricToolSetChannels(vofa, kChannels, 3);
}

/* 在 1~5 ms 周期任务中调用 */
void DebugToolTask(void)
{
    EricToolSend(vofa);
}
```

## 2. 注意事项

- **串口/USB 互斥**：若 `robot_def.h` 已开启 `VISION_USE_VCP`（USB 分配给视觉），调参请改用空闲 UART；
- **USB 单包上限**：F407 USB Full-Speed 单包最大 64 字节，走 USB 时建议通道数 `<= 15`（`15 * 4 + 4 = 64 B`）；
- **VOFA+ 上位机设置**：数据引擎选 `JustFloat`，控件发送格式设为 `kp:%.3f#` 即可直接拖动滑块改参。
