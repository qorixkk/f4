# bsp_usb

目前仅支持 USB Full-Speed 虚拟串口（VCP / CDC）通信，暂未封装其他 USB 设备类。

> **底层 CubeMX 生成文件修改提示**：为了支持发送完成与接收完成回调，工程对 CubeMX 生成的 `USB_DEVICE` 相关 4 个 `usbd_*.h` 头文件及 `usbd_cdc_if.c` 等源文件进行了定制修改（暴露 `USBCallback` 与 `CDCInitRxbufferNcallback`）。重新使用 CubeMX 生成代码时，请注意保留这些改动！

## 文件组成

- `bsp/usb/bsp_usb.hpp`：`bsp::UsbVcp` 单例类与 `Config` 结构体定义。
- `bsp/usb/bsp_usb.cpp`：对 `usbd_cdc_if`（`CDCInitRxbufferNcallback` / `CDC_Transmit_FS`）的 C++20 封装实现。

## 设计说明

- `bsp::UsbVcp` 为纯静态单例类（`UsbVcp() = delete`），无动态内存分配，封装 STM32 USB OTG FS 的 CDC 虚拟串口接口。
- USB Full-Speed 单包最大载荷为 **64 字节**，底层 CDC 接收缓冲区大小为 **2048 字节**。
- `init(const Config&)` 向底层 `usbd_cdc_if` 注册发送完成回调 `tx_cbk` 和接收完成回调 `rx_cbk`（底层由 `extern "C"` USB CDC 中断例程回调），并返回底层 RX 缓冲区指针同时缓存到 `s_rx_buffer_`。

## 类定义与接口

```cpp
namespace bsp {

class UsbVcp {
public:
    using Callback = USBCallback; // void (*)(uint16_t len)

    struct Config {
        Callback tx_cbk = nullptr; // 发送完成回调（ISR 上下文）
        Callback rx_cbk = nullptr; // 接收完成回调（ISR 上下文，参数为本次接收字节数）
    };

    UsbVcp() = delete;

    static uint8_t* init(const Config& config);
    static uint8_t transmit(uint8_t* buffer, uint16_t len);
    static uint8_t transmit(const uint8_t* buffer, uint16_t len);
    [[nodiscard]] static uint8_t* rxBuffer() noexcept;
};

} // namespace bsp
```

### 返回值说明

- `transmit()` 返回 USB 设备库状态码：`USBD_OK`、`USBD_BUSY` 或 `USBD_FAIL`。

## C++20 使用示例

```cpp
#include "bsp_usb.hpp"

static void OnUsbRx(uint16_t len) {
    const uint8_t* buf = bsp::UsbVcp::rxBuffer();
    // 解析收到的 len 字节视觉/上位机数据包...
    (void)buf;
    (void)len;
}

static void OnUsbTxDone(uint16_t len) {
    (void)len;
}

void VisionUsbInit() {
    uint8_t* rx_buf = bsp::UsbVcp::init(bsp::UsbVcp::Config{
        .tx_cbk = &OnUsbTxDone,
        .rx_cbk = &OnUsbRx,
    });
    (void)rx_buf;
}

void SendVisionPacket(const uint8_t* data, uint16_t len) {
    (void)bsp::UsbVcp::transmit(data, len);
}
```

## 注意事项

- `tx_cbk` 与 `rx_cbk` 均在 USB 中断上下文中触发，回调内应尽量轻量（拷贝数据或通过信号量/队列唤醒任务），切勿执行阻塞操作。
- 连续发送数据时，若上一次传输尚未完成，`transmit()` 会返回 `USBD_BUSY`，调用方需结合返回值或 `tx_cbk` 做节流/重发处理。
