/**
 * @file bsp_usb.cpp
 * @brief BSP 层 USB 虚拟串口（CDC VCP）驱动封装实现。
 */

#include "bsp_usb.hpp"

#include "bsp_log.h"
#include "bsp_dwt.h"

namespace bsp {

/// USB CDC 底层驱动返回的接收缓冲区指针
uint8_t* UsbVcp::s_rx_buffer_ = nullptr;

/**
 * @brief 初始化 USB CDC 虚拟串口并注册收发回调函数。
 * @param config USB 配置参数（包含发送完成回调 tx_cbk 与接收完成回调 rx_cbk）。
 * @return USB CDC 内部接收缓冲区首地址。
 */
uint8_t* UsbVcp::init(const Config& config)
{
    s_rx_buffer_ = CDCInitRxbufferNcallback(config.tx_cbk, config.rx_cbk);
    LOGINFO("USB init success");
    return s_rx_buffer_;
}

/**
 * @brief 通过 USB 全速 CDC 端点发送数据。
 * @param buffer 待发送数据缓冲区指针。
 * @param len 发送字节数。
 * @return USBD 状态码（USBD_OK / USBD_BUSY / USBD_FAIL）。
 */
uint8_t UsbVcp::transmit(uint8_t* buffer, uint16_t len)
{
    return CDC_Transmit_FS(buffer, len);
}

/**
 * @brief 通过 USB 全速 CDC 端点发送只读数据（兼容底层非 const 签名）。
 * @param buffer 只读待发送数据缓冲区指针。
 * @param len 发送字节数。
 * @return USBD 状态码（USBD_OK / USBD_BUSY / USBD_FAIL）。
 */
uint8_t UsbVcp::transmit(const uint8_t* buffer, uint16_t len)
{
    return CDC_Transmit_FS(const_cast<uint8_t*>(buffer), len);
}

} // namespace bsp
