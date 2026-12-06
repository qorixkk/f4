#include "bsp_usb.hpp"

#include "bsp_log.h"
#include "bsp_dwt.h"

namespace bsp {

uint8_t* UsbVcp::s_rx_buffer_ = nullptr;

uint8_t* UsbVcp::init(const Config& config)
{
    s_rx_buffer_ = CDCInitRxbufferNcallback(config.tx_cbk, config.rx_cbk);
    LOGINFO("USB init success");
    return s_rx_buffer_;
}

uint8_t UsbVcp::transmit(uint8_t* buffer, uint16_t len)
{
    return CDC_Transmit_FS(buffer, len);
}

uint8_t UsbVcp::transmit(const uint8_t* buffer, uint16_t len)
{
    return CDC_Transmit_FS(const_cast<uint8_t*>(buffer), len);
}

} // namespace bsp
