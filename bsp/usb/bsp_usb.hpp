#pragma once

#include <cstdint>

extern "C" {
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_conf.h"
#include "usbd_desc.h"
#include "usbd_cdc_if.h"
}

namespace bsp {

/**
 * @brief Singleton USB Virtual COM Port (CDC) BSP wrapper around usbd_cdc_if.
 *
 * Note: Full-Speed USB single packet max payload is 64 bytes; RX buffer size is 2048 bytes.
 */
class UsbVcp {
public:
    using Callback = USBCallback; // void (*)(uint16_t)

    struct Config {
        Callback tx_cbk = nullptr;
        Callback rx_cbk = nullptr;
    };

    UsbVcp() = delete;

    /**
     * @brief Register TX/RX callbacks with the USB CDC interface and return the RX buffer pointer.
     */
    static uint8_t* init(const Config& config);

    /**
     * @brief Transmit data over USB CDC FS endpoint.
     * @return USBD_OK, USBD_BUSY, or USBD_FAIL.
     */
    static uint8_t transmit(uint8_t* buffer, uint16_t len);
    static uint8_t transmit(const uint8_t* buffer, uint16_t len);

    /**
     * @brief Get the USB CDC RX buffer pointer returned during init().
     */
    [[nodiscard]] static uint8_t* rxBuffer() noexcept { return s_rx_buffer_; }

private:
    static uint8_t* s_rx_buffer_;
};

} // namespace bsp
