#pragma once

#include "bsp_usart.hpp"

#include <array>
#include <cstdint>

namespace mod {

/**
 * @brief HC-05 Bluetooth UART transceiver driver using bsp::UsartDevice.
 *
 * Frame format: [0xAA] [data_0 .. data_(N-1)] [0x55]
 */
class Hc05 {
public:
    static constexpr uint8_t kDataSize   = 4;
    static constexpr uint8_t kBufferSize = kDataSize + 2;
    static constexpr uint8_t kFrameHead  = 0xAA;
    static constexpr uint8_t kFrameEnd   = 0x55;

    using RxCallback = void (*)(const std::array<uint8_t, kDataSize>& data, void* user_ctx);

    struct Config {
        UART_HandleTypeDef* usart_handle         = nullptr;
        bsp::UsartDevice::TransferMode tx_mode   = bsp::UsartDevice::TransferMode::Interrupt;
        RxCallback on_rx                         = nullptr;
        void* user_ctx                           = nullptr;
    };

    Hc05()  = default;
    ~Hc05() = default;

    Hc05(const Hc05&)            = delete;
    Hc05& operator=(const Hc05&) = delete;
    Hc05(Hc05&&)                 = delete;
    Hc05& operator=(Hc05&&)      = delete;

    /**
     * @brief Initialize the HC-05 UART link and start DMA+IDLE reception.
     */
    bool init(const Config& config);

    /**
     * @brief Convenience overload initializing with default interrupt TX mode.
     */
    bool init(UART_HandleTypeDef* usart_handle);

    /**
     * @brief Frame and transmit up to kDataSize payload bytes.
     * @param data     Payload buffer pointer.
     * @param data_num Number of bytes to send (1 .. kDataSize).
     * @return true if transmission was started, false on invalid state/args.
     */
    bool sendData(const uint8_t* data, uint8_t data_num);

    [[nodiscard]] const std::array<uint8_t, kDataSize>& recvData() const noexcept { return recv_data_; }
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }
    [[nodiscard]] bool isReady() const noexcept { return initialized_ && usart_.isReady(); }

private:
    static void usartRxCallback(bsp::UsartDevice* dev);
    void onReceive(const uint8_t* buf, uint16_t len);

    bsp::UsartDevice usart_{};
    bsp::UsartDevice::TransferMode tx_mode_ = bsp::UsartDevice::TransferMode::Interrupt;
    std::array<uint8_t, kBufferSize> send_buf_{};
    std::array<uint8_t, kDataSize> recv_data_{};
    RxCallback on_rx_  = nullptr;
    void* user_ctx_    = nullptr;
    bool initialized_  = false;
};

} // namespace mod
