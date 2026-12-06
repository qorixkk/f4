#pragma once

#include "bsp_usart.hpp"
#include "bsp_usb.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief EricTool / VOFA+ JustFloat telemetry and online parameter-tuning module.
 *
 * - Uplink (waveform plotting): sends N single-precision floats + 4-byte JustFloat tail
 *   (default 0x7F800000, IEEE-754 +Inf), up to kMaxChannels channels.
 * - Downlink (parameter tuning): parses "name:value#" commands with optional +/- sign and
 *   decimal point, supporting automatic pointer write-back, polling via popParam(), and
 *   RX-context callback notification.
 * - Transport: supports UART (bsp::UsartDevice) and USB CDC (bsp::UsbVcp).
 */
class EricTool {
public:
    static constexpr uint8_t kMaxInstances        = 2;
    static constexpr uint8_t kMaxChannels         = 24;
    static constexpr uint16_t kMaxNameLen         = 64;
    static constexpr uint32_t kDefaultFrameTail   = 0x7F800000U;
    static constexpr std::size_t kTxBufferSize    = kMaxChannels * sizeof(float) + sizeof(uint32_t);

    enum class Transport : uint8_t {
        Uart = 0,
        Usb,
    };

    /**
     * @brief Callback invoked in RX interrupt context upon a valid parameter command.
     */
    using ParamCallback = void (*)(int32_t index, float value);

    struct Config {
        Transport transport                     = Transport::Uart;
        UART_HandleTypeDef* usart_handle        = nullptr;
        bsp::UsartDevice::TransferMode tx_mode  = bsp::UsartDevice::TransferMode::Dma;
        uint16_t usart_rx_buff_size             = 128;

        uint8_t param_count                     = 0;
        const char* const* param_names          = nullptr;
        volatile float* const* param_ptrs       = nullptr;
        ParamCallback on_param_cb               = nullptr;

        uint32_t frame_tail                     = kDefaultFrameTail;
    };

    EricTool()  = default;
    ~EricTool() = default;

    EricTool(const EricTool&)            = delete;
    EricTool& operator=(const EricTool&) = delete;
    EricTool(EricTool&&)                 = delete;
    EricTool& operator=(EricTool&&)      = delete;

    /**
     * @brief Initialize this EricTool instance with the given transport and parameter table.
     */
    bool init(const Config& config);

    /**
     * @brief Allocate and initialize an EricTool instance from the internal static pool.
     */
    static EricTool* registerInstance(const Config& config);

    /**
     * @brief Bind uplink JustFloat channel pointers (interrupt-safe, rebindable at runtime).
     */
    bool setChannels(const volatile float* const* channels, uint8_t count);

    /**
     * @brief Snapshot bound channels and transmit one JustFloat frame (non-blocking when busy).
     */
    bool send();

    /**
     * @brief Atomically read and consume the latest parsed parameter command.
     */
    bool popParam(int32_t& out_index, float& out_value);

    /**
     * @brief Feed raw downlink bytes into the "name:value#" parser.
     */
    void feedRxBytes(const uint8_t* data, uint16_t len);

    [[nodiscard]] int32_t lastParamIndex() const noexcept { return initialized_ ? last_param_index_ : -1; }
    [[nodiscard]] float lastParamValue() const noexcept { return initialized_ ? last_param_value_ : 0.0f; }
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

private:
    static bool parseOneCmd(const uint8_t* data,
                            uint16_t len,
                            const char* const* names,
                            uint8_t count,
                            int32_t& out_index,
                            float& out_value);
    static void uartRxCallback(bsp::UsartDevice* dev);
    static void usbRxCallback(uint16_t recv_len);

    Transport transport_                        = Transport::Uart;
    bsp::UsartDevice usart_{};
    bsp::UsartDevice::TransferMode usart_tx_mode_ = bsp::UsartDevice::TransferMode::Dma;
    uint8_t* usb_rx_buff_                       = nullptr;

    uint8_t param_count_                        = 0;
    const char* const* param_names_             = nullptr;
    volatile float* const* param_ptrs_          = nullptr;
    ParamCallback on_param_cb_                  = nullptr;

    uint32_t frame_tail_                        = kDefaultFrameTail;
    std::array<uint8_t, kTxBufferSize> tx_buff_{};

    std::array<const volatile float*, kMaxChannels> channels_{};
    uint8_t channel_count_                      = 0;

    volatile int32_t last_param_index_          = -1;
    volatile float last_param_value_            = 0.0f;
    volatile bool has_new_param_                = false;
    bool initialized_                           = false;

    static EricTool* s_usb_active_;
    static std::array<EricTool, kMaxInstances> s_pool_;
    static uint8_t s_pool_used_;
};

} // namespace mod
