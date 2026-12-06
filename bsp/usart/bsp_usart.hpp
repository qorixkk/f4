#pragma once

#include <cstdint>
#include "main.h"

namespace bsp {

/**
 * @brief STM32 USART BSP class with ping-pong double-buffered DMA+IDLE reception
 *        and asynchronous task-context error recovery.
 *
 * rxBuff() always points to the most recently completed frame buffer, while DMA
 * writes into the opposite buffer in the background so upper-layer parsing cannot
 * be overwritten by incoming data.
 */
class UsartDevice {
public:
    static constexpr uint8_t kMaxDeviceCount = 3;
    static constexpr uint16_t kRxBuffLimit   = 256;

    enum class TransferMode : uint8_t {
        None = 0,
        Blocking,
        Interrupt,
        Dma,
    };

    using Callback       = void (*)(void);
    using DeviceCallback = void (*)(UsartDevice*);

    struct Config {
        uint16_t recv_buff_size           = 0;
        UART_HandleTypeDef* usart_handle  = nullptr;
        Callback callback                 = nullptr;
        DeviceCallback device_callback    = nullptr;
        void* owner                       = nullptr;
    };

    UsartDevice() = default;
    ~UsartDevice() = default;

    UsartDevice(const UsartDevice&)            = delete;
    UsartDevice& operator=(const UsartDevice&) = delete;
    UsartDevice(UsartDevice&&)                 = delete;
    UsartDevice& operator=(UsartDevice&&)      = delete;

    /**
     * @brief Initialize and register this UsartDevice instance, then start DMA+IDLE reception.
     * @param config USART handle, max receive frame size, callback(s), and optional owner pointer.
     * @return true on success, false if already initialized or handle is null.
     */
    bool init(const Config& config);

    /**
     * @brief Allocate a UsartDevice from the internal static pool (no malloc) and initialize it.
     * @param config USART configuration.
     * @return Pointer to the registered UsartDevice, or nullptr on failure.
     */
    static UsartDevice* registerInstance(const Config& config);

    /**
     * @brief Abort and restart double-buffered DMA+IDLE reception (call from task context).
     */
    void serviceInit();

    /**
     * @brief Transmit a frame using the selected transfer mode.
     * @note For Interrupt/Dma modes, check isReady() beforehand to avoid overwriting an in-flight transfer.
     */
    void send(const uint8_t* send_buf, uint16_t send_size, TransferMode mode) const;

    /**
     * @brief Check whether the UART TX channel (and TX DMA, if configured) is ready.
     */
    [[nodiscard]] bool isReady() const;

    [[nodiscard]] uint8_t* rxBuff() noexcept { return recv_buff_; }
    [[nodiscard]] const uint8_t* rxBuff() const noexcept { return recv_buff_; }
    [[nodiscard]] uint16_t rxSize() const noexcept { return rx_len_; }
    [[nodiscard]] uint16_t rxLen() const noexcept { return rx_len_; }
    [[nodiscard]] UART_HandleTypeDef* handle() const noexcept { return usart_handle_; }
    [[nodiscard]] void* owner() const noexcept { return owner_; }
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

    [[nodiscard]] uint32_t rxErrorCount() const noexcept { return rx_error_count_; }
    [[nodiscard]] uint32_t rxRestartCount() const noexcept { return rx_restart_count_; }
    [[nodiscard]] uint32_t rxRestartFailureCount() const noexcept { return rx_restart_failure_count_; }

    void setCallback(Callback cb) noexcept { callback_ = cb; }
    void setDeviceCallback(DeviceCallback cb) noexcept { device_callback_ = cb; }
    void setOwner(void* owner) noexcept { owner_ = owner; }

    /**
     * @brief Task-context asynchronous UART error recovery (call periodically at 10~100 Hz).
     */
    static void recoverTask();

    /* Internal ISR dispatchers invoked by extern "C" HAL callbacks */
    static void handleRxEventCallback(UART_HandleTypeDef* huart, uint16_t size);
    static void handleErrorCallback(UART_HandleTypeDef* huart);

private:
    HAL_StatusTypeDef startReceiveToIdle();
    bool restartReceive();

    uint8_t* recv_buff_                      = nullptr;
    uint8_t rx_buff_0_[kRxBuffLimit]{};
    uint8_t rx_buff_1_[kRxBuffLimit]{};
    uint8_t* rx_buff_active_                 = nullptr;
    uint16_t recv_buff_size_                 = 0;
    uint16_t rx_len_                         = 0;

    UART_HandleTypeDef* usart_handle_        = nullptr;
    Callback callback_                       = nullptr;
    DeviceCallback device_callback_          = nullptr;
    void* owner_                             = nullptr;

    volatile uint8_t rx_restart_pending_     = 0;
    uint32_t rx_error_count_                 = 0;
    uint32_t rx_restart_count_               = 0;
    uint32_t rx_restart_failure_count_       = 0;
    bool initialized_                        = false;

    static UsartDevice* s_instances_[kMaxDeviceCount];
    static uint8_t s_count_;
};

} // namespace bsp
