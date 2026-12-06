#pragma once

#include <cstdint>
#include "can.h"

namespace bsp {

/**
 * @brief STM32 bxCAN device abstraction with hardware ID-list filtering,
 *        FIFO0/FIFO1 load-balanced reception, and interrupt-driven TX software FIFO.
 *
 * Supports both non-owning member/stack instances (preferred, zero heap allocation)
 * via init(), and static-pool allocation via registerInstance().
 */
class CanDevice {
public:
    static constexpr uint8_t kMaxRegisterCount = 16;
    static constexpr uint8_t kMaxFilterCount   = 2 * 14;
    static constexpr uint8_t kDeviceCanCount   = 2;
    static constexpr uint8_t kSendFifoSize     = 16;
    static constexpr uint8_t kMaxDataLen       = 8;

    using Callback = void (*)(CanDevice*);

    struct Config {
        CAN_HandleTypeDef* can_handle = nullptr;
        uint32_t tx_id                = 0;
        uint32_t rx_id                = 0;
        Callback callback             = nullptr;
        void* owner                   = nullptr;
    };

    CanDevice() = default;
    ~CanDevice() = default;

    CanDevice(const CanDevice&)            = delete;
    CanDevice& operator=(const CanDevice&) = delete;
    CanDevice(CanDevice&&)                 = delete;
    CanDevice& operator=(CanDevice&&)      = delete;

    /**
     * @brief Initialize and register this CanDevice instance into the static CAN registry.
     * @param config CAN bus handle, TX/RX standard IDs, receive callback, and optional owner pointer.
     * @return true on success, false if already initialized or handle is null.
     */
    bool init(const Config& config);

    /**
     * @brief Allocate a CanDevice from the internal static pool (no malloc) and initialize it.
     * @param config CAN bus configuration.
     * @return Pointer to the registered CanDevice, or nullptr on failure.
     */
    static CanDevice* registerInstance(const Config& config);

    /**
     * @brief Queue txBuff() for transmission over CAN via the software TX FIFO.
     * @param length Payload length in bytes (0..8).
     */
    void transmit(uint8_t length);

    /**
     * @brief Copy payload into txBuff() and queue for transmission over CAN.
     * @param data   Source payload buffer.
     * @param length Payload length in bytes (0..8).
     */
    void transmit(const uint8_t* data, uint8_t length);

    [[nodiscard]] uint8_t* txBuff() noexcept { return tx_buff_; }
    [[nodiscard]] const uint8_t* txBuff() const noexcept { return tx_buff_; }

    [[nodiscard]] uint8_t* rxBuff() noexcept { return rx_buff_; }
    [[nodiscard]] const uint8_t* rxBuff() const noexcept { return rx_buff_; }

    [[nodiscard]] uint32_t txId() const noexcept { return tx_id_; }
    [[nodiscard]] uint32_t rxId() const noexcept { return rx_id_; }
    [[nodiscard]] uint8_t rxLen() const noexcept { return rx_len_; }
    [[nodiscard]] CAN_HandleTypeDef* canHandle() const noexcept { return can_handle_; }
    [[nodiscard]] void* owner() const noexcept { return owner_; }
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

    void setTxId(uint32_t id) noexcept { tx_id_ = id; }
    void setRxId(uint32_t id) noexcept { rx_id_ = id; }
    void setCallback(Callback cb) noexcept { callback_ = cb; }
    void setOwner(void* owner) noexcept { owner_ = owner; }

    /* Internal ISR dispatchers invoked by extern "C" HAL callbacks */
    static void handleRxFifoCallback(CAN_HandleTypeDef* hcan, uint32_t fifo);
    static void handleTxMailboxComplete(CAN_HandleTypeDef* hcan);

private:
    struct FifoItem {
        uint8_t data_buff[kMaxDataLen]{};
        uint8_t dlc_length = 0;
        CanDevice* device  = nullptr;
    };

    struct SendFifo {
        FifoItem queue[kSendFifoSize]{};
        uint8_t front_idx    = 0;
        uint8_t back_idx     = 0;
        uint8_t current_size = 0;
    };

    static void serviceInit();
    static void addFilter(CanDevice* device);
    static void fifoPut(CanDevice* device, SendFifo* fifo, uint8_t length);
    static void fifoTransmit(SendFifo* fifo);

    CAN_HandleTypeDef* can_handle_ = nullptr;
    uint32_t tx_id_                = 0;
    uint32_t tx_mailbox_           = 0;
    uint8_t tx_buff_[kMaxDataLen]{};
    uint8_t rx_buff_[kMaxDataLen]{};
    uint32_t rx_id_                = 0;
    uint8_t rx_len_                = 0;
    Callback callback_             = nullptr;
    void* owner_                   = nullptr;
    bool initialized_              = false;

    static CanDevice* s_instances_[kMaxRegisterCount];
    static uint8_t s_count_;
    static SendFifo s_can1_fifo_;
    static SendFifo s_can2_fifo_;
};

} // namespace bsp
