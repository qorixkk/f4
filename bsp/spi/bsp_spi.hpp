#pragma once

#include "gpio.h"
#include "spi.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace bsp
{

class SpiDevice
{
public:
    static constexpr std::size_t kBusCount = 2;
    static constexpr std::size_t kMaxSlaves = 4;

    enum class TxRxMode : uint8_t
    {
        Block = 0,
        It,
        Dma,
    };

    using Callback = void (*)(SpiDevice *);

    struct Config
    {
        SPI_HandleTypeDef *spi_handle = nullptr;
        GPIO_TypeDef *cs_port = nullptr;
        uint16_t cs_pin = 0;
        TxRxMode work_mode = TxRxMode::Block;
        Callback callback = nullptr;
        void *owner = nullptr;
    };

    SpiDevice() = default;
    ~SpiDevice() = default;

    SpiDevice(const SpiDevice &) = delete;
    SpiDevice &operator=(const SpiDevice &) = delete;
    SpiDevice(SpiDevice &&) = delete;
    SpiDevice &operator=(SpiDevice &&) = delete;

    void init(const Config &config);

    void transmit(uint8_t *data, uint8_t len);
    void receive(uint8_t *data, uint8_t len);
    void transRecv(uint8_t *rx_data, uint8_t *tx_data, uint8_t len);
    void setMode(TxRxMode mode);

    void *owner() const { return owner_; }
    SPI_HandleTypeDef *handle() const { return spi_handle_; }
    TxRxMode mode() const { return work_mode_; }
    uint8_t *rxBuffer() const { return rx_buffer_; }
    uint8_t rxSize() const { return rx_size_; }
    uint8_t csState() const { return cs_state_; }

    static void handleRxCpltCallback(SPI_HandleTypeDef *hspi);

private:
    SPI_HandleTypeDef *spi_handle_ = nullptr;
    GPIO_TypeDef *cs_port_ = nullptr;
    uint16_t cs_pin_ = 0;
    TxRxMode work_mode_ = TxRxMode::Block;
    uint8_t rx_size_ = 0;
    uint8_t *rx_buffer_ = nullptr;
    uint8_t cs_state_ = 0;
    volatile uint8_t *cs_pin_state_ = nullptr;
    Callback callback_ = nullptr;
    void *owner_ = nullptr;

    static std::array<SpiDevice *, kMaxSlaves> instances_;
    static std::size_t count_;
    static volatile uint8_t bus_idle_[kBusCount];
};

} // namespace bsp
