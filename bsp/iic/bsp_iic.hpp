#pragma once

#include "i2c.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace bsp
{

class I2cDevice
{
public:
    static constexpr std::size_t kBusCount = 2;
    static constexpr std::size_t kMaxSlaves = 8;

    enum class WorkMode : uint8_t
    {
        Block = 0,
        It,
        Dma,
    };

    enum class MemMode : uint8_t
    {
        Read = 0,
        Write,
    };

    enum class SeqMode : uint8_t
    {
        Release = 0,
        HoldOn,
    };

    using Callback = void (*)(I2cDevice *);

    struct Config
    {
        I2C_HandleTypeDef *handle = nullptr;
        uint8_t dev_address = 0; // 7-bit address (not shifted)
        WorkMode work_mode = WorkMode::Block;
        Callback callback = nullptr;
        void *owner = nullptr;
    };

    I2cDevice() = default;
    ~I2cDevice() = default;

    I2cDevice(const I2cDevice &) = delete;
    I2cDevice &operator=(const I2cDevice &) = delete;
    I2cDevice(I2cDevice &&) = delete;
    I2cDevice &operator=(I2cDevice &&) = delete;

    void init(const Config &config);

    void setMode(WorkMode mode);
    void transmit(uint8_t *data, uint16_t size, SeqMode seq_mode = SeqMode::Release);
    void receive(uint8_t *data, uint16_t size, SeqMode seq_mode = SeqMode::Release);
    void accessMem(uint16_t mem_addr, uint8_t *data, uint16_t size, MemMode mem_mode, bool mem_8bit = true);

    void *owner() const { return owner_; }
    I2C_HandleTypeDef *handle() const { return handle_; }
    uint8_t devAddress() const { return dev_address_; }
    WorkMode mode() const { return work_mode_; }
    uint8_t *rxBuffer() const { return rx_buffer_; }
    uint16_t rxLen() const { return rx_len_; }

    static void handleMasterRxCpltCallback(I2C_HandleTypeDef *hi2c);

private:
    I2C_HandleTypeDef *handle_ = nullptr;
    uint8_t dev_address_ = 0;
    WorkMode work_mode_ = WorkMode::Block;
    uint8_t *rx_buffer_ = nullptr;
    uint16_t rx_len_ = 0;
    Callback callback_ = nullptr;
    void *owner_ = nullptr;

    static std::array<I2cDevice *, kMaxSlaves> instances_;
    static std::size_t count_;
};

} // namespace bsp
