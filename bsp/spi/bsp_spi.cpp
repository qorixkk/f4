#include "bsp_spi.hpp"

namespace bsp
{

std::array<SpiDevice *, SpiDevice::kMaxSlaves> SpiDevice::instances_{};
std::size_t SpiDevice::count_ = 0;
volatile uint8_t SpiDevice::bus_idle_[SpiDevice::kBusCount] = {1, 1};

void SpiDevice::init(const Config &config)
{
    bool already_registered = false;
    for (std::size_t i = 0; i < count_; ++i)
    {
        if (instances_[i] == this)
        {
            already_registered = true;
            break;
        }
    }

    if (!already_registered && count_ >= kMaxSlaves)
    {
        while (true)
        {
        }
    }

    spi_handle_ = config.spi_handle;
    cs_port_ = config.cs_port;
    cs_pin_ = config.cs_pin;
    work_mode_ = config.work_mode;
    callback_ = config.callback;
    owner_ = config.owner;
    rx_size_ = 0;
    rx_buffer_ = nullptr;
    cs_state_ = 0;

    if (spi_handle_->Instance == SPI1)
    {
        cs_pin_state_ = &bus_idle_[0];
    }
    else if (spi_handle_->Instance == SPI2)
    {
        cs_pin_state_ = &bus_idle_[1];
    }
    else
    {
        while (true)
        {
        }
    }

    if (!already_registered)
    {
        instances_[count_++] = this;
    }
}

void SpiDevice::transmit(uint8_t *data, uint8_t len)
{
    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_RESET);
    switch (work_mode_)
    {
    case TxRxMode::Dma:
        HAL_SPI_Transmit_DMA(spi_handle_, data, len);
        break;
    case TxRxMode::It:
        HAL_SPI_Transmit_IT(spi_handle_, data, len);
        break;
    case TxRxMode::Block:
        HAL_SPI_Transmit(spi_handle_, data, len, 1000);
        HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);
        break;
    default:
        while (true)
        {
        }
    }
}

void SpiDevice::receive(uint8_t *data, uint8_t len)
{
    rx_size_ = len;
    rx_buffer_ = data;
    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_RESET);
    switch (work_mode_)
    {
    case TxRxMode::Dma:
        HAL_SPI_Receive_DMA(spi_handle_, data, len);
        break;
    case TxRxMode::It:
        HAL_SPI_Receive_IT(spi_handle_, data, len);
        break;
    case TxRxMode::Block:
        HAL_SPI_Receive(spi_handle_, data, len, 1000);
        HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);
        break;
    default:
        while (true)
        {
        }
    }
}

void SpiDevice::transRecv(uint8_t *rx_data, uint8_t *tx_data, uint8_t len)
{
    rx_size_ = len;
    rx_buffer_ = rx_data;

    if (spi_handle_->Instance == SPI1)
    {
        while (!bus_idle_[0])
        {
        }
    }
    else if (spi_handle_->Instance == SPI2)
    {
        while (!bus_idle_[1])
        {
        }
    }

    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_RESET);
    cs_state_ = static_cast<uint8_t>(HAL_GPIO_ReadPin(cs_port_, cs_pin_));
    *cs_pin_state_ = cs_state_;

    switch (work_mode_)
    {
    case TxRxMode::Dma:
        HAL_SPI_TransmitReceive_DMA(spi_handle_, tx_data, rx_data, len);
        break;
    case TxRxMode::It:
        HAL_SPI_TransmitReceive_IT(spi_handle_, tx_data, rx_data, len);
        break;
    case TxRxMode::Block:
        HAL_SPI_TransmitReceive(spi_handle_, tx_data, rx_data, len, 1000);
        HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);
        cs_state_ = static_cast<uint8_t>(HAL_GPIO_ReadPin(cs_port_, cs_pin_));
        *cs_pin_state_ = cs_state_;
        break;
    default:
        while (true)
        {
        }
    }
}

void SpiDevice::setMode(TxRxMode mode)
{
    if (mode != TxRxMode::Dma && mode != TxRxMode::It && mode != TxRxMode::Block)
    {
        while (true)
        {
        }
    }

    if (work_mode_ != mode)
    {
        work_mode_ = mode;
    }
}

void SpiDevice::handleRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    for (std::size_t i = 0; i < count_; ++i)
    {
        SpiDevice *dev = instances_[i];
        if (dev != nullptr &&
            dev->spi_handle_ == hspi &&
            HAL_GPIO_ReadPin(dev->cs_port_, dev->cs_pin_) == GPIO_PIN_RESET)
        {
            HAL_GPIO_WritePin(dev->cs_port_, dev->cs_pin_, GPIO_PIN_SET);
            dev->cs_state_ = static_cast<uint8_t>(HAL_GPIO_ReadPin(dev->cs_port_, dev->cs_pin_));
            *dev->cs_pin_state_ = dev->cs_state_;
            if (dev->callback_ != nullptr)
            {
                dev->callback_(dev);
            }
            return;
        }
    }
}

} // namespace bsp

extern "C" void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)
{
    bsp::SpiDevice::handleRxCpltCallback(hspi);
}

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    HAL_SPI_RxCpltCallback(hspi);
}
