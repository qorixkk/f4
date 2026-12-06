#include "bsp_iic.hpp"

namespace bsp
{

std::array<I2cDevice *, I2cDevice::kMaxSlaves> I2cDevice::instances_{};
std::size_t I2cDevice::count_ = 0;

void I2cDevice::init(const Config &config)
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

    handle_ = config.handle;
    dev_address_ = static_cast<uint8_t>(config.dev_address << 1U);
    work_mode_ = config.work_mode;
    callback_ = config.callback;
    owner_ = config.owner;
    rx_buffer_ = nullptr;
    rx_len_ = 0;

    if (!already_registered)
    {
        instances_[count_++] = this;
    }
}

void I2cDevice::setMode(WorkMode mode)
{
    if (work_mode_ != mode)
    {
        work_mode_ = mode;
    }
}

void I2cDevice::transmit(uint8_t *data, uint16_t size, SeqMode seq_mode)
{
    if (seq_mode != SeqMode::Release && seq_mode != SeqMode::HoldOn)
    {
        while (true)
        {
        }
    }

    switch (work_mode_)
    {
    case WorkMode::Block:
        if (seq_mode != SeqMode::Release)
        {
            while (true)
            {
            }
        }
        HAL_I2C_Master_Transmit(handle_, dev_address_, data, size, 100);
        break;
    case WorkMode::It:
        if (seq_mode == SeqMode::Release)
        {
            HAL_I2C_Master_Seq_Transmit_IT(handle_, dev_address_, data, size, I2C_OTHER_AND_LAST_FRAME);
        }
        else
        {
            HAL_I2C_Master_Seq_Transmit_IT(handle_, dev_address_, data, size, I2C_OTHER_FRAME);
        }
        break;
    case WorkMode::Dma:
        if (seq_mode == SeqMode::Release)
        {
            HAL_I2C_Master_Seq_Transmit_DMA(handle_, dev_address_, data, size, I2C_OTHER_AND_LAST_FRAME);
        }
        else
        {
            HAL_I2C_Master_Seq_Transmit_DMA(handle_, dev_address_, data, size, I2C_OTHER_FRAME);
        }
        break;
    default:
        while (true)
        {
        }
    }
}

void I2cDevice::receive(uint8_t *data, uint16_t size, SeqMode seq_mode)
{
    if (seq_mode != SeqMode::Release && seq_mode != SeqMode::HoldOn)
    {
        while (true)
        {
        }
    }

    rx_buffer_ = data;
    rx_len_ = size;

    switch (work_mode_)
    {
    case WorkMode::Block:
        if (seq_mode != SeqMode::Release)
        {
            while (true)
            {
            }
        }
        HAL_I2C_Master_Receive(handle_, dev_address_, data, size, 100);
        break;
    case WorkMode::It:
        if (seq_mode == SeqMode::Release)
        {
            HAL_I2C_Master_Seq_Receive_IT(handle_, dev_address_, data, size, I2C_OTHER_AND_LAST_FRAME);
        }
        else
        {
            HAL_I2C_Master_Seq_Receive_IT(handle_, dev_address_, data, size, I2C_OTHER_FRAME);
        }
        break;
    case WorkMode::Dma:
        if (seq_mode == SeqMode::Release)
        {
            HAL_I2C_Master_Seq_Receive_DMA(handle_, dev_address_, data, size, I2C_OTHER_AND_LAST_FRAME);
        }
        else
        {
            HAL_I2C_Master_Seq_Receive_DMA(handle_, dev_address_, data, size, I2C_OTHER_FRAME);
        }
        break;
    default:
        while (true)
        {
        }
    }
}

void I2cDevice::accessMem(uint16_t mem_addr, uint8_t *data, uint16_t size, MemMode mem_mode, bool mem_8bit)
{
    const uint16_t bit_flag = mem_8bit ? I2C_MEMADD_SIZE_8BIT : I2C_MEMADD_SIZE_16BIT;
    if (mem_mode == MemMode::Write)
    {
        HAL_I2C_Mem_Write(handle_, dev_address_, mem_addr, bit_flag, data, size, 100);
    }
    else if (mem_mode == MemMode::Read)
    {
        HAL_I2C_Mem_Read(handle_, dev_address_, mem_addr, bit_flag, data, size, 100);
    }
    else
    {
        while (true)
        {
        }
    }
}

void I2cDevice::handleMasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    for (std::size_t i = 0; i < count_; ++i)
    {
        I2cDevice *dev = instances_[i];
        if (dev != nullptr && dev->handle_ == hi2c && hi2c->Devaddress == dev->dev_address_)
        {
            if (dev->callback_ != nullptr)
            {
                dev->callback_(dev);
            }
            return;
        }
    }
}

} // namespace bsp

extern "C" void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    bsp::I2cDevice::handleMasterRxCpltCallback(hi2c);
}

extern "C" void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    HAL_I2C_MasterRxCpltCallback(hi2c);
}
