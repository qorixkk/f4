/**
 * @file bsp_iic.cpp
 * @brief BSP 层 I2C 主机驱动实现，支持阻塞/中断/DMA 三种收发模式、顺序帧总线保持与寄存器读写。
 */

#include "bsp_iic.hpp"

namespace bsp
{

/// 已注册的 I2C 从机设备实例指针表
std::array<I2cDevice *, I2cDevice::kMaxSlaves> I2cDevice::instances_{};
/// 当前已注册的 I2C 从机设备数量
std::size_t I2cDevice::count_ = 0;

/**
 * @brief 初始化 I2C 从机设备实例并注册至全局中断分发表。
 * @param config I2C 设备配置参数（句柄、7 位从机地址、工作模式与接收完成回调等）。
 */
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
    // STM32 HAL 库要求 7 位 I2C 从机地址左移 1 位（最低位为读写方向位）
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

/**
 * @brief 动态切换当前 I2C 设备的工作模式（阻塞 / 中断 / DMA）。
 * @param mode 目标工作模式。
 */
void I2cDevice::setMode(WorkMode mode)
{
    if (work_mode_ != mode)
    {
        work_mode_ = mode;
    }
}

/**
 * @brief 向 I2C 从机发送数据，支持控制本次传输后是否释放总线（发送 STOP 信号）。
 * @param data 待发送数据缓冲区指针。
 * @param size 待发送字节数。
 * @param seq_mode 总线顺序控制模式（Release：发送 STOP 释放总线；HoldOn：保持总线以便后续 Re-Start）。
 */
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
        // 阻塞传输接口不支持保持总线，仅允许 Release 模式
        if (seq_mode != SeqMode::Release)
        {
            while (true)
            {
            }
        }
        HAL_I2C_Master_Transmit(handle_, dev_address_, data, size, 100);
        break;
    case WorkMode::It:
        // I2C_OTHER_AND_LAST_FRAME 会在帧尾产生 STOP；I2C_OTHER_FRAME 保持总线等待下一次重复起始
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

/**
 * @brief 从 I2C 从机接收数据，支持控制本次传输后是否释放总线。
 * @param data 接收数据缓冲区指针。
 * @param size 期望接收的字节数。
 * @param seq_mode 总线顺序控制模式（Release 或 HoldOn）。
 */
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
        // 阻塞接收仅支持在传输完成后立即释放总线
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

/**
 * @brief 以阻塞方式读写从机内部寄存器/存储地址。
 * @param mem_addr 从机内部寄存器或存储地址。
 * @param data 读写数据缓冲区指针。
 * @param size 读写字节数。
 * @param mem_mode 访问方向（Write 或 Read）。
 * @param mem_8bit true 表示 8 位寄存器地址，false 表示 16 位寄存器地址。
 */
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

/**
 * @brief 处理 I2C 主机接收完成中断，按总线句柄与从机地址匹配并派发用户回调。
 * @param hi2c 触发中断的 I2C 句柄。
 */
void I2cDevice::handleMasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    // 同一 I2C 总线上可能挂载多个从机，需同时比对句柄与当前通信的 Devaddress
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

/**
 * @brief HAL 库 I2C 主机接收完成中断回调函数。
 * @param hi2c 触发中断的 I2C 句柄。
 */
extern "C" void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    bsp::I2cDevice::handleMasterRxCpltCallback(hi2c);
}

/**
 * @brief HAL 库 I2C 存储器读取完成中断回调函数（复用主机接收完成分发逻辑）。
 * @param hi2c 触发中断的 I2C 句柄。
 */
extern "C" void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    HAL_I2C_MasterRxCpltCallback(hi2c);
}
