/**
 * @file bsp_spi.cpp
 * @brief BSP 层 SPI 主机驱动实现，支持多从机片选管理、总线空闲同步等待及阻塞/中断/DMA 三种传输模式。
 */

#include "bsp_spi.hpp"

namespace bsp
{

/// 已注册的 SPI 从机设备实例指针表
std::array<SpiDevice *, SpiDevice::kMaxSlaves> SpiDevice::instances_{};
/// 当前已注册的 SPI 从机设备数量
std::size_t SpiDevice::count_ = 0;
/// SPI1/SPI2 总线空闲标志位（1 表示总线空闲，0 表示有从机正在拉低片选进行传输）
volatile uint8_t SpiDevice::bus_idle_[SpiDevice::kBusCount] = {1, 1};

/**
 * @brief 初始化 SPI 从机设备实例，绑定对应总线的空闲状态标志并注册到分发表。
 * @param config SPI 从机配置参数（句柄、片选端口/引脚、传输模式与接收完成回调等）。
 */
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

    // 将从机的片选状态指针绑定到对应 SPI 总线的共享空闲标志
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

/**
 * @brief 向 SPI 从机单向发送数据（阻塞模式在函数内自动拉高 CS，中断/DMA 模式需在完成后释放）。
 * @param data 待发送数据缓冲区指针。
 * @param len 发送字节数。
 */
void SpiDevice::transmit(uint8_t *data, uint8_t len)
{
    // 拉低片选引脚选中当前从机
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

/**
 * @brief 从 SPI 从机单向接收数据（中断/DMA 模式在 RxCpltCallback 中自动拉高片选）。
 * @param data 接收数据缓冲区指针。
 * @param len 接收字节数。
 */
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

/**
 * @brief 执行 SPI 全双工同时收发，传输前自旋等待同总线其他从机释放片选。
 * @param rx_data 接收数据缓冲区指针。
 * @param tx_data 发送数据缓冲区指针。
 * @param len 收发字节数。
 */
void SpiDevice::transRecv(uint8_t *rx_data, uint8_t *tx_data, uint8_t len)
{
    rx_size_ = len;
    rx_buffer_ = rx_data;

    // 等待同总线（SPI1 或 SPI2）上一次异步传输结束并拉高片选，防止多从机总线冲突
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

    // 拉低片选并同步更新总线空闲标志为 0（忙）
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
        // 阻塞传输完成后立即拉高片选并恢复总线空闲标志为 1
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

/**
 * @brief 动态切换当前 SPI 从机设备的传输工作模式（DMA / 中断 / 阻塞）。
 * @param mode 目标传输模式。
 */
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

/**
 * @brief 处理 SPI 接收/全双工收发完成中断：识别当前拉低片选的从机，释放片选并派发回调。
 * @param hspi 触发中断的 SPI 句柄。
 */
void SpiDevice::handleRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    // 同一 SPI 总线同一时刻仅允许一个从机的 CS 处于低电平，借此定位当前完成传输的设备
    for (std::size_t i = 0; i < count_; ++i)
    {
        SpiDevice *dev = instances_[i];
        if (dev != nullptr &&
            dev->spi_handle_ == hspi &&
            HAL_GPIO_ReadPin(dev->cs_port_, dev->cs_pin_) == GPIO_PIN_RESET)
        {
            // 拉高片选并刷新总线空闲标志（1），解除其他等待该总线的任务阻塞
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

/**
 * @brief HAL 库 SPI 接收完成中断回调函数。
 * @param hspi 触发中断的 SPI 句柄。
 */
extern "C" void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)
{
    bsp::SpiDevice::handleRxCpltCallback(hspi);
}

/**
 * @brief HAL 库 SPI 全双工收发完成中断回调函数（复用接收完成处理逻辑）。
 * @param hspi 触发中断的 SPI 句柄。
 */
extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    HAL_SPI_RxCpltCallback(hspi);
}
