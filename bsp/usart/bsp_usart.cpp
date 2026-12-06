/**
 * @file bsp_usart.cpp
 * @brief BSP 层串口驱动实现，支持 DMA+IDLE 乒乓双缓冲接收、异常自动恢复及阻塞/中断/DMA 发送。
 */

#include "bsp_usart.hpp"

#include <cstring>
#include "bsp_log.h"
#include "cmsis_gcc.h"

namespace bsp {

namespace {

/**
 * @brief 进入基于 PRIMASK 的全局中断临界区，并插入数据内存屏障。
 * @return 进入临界区前的 PRIMASK 寄存器快照，用于嵌套安全恢复。
 */
inline uint32_t enterCritical() noexcept
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return primask;
}

/**
 * @brief 退出基于 PRIMASK 的全局中断临界区，恢复先前的全局中断屏蔽状态。
 * @param primask 由 enterCritical() 返回的 PRIMASK 寄存器值。
 */
inline void exitCritical(uint32_t primask) noexcept
{
    __DMB();
    __set_PRIMASK(primask);
}

} // namespace

/// 已注册的串口设备实例指针表
UsartDevice* UsartDevice::s_instances_[UsartDevice::kMaxDeviceCount] = {nullptr};
/// 当前已注册的串口设备数量
uint8_t UsartDevice::s_count_                                        = 0;

/**
 * @brief 在临界区保护下启动 UART DMA+IDLE 不定长接收，并关闭 DMA 半传输中断。
 * @return HAL 状态码；句柄或活动缓冲区无效时返回 HAL_ERROR。
 */
HAL_StatusTypeDef UsartDevice::startReceiveToIdle()
{
    if (usart_handle_ == nullptr || usart_handle_->hdmarx == nullptr || rx_buff_active_ == nullptr) {
        return HAL_ERROR;
    }

    // 关中断保护“启动 DMA + 关闭半传输中断(HT)”的原子性，防止在关闭 HT 前误触发半传输回调
    const uint32_t primask   = enterCritical();
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(usart_handle_, rx_buff_active_, recv_buff_size_);
    if (status == HAL_OK) {
        __HAL_DMA_DISABLE_IT(usart_handle_->hdmarx, DMA_IT_HT);
    }
    exitCritical(primask);
    return status;
}

/**
 * @brief 中止当前异常接收状态、清除串口空闲与错误标志，并从缓冲区 0 重新启动 DMA+IDLE 接收。
 * @return 重启成功返回 true；中止或重启失败时置位待恢复标志并返回 false。
 */
bool UsartDevice::restartReceive()
{
    if (usart_handle_ == nullptr || usart_handle_->hdmarx == nullptr) {
        return false;
    }

    UART_HandleTypeDef* huart = usart_handle_;

    // 先在临界区内清空活动缓冲区指针，阻止竞态中的 ISR 对正在复位的缓冲区执行乒乓切换
    const uint32_t primask = enterCritical();
    rx_restart_pending_    = 0;
    rx_buff_active_        = nullptr;
    exitCritical(primask);

    if (HAL_UART_AbortReceive(huart) != HAL_OK) {
        rx_restart_pending_ = 1;
        rx_restart_failure_count_++;
        return false;
    }

    // 清除可能残留的 IDLE 标志与 HAL 错误码，避免重启后立即触发误中断
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    huart->ErrorCode = HAL_UART_ERROR_NONE;

    rx_buff_active_ = rx_buff_0_;
    if (startReceiveToIdle() != HAL_OK) {
        rx_buff_active_     = nullptr;
        rx_restart_pending_ = 1;
        rx_restart_failure_count_++;
        return false;
    }

    rx_restart_count_++;
    return true;
}

/**
 * @brief 初始化串口设备实例、配置乒乓双缓冲区并启动 DMA+IDLE 接收服务。
 * @param config 串口设备配置参数（UART 句柄、单帧最大接收长度与回调等）。
 * @return 初始化成功返回 true；已初始化或句柄为空返回 false。
 */
bool UsartDevice::init(const Config& config)
{
    if (initialized_ || config.usart_handle == nullptr) {
        return false;
    }

    if (s_count_ >= kMaxDeviceCount) {
        while (true) {
            LOGERROR("[bsp_usart] USART exceed max instance count!");
        }
    }

    // 检查同一 UART 外设是否已被重复注册
    for (uint8_t i = 0; i < s_count_; ++i) {
        if (s_instances_[i]->usart_handle_ == config.usart_handle) {
            while (true) {
                LOGERROR("[bsp_usart] USART instance already registered!");
            }
        }
    }

    std::memset(rx_buff_0_, 0, sizeof(rx_buff_0_));
    std::memset(rx_buff_1_, 0, sizeof(rx_buff_1_));
    usart_handle_             = config.usart_handle;
    recv_buff_size_           = config.recv_buff_size;
    callback_                 = config.callback;
    device_callback_          = config.device_callback;
    owner_                    = config.owner;
    recv_buff_                = rx_buff_1_; // 首帧到达前先指向空闲的缓冲区 1，避免上层读到空指针
    rx_buff_active_           = rx_buff_0_; // DMA 初始写入缓冲区 0
    rx_len_                   = 0;
    rx_restart_pending_       = 0;
    rx_error_count_           = 0;
    rx_restart_count_         = 0;
    rx_restart_failure_count_ = 0;
    initialized_              = true;

    s_instances_[s_count_++] = this;
    serviceInit();
    return true;
}

/**
 * @brief 从静态对象池分配并初始化一个串口设备实例。
 * @param config 串口设备配置参数。
 * @return 成功返回实例指针；初始化失败返回 nullptr。
 */
UsartDevice* UsartDevice::registerInstance(const Config& config)
{
    static UsartDevice s_pool[kMaxDeviceCount];
    static uint8_t s_pool_idx = 0;

    if (s_pool_idx >= kMaxDeviceCount) {
        while (true) {
            LOGERROR("[bsp_usart] USART exceed max instance count!");
        }
    }

    UsartDevice* instance = &s_pool[s_pool_idx++];
    if (!instance->init(config)) {
        return nullptr;
    }
    return instance;
}

/**
 * @brief 启动当前串口实例的 DMA+IDLE 接收服务。
 */
void UsartDevice::serviceInit()
{
    (void)restartReceive();
}

/**
 * @brief 周期性巡检任务：扫描所有已注册串口并对发生接收错误的实例执行自动重启恢复。
 */
void UsartDevice::recoverTask()
{
    for (uint8_t i = 0; i < s_count_; ++i) {
        UsartDevice* inst = s_instances_[i];
        if (inst != nullptr && inst->rx_restart_pending_ != 0U) {
            if (inst->restartReceive()) {
                LOGWARNING("[bsp_usart] USART idx [%d] recovered (err=%lu, ok=%lu)",
                           i,
                           static_cast<unsigned long>(inst->rx_error_count_),
                           static_cast<unsigned long>(inst->rx_restart_count_));
            }
        }
    }
}

/**
 * @brief 按指定传输模式通过串口发送数据。
 * @param send_buf 待发送数据缓冲区指针。
 * @param send_size 发送字节数。
 * @param mode 传输模式（Blocking / Interrupt / Dma；DMA 通道未配置时自动降级为阻塞发送）。
 */
void UsartDevice::send(const uint8_t* send_buf, uint16_t send_size, TransferMode mode) const
{
    if (usart_handle_ == nullptr || send_buf == nullptr || send_size == 0U) {
        return;
    }

    auto* buf = const_cast<uint8_t*>(send_buf);
    switch (mode) {
        case TransferMode::Blocking:
            HAL_UART_Transmit(usart_handle_, buf, send_size, 100);
            break;
        case TransferMode::Interrupt:
            HAL_UART_Transmit_IT(usart_handle_, buf, send_size);
            break;
        case TransferMode::Dma:
            if (usart_handle_->hdmatx == nullptr) {
                HAL_UART_Transmit(usart_handle_, buf, send_size, 100);
            } else {
                HAL_UART_Transmit_DMA(usart_handle_, buf, send_size);
            }
            break;
        default:
            while (true) {
                // 非法传输模式，停机告警
            }
    }
}

/**
 * @brief 检查串口发送外设及关联的发送 DMA 通道是否均处于空闲就绪状态。
 * @return 就绪可发送返回 true，否则返回 false。
 */
bool UsartDevice::isReady() const
{
    if (usart_handle_ == nullptr) {
        return false;
    }
    if (usart_handle_->gState != HAL_UART_STATE_READY) {
        return false;
    }
    if (usart_handle_->hdmatx != nullptr && usart_handle_->hdmatx->State != HAL_DMA_STATE_READY) {
        return false;
    }
    return true;
}

/**
 * @brief 处理 UART DMA+IDLE 接收事件中断：执行乒乓缓冲区切换、立即重启 DMA 并调用上层解析回调。
 * @param huart 触发事件的 UART 句柄。
 * @param size 本次空闲中断实际接收到的字节数。
 */
void UsartDevice::handleRxEventCallback(UART_HandleTypeDef* huart, uint16_t size)
{
    for (uint8_t i = 0; i < s_count_; ++i) {
        UsartDevice* inst = s_instances_[i];
        if (huart == inst->usart_handle_) {
            if (inst->rx_buff_active_ == nullptr) {
                return;
            }

            // 1. 乒乓切换：将刚收满的缓冲区交给上层解析，DMA 立即切往另一块空闲缓冲区
            uint8_t* ready_buff   = inst->rx_buff_active_;
            inst->rx_buff_active_ = (ready_buff == inst->rx_buff_0_) ? inst->rx_buff_1_ : inst->rx_buff_0_;
            inst->recv_buff_      = ready_buff;
            inst->rx_len_         = size;

            // 2. 在协议解析之前立即重新武装 DMA 接收，消除解析期间的接收盲窗
            if (inst->startReceiveToIdle() != HAL_OK) {
                inst->rx_buff_active_     = nullptr;
                inst->rx_restart_pending_ = 1;
                inst->rx_restart_failure_count_++;
            }

            // 3. 在隔离的 ready_buff 上派发上层协议解析回调，完成后清零本次已消费字节
            if (inst->callback_ != nullptr || inst->device_callback_ != nullptr) {
                if (inst->callback_ != nullptr) {
                    inst->callback_();
                }
                if (inst->device_callback_ != nullptr) {
                    inst->device_callback_(inst);
                }
                if (size > 0U && size <= kRxBuffLimit) {
                    std::memset(ready_buff, 0, size);
                }
            }
            return;
        }
    }
}

/**
 * @brief 处理 UART 硬件错误中断（如帧错/溢出/噪声），标记该实例等待 recoverTask() 重启恢复。
 * @param huart 发生错误的 UART 句柄。
 */
void UsartDevice::handleErrorCallback(UART_HandleTypeDef* huart)
{
    for (uint8_t i = 0; i < s_count_; ++i) {
        UsartDevice* inst = s_instances_[i];
        if (huart == inst->usart_handle_) {
            inst->rx_buff_active_     = nullptr;
            inst->rx_restart_pending_ = 1;
            inst->rx_error_count_++;
            return;
        }
    }
}

} // namespace bsp

extern "C" {

/**
 * @brief HAL 库 UART 扩展接收事件（DMA+IDLE）中断回调函数。
 * @param huart 触发事件的 UART 句柄。
 * @param Size 实际接收字节数。
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    bsp::UsartDevice::handleRxEventCallback(huart, Size);
}

/**
 * @brief HAL 库 UART 错误中断回调函数。
 * @param huart 发生错误的 UART 句柄。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    bsp::UsartDevice::handleErrorCallback(huart);
}

} // extern "C"
