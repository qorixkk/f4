#include "bsp_usart.hpp"

#include <cstring>
#include "bsp_log.h"
#include "cmsis_gcc.h"

namespace bsp {

namespace {

inline uint32_t enterCritical() noexcept
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return primask;
}

inline void exitCritical(uint32_t primask) noexcept
{
    __DMB();
    __set_PRIMASK(primask);
}

} // namespace

UsartDevice* UsartDevice::s_instances_[UsartDevice::kMaxDeviceCount] = {nullptr};
uint8_t UsartDevice::s_count_                                        = 0;

HAL_StatusTypeDef UsartDevice::startReceiveToIdle()
{
    if (usart_handle_ == nullptr || usart_handle_->hdmarx == nullptr || rx_buff_active_ == nullptr) {
        return HAL_ERROR;
    }

    const uint32_t primask   = enterCritical();
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(usart_handle_, rx_buff_active_, recv_buff_size_);
    if (status == HAL_OK) {
        __HAL_DMA_DISABLE_IT(usart_handle_->hdmarx, DMA_IT_HT);
    }
    exitCritical(primask);
    return status;
}

bool UsartDevice::restartReceive()
{
    if (usart_handle_ == nullptr || usart_handle_->hdmarx == nullptr) {
        return false;
    }

    UART_HandleTypeDef* huart = usart_handle_;

    const uint32_t primask = enterCritical();
    rx_restart_pending_    = 0;
    rx_buff_active_        = nullptr;
    exitCritical(primask);

    if (HAL_UART_AbortReceive(huart) != HAL_OK) {
        rx_restart_pending_ = 1;
        rx_restart_failure_count_++;
        return false;
    }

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
    recv_buff_                = rx_buff_1_; // Non-null idle buffer prior to first frame
    rx_buff_active_           = rx_buff_0_; // DMA writes buffer 0 first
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

void UsartDevice::serviceInit()
{
    (void)restartReceive();
}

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
                // illegal mode!
            }
    }
}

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

void UsartDevice::handleRxEventCallback(UART_HandleTypeDef* huart, uint16_t size)
{
    for (uint8_t i = 0; i < s_count_; ++i) {
        UsartDevice* inst = s_instances_[i];
        if (huart == inst->usart_handle_) {
            if (inst->rx_buff_active_ == nullptr) {
                return;
            }

            /* 1. Ping-pong switch: hand completed buffer to upper layer, flip DMA to the other */
            uint8_t* ready_buff   = inst->rx_buff_active_;
            inst->rx_buff_active_ = (ready_buff == inst->rx_buff_0_) ? inst->rx_buff_1_ : inst->rx_buff_0_;
            inst->recv_buff_      = ready_buff;
            inst->rx_len_         = size;

            /* 2. Immediately re-arm DMA reception to eliminate blind window during parsing */
            if (inst->startReceiveToIdle() != HAL_OK) {
                inst->rx_buff_active_     = nullptr;
                inst->rx_restart_pending_ = 1;
                inst->rx_restart_failure_count_++;
            }

            /* 3. Dispatch upper-layer protocol parser on the isolated ready_buff */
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

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    bsp::UsartDevice::handleRxEventCallback(huart, Size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    bsp::UsartDevice::handleErrorCallback(huart);
}

} // extern "C"
