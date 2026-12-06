#include "bsp_can.hpp"

#include <cstring>
#include "main.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

namespace bsp {

CanDevice* CanDevice::s_instances_[CanDevice::kMaxRegisterCount] = {nullptr};
uint8_t CanDevice::s_count_                                      = 0;
CanDevice::SendFifo CanDevice::s_can1_fifo_{};
CanDevice::SendFifo CanDevice::s_can2_fifo_{};

void CanDevice::addFilter(CanDevice* device)
{
    CAN_FilterTypeDef can_filter_conf{};
    static uint8_t can1_filter_idx = 0;
    static uint8_t can2_filter_idx = 14; // 0-13 for CAN1, 14-27 for CAN2

    can_filter_conf.FilterMode  = CAN_FILTERMODE_IDLIST;
    can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;

    if (device->can_handle_ == &hcan1) {
        can_filter_conf.FilterFIFOAssignment = (can1_filter_idx & 1U) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
    } else if (device->can_handle_ == &hcan2) {
        can_filter_conf.FilterFIFOAssignment = (can2_filter_idx & 1U) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
    }

    can_filter_conf.SlaveStartFilterBank = 14;
    can_filter_conf.FilterIdLow          = static_cast<uint32_t>(device->rx_id_) << 5;
    can_filter_conf.FilterBank           = (device->can_handle_ == &hcan1) ? (can1_filter_idx++) : (can2_filter_idx++);
    can_filter_conf.FilterActivation     = CAN_FILTER_ENABLE;

    HAL_CAN_ConfigFilter(device->can_handle_, &can_filter_conf);
}

void CanDevice::serviceInit()
{
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_TX_MAILBOX_EMPTY);

    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_TX_MAILBOX_EMPTY);
}

void CanDevice::fifoPut(CanDevice* device, SendFifo* fifo, uint8_t length)
{
    if (fifo->current_size >= kSendFifoSize) {
        LOGERROR("[bsp_can] CAN Send FIFO full! failed to add msg to FIFO. Cnt [%d]", fifo->current_size);
    }

    const uint32_t saved_basepri = __get_BASEPRI();
    __set_BASEPRI(0x50U);

    if (fifo->current_size >= kSendFifoSize) {
        fifo->front_idx = static_cast<uint8_t>((fifo->front_idx + 1U) % kSendFifoSize);
        fifo->current_size--;
    }

    FifoItem& slot  = fifo->queue[fifo->back_idx];
    std::memcpy(slot.data_buff, device->tx_buff_, kMaxDataLen);
    slot.dlc_length = length;
    slot.device     = device;

    fifo->back_idx = static_cast<uint8_t>((fifo->back_idx + 1U) % kSendFifoSize);
    fifo->current_size++;

    __set_BASEPRI(saved_basepri);
}

void CanDevice::fifoTransmit(SendFifo* fifo)
{
    const uint32_t saved_basepri = __get_BASEPRI();
    __set_BASEPRI(0x50U);

    if (fifo->current_size == 0U) {
        __set_BASEPRI(saved_basepri);
        return;
    }

    FifoItem& slot = fifo->queue[fifo->front_idx];

    CAN_TxHeaderTypeDef temp_txconf{};
    temp_txconf.StdId = slot.device->tx_id_;
    temp_txconf.IDE   = CAN_ID_STD;
    temp_txconf.RTR   = CAN_RTR_DATA;
    temp_txconf.DLC   = slot.dlc_length;

    if (HAL_CAN_AddTxMessage(slot.device->can_handle_, &temp_txconf, slot.data_buff, &slot.device->tx_mailbox_) != HAL_OK) {
        __set_BASEPRI(saved_basepri);
        return;
    }

    fifo->front_idx = static_cast<uint8_t>((fifo->front_idx + 1U) % kSendFifoSize);
    fifo->current_size--;

    __set_BASEPRI(saved_basepri);
}

bool CanDevice::init(const Config& config)
{
    if (initialized_ || config.can_handle == nullptr) {
        return false;
    }

    if (s_count_ == 0U) {
        serviceInit();
        LOGINFO("[bsp_can] CAN Service Init");
    }

    if (s_count_ >= kMaxRegisterCount) {
        while (true) {
            LOGERROR("[bsp_can] CAN instance exceeded MAX num, consider balance the load of CAN bus");
        }
    }

    for (uint8_t i = 0; i < s_count_; ++i) {
        if (s_instances_[i]->rx_id_ == config.rx_id && s_instances_[i]->can_handle_ == config.can_handle) {
            while (true) {
                LOGERROR("[bsp_can] CAN id crash ,tx [%lu] or rx [%lu] already registered",
                         static_cast<unsigned long>(config.tx_id),
                         static_cast<unsigned long>(config.rx_id));
            }
        }
    }

    can_handle_  = config.can_handle;
    tx_id_       = config.tx_id;
    tx_mailbox_  = 0;
    rx_id_       = config.rx_id;
    rx_len_      = 0;
    callback_    = config.callback;
    owner_       = config.owner;
    std::memset(tx_buff_, 0, sizeof(tx_buff_));
    std::memset(rx_buff_, 0, sizeof(rx_buff_));
    initialized_ = true;

    addFilter(this);
    s_instances_[s_count_++] = this;
    return true;
}

CanDevice* CanDevice::registerInstance(const Config& config)
{
    static CanDevice s_pool[kMaxRegisterCount];
    static uint8_t s_pool_idx = 0;

    if (s_pool_idx >= kMaxRegisterCount) {
        while (true) {
            LOGERROR("[bsp_can] CAN instance exceeded MAX num, consider balance the load of CAN bus");
        }
    }

    CanDevice* instance = &s_pool[s_pool_idx++];
    if (!instance->init(config)) {
        return nullptr;
    }
    return instance;
}

void CanDevice::transmit(uint8_t length)
{
    if (can_handle_ == &hcan1) {
        fifoPut(this, &s_can1_fifo_, length);
        fifoTransmit(&s_can1_fifo_);
    } else if (can_handle_ == &hcan2) {
        fifoPut(this, &s_can2_fifo_, length);
        fifoTransmit(&s_can2_fifo_);
    }
}

void CanDevice::transmit(const uint8_t* data, uint8_t length)
{
    if (data != nullptr && length > 0U) {
        const uint8_t copy_len = (length > kMaxDataLen) ? kMaxDataLen : length;
        std::memcpy(tx_buff_, data, copy_len);
    }
    transmit(length);
}

void CanDevice::handleRxFifoCallback(CAN_HandleTypeDef* hcan, uint32_t fifo)
{
    CAN_RxHeaderTypeDef rxconf{};
    uint8_t can_rx_buff[kMaxDataLen];

    while (HAL_CAN_GetRxFifoFillLevel(hcan, fifo) != 0U) {
        HAL_CAN_GetRxMessage(hcan, fifo, &rxconf, can_rx_buff);
        for (uint8_t i = 0; i < s_count_; ++i) {
            CanDevice* dev = s_instances_[i];
            if (hcan == dev->can_handle_ && rxconf.StdId == dev->rx_id_) {
                if (dev->callback_ != nullptr) {
                    dev->rx_len_ = static_cast<uint8_t>(rxconf.DLC);
                    std::memcpy(dev->rx_buff_, can_rx_buff, rxconf.DLC);
                    dev->callback_(dev);
                }
                break;
            }
        }
    }
}

void CanDevice::handleTxMailboxComplete(CAN_HandleTypeDef* hcan)
{
    fifoTransmit((hcan == &hcan1) ? &s_can1_fifo_ : &s_can2_fifo_);
}

} // namespace bsp

extern "C" {

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleRxFifoCallback(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleRxFifoCallback(hcan, CAN_RX_FIFO1);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleTxMailboxComplete(hcan);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleTxMailboxComplete(hcan);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleTxMailboxComplete(hcan);
}

} // extern "C"
