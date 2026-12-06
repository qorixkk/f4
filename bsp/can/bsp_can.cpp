/**
 * @file bsp_can.cpp
 * @brief BSP 层 CAN 总线驱动实现，支持 CAN1/CAN2 硬件过滤器分配、软件发送 FIFO 队列与接收中断分发。
 */

#include "bsp_can.hpp"

#include <cstring>
#include "main.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

namespace bsp {

/// 已注册的 CAN 设备实例指针表
CanDevice* CanDevice::s_instances_[CanDevice::kMaxRegisterCount] = {nullptr};
/// 当前已注册的 CAN 设备总数
uint8_t CanDevice::s_count_                                      = 0;
/// CAN1 软件发送环形队列
CanDevice::SendFifo CanDevice::s_can1_fifo_{};
/// CAN2 软件发送环形队列
CanDevice::SendFifo CanDevice::s_can2_fifo_{};

/**
 * @brief 为指定 CAN 设备配置硬件接收过滤器并分配至对应接收 FIFO。
 * @param device 待配置过滤器的 CAN 设备实例指针。
 */
void CanDevice::addFilter(CanDevice* device)
{
    CAN_FilterTypeDef can_filter_conf{};
    static uint8_t can1_filter_idx = 0;
    static uint8_t can2_filter_idx = 14; // STM32F4 共有 28 个过滤器组：0~13 分配给 CAN1，14~27 分配给 CAN2

    // 采用 16 位列表模式，精确匹配标准帧 ID
    can_filter_conf.FilterMode  = CAN_FILTERMODE_IDLIST;
    can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;

    // 按过滤器编号奇偶交替路由至 FIFO0 / FIFO1，均衡双接收 FIFO 负载
    if (device->can_handle_ == &hcan1) {
        can_filter_conf.FilterFIFOAssignment = (can1_filter_idx & 1U) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
    } else if (device->can_handle_ == &hcan2) {
        can_filter_conf.FilterFIFOAssignment = (can2_filter_idx & 1U) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
    }

    // 设定从机 CAN2 的起始过滤器组编号为 14
    can_filter_conf.SlaveStartFilterBank = 14;
    // 16 位标准帧 ID 位于寄存器高 11 位（bit[15:5]），因此需左移 5 位对齐
    can_filter_conf.FilterIdLow          = static_cast<uint32_t>(device->rx_id_) << 5;
    can_filter_conf.FilterBank           = (device->can_handle_ == &hcan1) ? (can1_filter_idx++) : (can2_filter_idx++);
    can_filter_conf.FilterActivation     = CAN_FILTER_ENABLE;

    HAL_CAN_ConfigFilter(device->can_handle_, &can_filter_conf);
}

/**
 * @brief 启动 CAN1 与 CAN2 外设并使能接收 FIFO 挂起中断及发送邮箱空中断。
 */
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

/**
 * @brief 将待发送报文写入对应总线的软件发送环形 FIFO（队列满时覆盖最旧报文）。
 * @param device 发起发送的 CAN 设备实例。
 * @param fifo 目标总线的发送环形队列指针。
 * @param length 数据帧有效载荷长度（DLC，单位：字节）。
 */
void CanDevice::fifoPut(CanDevice* device, SendFifo* fifo, uint8_t length)
{
    if (fifo->current_size >= kSendFifoSize) {
        LOGERROR("[bsp_can] CAN Send FIFO full! failed to add msg to FIFO. Cnt [%d]", fifo->current_size);
    }

    // 通过 BASEPRI=0x50（对应抢占优先级 >= 5）屏蔽 CAN/RTOS 中断，保护环形队列读写原子性
    const uint32_t saved_basepri = __get_BASEPRI();
    __set_BASEPRI(0x50U);

    // 队列已满时丢弃队首最旧报文，为新报文腾出槽位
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

    // 恢复进入临界区前的 BASEPRI 屏蔽级别
    __set_BASEPRI(saved_basepri);
}

/**
 * @brief 从软件发送环形 FIFO 队首取出一条报文并尝试压入 CAN 硬件发送邮箱。
 * @param fifo 目标总线的发送环形队列指针。
 */
void CanDevice::fifoTransmit(SendFifo* fifo)
{
    // 临界区保护，防止任务上下文与 TxMailboxComplete 中断并发出队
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

    // 若三个硬件发送邮箱均满则保留队首报文，等待发送完成中断再次触发出队
    if (HAL_CAN_AddTxMessage(slot.device->can_handle_, &temp_txconf, slot.data_buff, &slot.device->tx_mailbox_) != HAL_OK) {
        __set_BASEPRI(saved_basepri);
        return;
    }

    fifo->front_idx = static_cast<uint8_t>((fifo->front_idx + 1U) % kSendFifoSize);
    fifo->current_size--;

    __set_BASEPRI(saved_basepri);
}

/**
 * @brief 初始化并注册当前 CAN 设备实例，自动配置硬件过滤器。
 * @param config CAN 设备初始化配置参数。
 * @return 初始化成功返回 true；已初始化或句柄无效返回 false。
 */
bool CanDevice::init(const Config& config)
{
    if (initialized_ || config.can_handle == nullptr) {
        return false;
    }

    // 首个设备注册时统一启动 CAN1/CAN2 外设及中断
    if (s_count_ == 0U) {
        serviceInit();
        LOGINFO("[bsp_can] CAN Service Init");
    }

    if (s_count_ >= kMaxRegisterCount) {
        while (true) {
            LOGERROR("[bsp_can] CAN instance exceeded MAX num, consider balance the load of CAN bus");
        }
    }

    // 检查同一总线上是否存在重复的接收 ID，避免中断回调冲突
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

/**
 * @brief 从静态对象池分配并初始化一个 CAN 设备实例。
 * @param config CAN 设备初始化配置参数。
 * @return 成功时返回设备实例指针；初始化失败时返回 nullptr。
 */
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

/**
 * @brief 将当前设备 tx_buff_ 中的数据入队并触发非阻塞发送。
 * @param length 发送数据字节数（DLC）。
 */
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

/**
 * @brief 拷贝外部数据到 tx_buff_ 并触发非阻塞发送。
 * @param data 待发送数据缓冲区指针。
 * @param length 发送数据字节数（最大限制为 kMaxDataLen）。
 */
void CanDevice::transmit(const uint8_t* data, uint8_t length)
{
    if (data != nullptr && length > 0U) {
        const uint8_t copy_len = (length > kMaxDataLen) ? kMaxDataLen : length;
        std::memcpy(tx_buff_, data, copy_len);
    }
    transmit(length);
}

/**
 * @brief 处理 CAN 接收 FIFO 挂起中断，按总线句柄与标准帧 ID 分发至对应设备回调。
 * @param hcan 触发中断的 CAN 句柄。
 * @param fifo 触发中断的接收 FIFO 编号（CAN_RX_FIFO0 或 CAN_RX_FIFO1）。
 */
void CanDevice::handleRxFifoCallback(CAN_HandleTypeDef* hcan, uint32_t fifo)
{
    CAN_RxHeaderTypeDef rxconf{};
    uint8_t can_rx_buff[kMaxDataLen];

    // 循环清空硬件接收 FIFO 中的所有待读报文，防止多帧连续到达时漏帧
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

/**
 * @brief 处理 CAN 发送邮箱空中断，继续从对应总线的软件 FIFO 发送后续排队报文。
 * @param hcan 触发发送完成中断的 CAN 句柄。
 */
void CanDevice::handleTxMailboxComplete(CAN_HandleTypeDef* hcan)
{
    fifoTransmit((hcan == &hcan1) ? &s_can1_fifo_ : &s_can2_fifo_);
}

} // namespace bsp

extern "C" {

/**
 * @brief HAL 库 CAN 接收 FIFO0 报文挂起中断回调。
 * @param hcan 触发中断的 CAN 句柄。
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleRxFifoCallback(hcan, CAN_RX_FIFO0);
}

/**
 * @brief HAL 库 CAN 接收 FIFO1 报文挂起中断回调。
 * @param hcan 触发中断的 CAN 句柄。
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleRxFifoCallback(hcan, CAN_RX_FIFO1);
}

/**
 * @brief HAL 库 CAN 发送邮箱 0 发送完成中断回调。
 * @param hcan 触发中断的 CAN 句柄。
 */
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleTxMailboxComplete(hcan);
}

/**
 * @brief HAL 库 CAN 发送邮箱 1 发送完成中断回调。
 * @param hcan 触发中断的 CAN 句柄。
 */
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleTxMailboxComplete(hcan);
}

/**
 * @brief HAL 库 CAN 发送邮箱 2 发送完成中断回调。
 * @param hcan 触发中断的 CAN 句柄。
 */
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CanDevice::handleTxMailboxComplete(hcan);
}

} // extern "C"
