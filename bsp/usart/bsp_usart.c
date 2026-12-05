/**
 * @file bsp_usart.c
 * @brief 串口 BSP 实现：DMA + IDLE 乒乓双缓冲接收与任务上下文异步错误恢复
 *
 * 改进要点（参考 MermaidFAR/H7_BSP 范式并适配 STM32F407）：
 *   1. 双缓冲切换：HAL_UARTEx_RxEventCallback 中先切缓冲区并立即重开 DMA，再调用上层解析回调，
 *      避免高波特率/高频帧下解析期间数据被新 DMA 覆盖或丢帧；
 *   2. 防 IDLEIE 竞态：启动 HAL_UARTEx_ReceiveToIdle_DMA + 关闭 DMA_IT_HT 放在短临界区内，
 *      防止启动中途被错误中断抢占导致 IDLE 中断异常重入；
 *   3. 中断外异步恢复：HAL_UART_ErrorCallback 不在 ISR 里硬重启 HAL，仅置位 rx_restart_pending，
 *      交由 USARTRecoverTask() 在任务上下文执行 HAL_UART_AbortReceive + 清 IDLE + 重启，并自动重试。
 */

#include "bsp_usart.h"
#include "bsp_log.h"
#include "cmsis_gcc.h"
#include <string.h>

static uint8_t idx = 0;
static USARTInstance usart_pool[DEVICE_USART_CNT];
static USARTInstance *usart_instance[DEVICE_USART_CNT] = {NULL};

static inline uint32_t usart_enter_critical(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return primask;
}

static inline void usart_exit_critical(uint32_t primask)
{
    __DMB();
    __set_PRIMASK(primask);
}

/**
 * @brief 在临界区保护下启动空闲 DMA 接收并关闭半传输（HT）中断
 */
static HAL_StatusTypeDef usart_start_receive_to_idle(USARTInstance *_instance)
{
    if (_instance == NULL || _instance->usart_handle == NULL ||
        _instance->usart_handle->hdmarx == NULL || _instance->rx_buff_active == NULL)
    {
        return HAL_ERROR;
    }

    const uint32_t primask = usart_enter_critical();
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(
        _instance->usart_handle,
        _instance->rx_buff_active,
        _instance->recv_buff_size);
    if (status == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(_instance->usart_handle->hdmarx, DMA_IT_HT);
    }
    usart_exit_critical(primask);
    return status;
}

/**
 * @brief 在任务上下文彻底清理 UART/DMA 状态并重启双缓冲 DMA 接收
 */
static uint8_t usart_restart_receive(USARTInstance *_instance)
{
    if (_instance == NULL || _instance->usart_handle == NULL ||
        _instance->usart_handle->hdmarx == NULL)
    {
        return 0;
    }

    UART_HandleTypeDef *huart = _instance->usart_handle;

    const uint32_t primask = usart_enter_critical();
    _instance->rx_restart_pending = 0;
    _instance->rx_buff_active = NULL;
    usart_exit_critical(primask);

    if (HAL_UART_AbortReceive(huart) != HAL_OK)
    {
        _instance->rx_restart_pending = 1;
        _instance->rx_restart_failure_count++;
        return 0;
    }

    /* AbortReceive 已停掉旧 DMA 并清除错误位，这里再清一次 IDLE 标志防止旧空闲中断抢跑 */
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    huart->ErrorCode = HAL_UART_ERROR_NONE;

    _instance->rx_buff_active = _instance->rx_buff_0;
    if (usart_start_receive_to_idle(_instance) != HAL_OK)
    {
        _instance->rx_buff_active = NULL;
        _instance->rx_restart_pending = 1;
        _instance->rx_restart_failure_count++;
        return 0;
    }

    _instance->rx_restart_count++;
    return 1;
}

void USARTServiceInit(USARTInstance *_instance)
{
    (void)usart_restart_receive(_instance);
}

void USARTRecoverTask(void)
{
    for (uint8_t i = 0; i < idx; ++i)
    {
        if (usart_instance[i] != NULL && usart_instance[i]->rx_restart_pending)
        {
            if (usart_restart_receive(usart_instance[i]))
            {
                LOGWARNING("[bsp_usart] USART idx [%d] recovered (err=%lu, ok=%lu)",
                           i,
                           (unsigned long)usart_instance[i]->rx_error_count,
                           (unsigned long)usart_instance[i]->rx_restart_count);
            }
        }
    }
}

USARTInstance *USARTRegister(USART_Init_Config_s *init_config)
{
    if (idx >= DEVICE_USART_CNT) // 超过最大实例数
        while (1)
            LOGERROR("[bsp_usart] USART exceed max instance count!");

    for (uint8_t i = 0; i < idx; i++) // 检查是否已经注册过
        if (usart_instance[i]->usart_handle == init_config->usart_handle)
            while (1)
                LOGERROR("[bsp_usart] USART instance already registered!");

    USARTInstance *instance = &usart_pool[idx];
    memset(instance, 0, sizeof(USARTInstance));

    instance->usart_handle = init_config->usart_handle;
    instance->recv_buff_size = init_config->recv_buff_size;
    instance->module_callback = init_config->module_callback;
    instance->recv_buff = instance->rx_buff_1;      // 首帧前先指向空闲缓冲 1，保证指针非空
    instance->rx_buff_active = instance->rx_buff_0; // DMA 首次写入缓冲 0

    usart_instance[idx++] = instance;
    USARTServiceInit(instance);
    return instance;
}

void USARTSend(USARTInstance *_instance, uint8_t *send_buf, uint16_t send_size, USART_TRANSFER_MODE mode)
{
    if (_instance == NULL || _instance->usart_handle == NULL || send_buf == NULL || send_size == 0)
        return;

    switch (mode)
    {
    case USART_TRANSFER_BLOCKING:
        HAL_UART_Transmit(_instance->usart_handle, send_buf, send_size, 100);
        break;
    case USART_TRANSFER_IT:
        HAL_UART_Transmit_IT(_instance->usart_handle, send_buf, send_size);
        break;
    case USART_TRANSFER_DMA:
        if (_instance->usart_handle->hdmatx == NULL)
            HAL_UART_Transmit(_instance->usart_handle, send_buf, send_size, 100);
        else
            HAL_UART_Transmit_DMA(_instance->usart_handle, send_buf, send_size);
        break;
    default:
        while (1)
            ; // illegal mode!
        break;
    }
}

/* 串口空闲时 gState 为 HAL_UART_STATE_READY (0x20U)；有 TX DMA 时同步检查 DMA 就绪 */
uint8_t USARTIsReady(USARTInstance *_instance)
{
    if (_instance == NULL || _instance->usart_handle == NULL)
        return 0;
    if (_instance->usart_handle->gState != HAL_UART_STATE_READY)
        return 0;
    if (_instance->usart_handle->hdmatx != NULL &&
        _instance->usart_handle->hdmatx->State != HAL_DMA_STATE_READY)
        return 0;
    return 1;
}

/**
 * @brief DMA/IDLE 接收完成中断回调：先切换乒乓缓冲并立即重启 DMA，再分发上层回调
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    for (uint8_t i = 0; i < idx; ++i)
    {
        USARTInstance *inst = usart_instance[i];
        if (huart == inst->usart_handle)
        {
            if (inst->rx_buff_active == NULL)
            {
                return;
            }

            /* 1. 乒乓切换：刚收完的缓冲交给上层，另一块立即切给 DMA 接收下一帧 */
            uint8_t *ready_buff = inst->rx_buff_active;
            inst->rx_buff_active = (ready_buff == inst->rx_buff_0)
                                       ? inst->rx_buff_1
                                       : inst->rx_buff_0;
            inst->recv_buff = ready_buff;
            inst->rx_len = Size;

            /* 2. 立即重开 DMA 接收，消除解析期间的接收盲窗 */
            if (usart_start_receive_to_idle(inst) != HAL_OK)
            {
                inst->rx_buff_active = NULL;
                inst->rx_restart_pending = 1;
                inst->rx_restart_failure_count++;
            }

            /* 3. 分发上层协议解析（此时读取的是独立的 ready_buff，不会被 DMA 踩踏） */
            if (inst->module_callback != NULL)
            {
                inst->module_callback();
                if (Size > 0U && Size <= USART_RXBUFF_LIMIT)
                {
                    memset(ready_buff, 0, Size);
                }
            }
            return;
        }
    }
}

/**
 * @brief UART 错误中断回调（ORE / FE / NE / PE 等）
 * @note  不在 ISR 中硬重启 HAL，仅记录故障并置位 rx_restart_pending，
 *        交由任务上下文的 USARTRecoverTask() 安全清理并持续重试。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0; i < idx; ++i)
    {
        USARTInstance *inst = usart_instance[i];
        if (huart == inst->usart_handle)
        {
            inst->rx_buff_active = NULL;
            inst->rx_restart_pending = 1;
            inst->rx_error_count++;
            return;
        }
    }
}
