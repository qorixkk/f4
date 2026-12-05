#ifndef BSP_USART_H
#define BSP_USART_H

#include <stdint.h>
#include "main.h"

#define DEVICE_USART_CNT 3     // C板至多分配3个串口
#define USART_RXBUFF_LIMIT 256 // 如果协议需要更大的buff,请修改这里

// 模块回调函数,用于解析协议
typedef void (*usart_module_callback)(void);

/* 发送模式枚举 */
typedef enum
{
    USART_TRANSFER_NONE = 0,
    USART_TRANSFER_BLOCKING,
    USART_TRANSFER_IT,
    USART_TRANSFER_DMA,
} USART_TRANSFER_MODE;

/**
 * @brief 串口实例结构体（乒乓双缓冲 DMA + 异步错误恢复）
 * @note  recv_buff 始终指向最近一帧接收完毕的缓冲区，与原有上层模块完全兼容；
 *        DMA 后台始终写入另一块 rx_buff_active，解析期间不会被新数据覆盖。
 */
typedef struct
{
    uint8_t *recv_buff;                       // 指向最新接收完毕的缓冲区（供上层回调读取）
    uint8_t rx_buff_0[USART_RXBUFF_LIMIT];    // DMA 乒乓缓冲 0
    uint8_t rx_buff_1[USART_RXBUFF_LIMIT];    // DMA 乒乓缓冲 1
    uint8_t *rx_buff_active;                  // 当前正被 DMA 写入的缓冲区
    uint8_t recv_buff_size;                   // 模块配置的单次最大接收长度
    uint16_t rx_len;                          // 最近一帧实际接收到的字节数（HAL Size）

    UART_HandleTypeDef *usart_handle;         // 实例对应的 usart_handle
    usart_module_callback module_callback;    // 解析收到的数据的回调函数

    volatile uint8_t rx_restart_pending;      // 错误中断仅置位此标志，由任务上下文安全恢复
    uint32_t rx_error_count;                  // 累计 UART 错误中断次数（ORE/FE/NE/PE 等）
    uint32_t rx_restart_count;                // 累计成功恢复 DMA 接收次数
    uint32_t rx_restart_failure_count;        // 累计恢复失败次数（将在下一周期自动重试）
} USARTInstance;

/* usart 初始化配置结构体 */
typedef struct
{
    uint8_t recv_buff_size;                // 模块接收一包数据的大小
    UART_HandleTypeDef *usart_handle;      // 实例对应的 usart_handle
    usart_module_callback module_callback; // 解析收到的数据的回调函数
} USART_Init_Config_s;

/**
 * @brief 注册一个串口实例,返回一个串口实例指针
 *
 * @param init_config 传入串口初始化结构体
 */
USARTInstance *USARTRegister(USART_Init_Config_s *init_config);

/**
 * @brief 清理 UART/DMA 异常状态并重新启动空闲 DMA 接收（应在任务上下文调用）
 *        可用于初始化或模块离线回调中主动重启接收
 *
 * @param _instance 串口实例指针
 */
void USARTServiceInit(USARTInstance *_instance);

/**
 * @brief 串口异步错误恢复任务（建议在 10~100 Hz 周期任务如 StartDAEMONTASK 中调用）
 * @note  HAL_UART_ErrorCallback 在中断里仅置位 rx_restart_pending，本函数在任务上下文执行
 *        HAL_UART_AbortReceive + 清除 IDLE 标志 + 重启 ReceiveToIdle_DMA，失败会自动重试。
 */
void USARTRecoverTask(void);

/**
 * @brief 通过调用该函数可以发送一帧数据,需要传入一个usart实例,发送buff以及这一帧的长度
 * @note  若采用 IT/DMA 连续发送,请配合 USARTIsReady() 使用,避免覆盖在途发送。
 *
 * @param _instance 串口实例
 * @param send_buf  待发送数据的buffer
 * @param send_size how many bytes to send
 * @param mode      发送模式
 */
void USARTSend(USARTInstance *_instance, uint8_t *send_buf, uint16_t send_size, USART_TRANSFER_MODE mode);

/**
 * @brief 判断串口发送通道是否空闲（同时检查 UART gState 与 DMA 状态）
 *
 * @param _instance 要判断的串口实例
 * @return uint8_t ready 1, busy 0
 */
uint8_t USARTIsReady(USARTInstance *_instance);

#endif /* BSP_USART_H */
