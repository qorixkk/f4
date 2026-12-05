/**
 * @file erictool.h
 * @brief EricTool / VOFA+ JustFloat 波形遥测与在线调参模块（纯 C11 适配自 MermaidFAR/H7_BSP）
 *
 * 功能概览：
 *   - 上行（波形绘图）：按 VOFA+ JustFloat 协议发送 N 个单精度 float + 4 字节帧尾（默认 0x7F800000），
 *     支持最多 24 个通道，直接绑定变量地址（const volatile float *），周期调用 EricToolSend() 即可刷新。
 *   - 下行（在线调参）：解析上位机文本指令 "name:value#"（支持正负号与小数，忽略尾部空白/换行），
 *     支持三种使用方式：
 *       1. 自动写入：配置 param_ptrs[i]，匹配后自动把解析值写入目标 float 变量；
 *       2. 轮询消费：调用 EricToolPopParam() 原子取出最新一条 (index, value)；
 *       3. 回调通知：配置 on_param_cb，收到合法指令后立即触发回调（运行在接收中断上下文，勿阻塞）。
 *   - 传输链路：统一支持本工程的 UART（经 bsp_usart DMA 发送/IDLE 接收）与 USB CDC（经 bsp_usb）。
 *
 * @note USB Full-Speed 单包最大 64 字节，若走 USB CDC 且希望单包发完，建议通道数 <= 15（15*4+4 = 64 B）。
 *       若工程已将 USB VCP 分配给视觉（VISION_USE_VCP），调参工具请选用空闲 UART。
 */

#ifndef ERICTOOL_H
#define ERICTOOL_H

#include "bsp_usart.h"
#include "bsp_usb.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief 最多同时注册的 EricTool 实例数（UART 与 USB 各最多 1 路） */
#define ERICTOOL_MAX_INSTANCES 2U

/** @brief 单实例最大 JustFloat 浮点通道数 */
#define ERICTOOL_MAX_CHANNELS 24U

/** @brief 单条调参指令变量名最大字节数（不含 ':'） */
#define ERICTOOL_MAX_NAME_LEN 64U

/** @brief VOFA+ JustFloat 默认帧尾（IEEE-754 +Inf：00 00 80 7F 小端） */
#define ERICTOOL_DEFAULT_FRAME_TAIL 0x7F800000U

/** @brief 发送缓冲区大小（字节） */
#define ERICTOOL_TX_BUFFER_SIZE (ERICTOOL_MAX_CHANNELS * sizeof(float) + sizeof(uint32_t))

/** @brief 传输链路类型 */
typedef enum
{
    ERICTOOL_TRANSPORT_UART = 0, /**< 串口 DMA + IDLE 模式（经 bsp_usart） */
    ERICTOOL_TRANSPORT_USB,      /**< USB 虚拟串口模式（经 bsp_usb） */
} EricToolTransport_e;

/**
 * @brief 调参指令解析成功回调函数类型（在 RX 中断上下文触发，严禁阻塞）
 * @param index 命中参数字典的下标
 * @param value 解析得到的浮点数值
 */
typedef void (*EricToolParamCallback_t)(int32_t index, float value);

/**
 * @brief EricTool 初始化配置结构体
 */
typedef struct
{
    EricToolTransport_e transport;   /**< 传输方式：UART 或 USB CDC */
    UART_HandleTypeDef *usart_handle;/**< UART 句柄（transport == ERICTOOL_TRANSPORT_UART 时必填） */
    USART_TRANSFER_MODE usart_tx_mode;/**< UART 发送模式（默认 USART_TRANSFER_DMA；传 USART_TRANSFER_NONE 自动取 DMA） */
    uint8_t usart_rx_buff_size;      /**< UART 接收缓冲大小（0 时默认 128 字节，上限 USART_RXBUFF_LIMIT） */

    uint8_t param_count;             /**< 可调参数字典条数（0 表示仅上行绘图、不解析下行调参） */
    const char *const *param_names;  /**< 参数名字符串数组，长度 >= param_count */
    volatile float *const *param_ptrs;/**< 可选：自动写入的目标 float 指针数组（可为 NULL 或单个元素为 NULL） */
    EricToolParamCallback_t on_param_cb; /**< 可选：收到有效调参指令后的回调（可为 NULL） */

    uint32_t frame_tail;             /**< JustFloat 帧尾（0 时自动使用 ERICTOOL_DEFAULT_FRAME_TAIL） */
} EricTool_Init_Config_s;

/**
 * @brief EricTool 运行时实例结构体
 */
typedef struct
{
    EricToolTransport_e transport;
    USARTInstance *usart;
    USART_TRANSFER_MODE usart_tx_mode;
    uint8_t *usb_rx_buff;

    uint8_t param_count;
    const char *const *param_names;
    volatile float *const *param_ptrs;
    EricToolParamCallback_t on_param_cb;

    uint32_t frame_tail;
    uint8_t tx_buff[ERICTOOL_TX_BUFFER_SIZE];

    const volatile float *channels[ERICTOOL_MAX_CHANNELS];
    uint8_t channel_count;

    volatile int32_t last_param_index;
    volatile float last_param_value;
    volatile bool has_new_param;
    bool initialized;
} EricToolInstance;

/**
 * @brief 注册并初始化一个 EricTool 实例
 * @param config 初始化配置指针
 * @return 成功返回实例指针；参数非法或同传输类型重复注册返回 NULL
 */
EricToolInstance *EricToolRegister(const EricTool_Init_Config_s *config);

/**
 * @brief 绑定上行 JustFloat 遥测通道指针数组（中断安全，可运行时动态重绑）
 * @param inst     EricTool 实例指针
 * @param channels 指向待观测 float 变量的指针数组
 * @param count    通道数（0 ~ ERICTOOL_MAX_CHANNELS）
 * @return 绑定成功返回 true；参数非法或包含 NULL 指针返回 false
 */
bool EricToolSetChannels(EricToolInstance *inst,
                         const volatile float *const *channels,
                         uint8_t count);

/**
 * @brief 打包当前通道最新值并发送一帧 JustFloat 数据
 * @param inst EricTool 实例指针
 * @return true 已提交发送；false 未初始化、通道数为 0 或 UART 正在发送（忙时跳过不阻塞）
 */
bool EricToolSend(EricToolInstance *inst);

/**
 * @brief 原子读取并消费最新一条下行调参指令（适合在任务循环中轮询处理）
 * @param inst      EricTool 实例指针
 * @param out_index 输出命中的参数下标
 * @param out_value 输出解析到的浮点值
 * @return true 存在新指令并已取出；false 当前无新指令
 */
bool EricToolPopParam(EricToolInstance *inst, int32_t *out_index, float *out_value);

/**
 * @brief 查询最近一次解析结果（不清除新指令标志；未命中过返回 -1）
 */
int32_t EricToolGetLastParamIndex(const EricToolInstance *inst);

/**
 * @brief 查询最近一次解析到的浮点值（不清除新指令标志）
 */
float EricToolGetLastParamValue(const EricToolInstance *inst);

/**
 * @brief 手动喂入一段原始下行字节流进行 "name:value#" 解析（供自定义链路或离线测试复用）
 */
void EricToolFeedRxBytes(EricToolInstance *inst, const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* ERICTOOL_H */
