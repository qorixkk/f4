/**
 * @file erictool.c
 * @brief EricTool / VOFA+ JustFloat 波形遥测与在线调参模块实现（纯 C11）
 */

#include "erictool.h"
#include "cmsis_gcc.h"
#include <math.h>
#include <string.h>

static EricToolInstance erictool_pool[ERICTOOL_MAX_INSTANCES];
static EricToolInstance *uart_active_inst = NULL;
static EricToolInstance *usb_active_inst = NULL;

static inline uint32_t erictool_enter_critical(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return primask;
}

static inline void erictool_exit_critical(uint32_t primask)
{
    __DMB();
    __set_PRIMASK(primask);
}

/**
 * @brief 解析单条 "name:value#" 指令，支持可选 +/- 号与小数；非法帧返回 false
 */
static bool erictool_parse_one_cmd(const uint8_t *data,
                                   uint16_t len,
                                   const char *const *names,
                                   uint8_t count,
                                   int32_t *out_index,
                                   float *out_value)
{
    if (data == NULL || names == NULL || count == 0U || len == 0U)
    {
        return false;
    }

    uint16_t name_len = 0U;
    while (name_len < len && name_len < ERICTOOL_MAX_NAME_LEN &&
           data[name_len] != (uint8_t)':' && data[name_len] != 0U)
    {
        name_len++;
    }
    if (name_len == 0U || name_len >= len || name_len >= ERICTOOL_MAX_NAME_LEN ||
        data[name_len] != (uint8_t)':')
    {
        return false;
    }

    int32_t matched_index = -1;
    for (uint8_t i = 0U; i < count; i++)
    {
        if (names[i] != NULL && strlen(names[i]) == name_len &&
            memcmp(data, names[i], name_len) == 0)
        {
            matched_index = (int32_t)i;
            break;
        }
    }
    if (matched_index < 0)
    {
        return false;
    }

    uint16_t cursor = (uint16_t)(name_len + 1U);
    float sign = 1.0f;
    if (cursor < len && (data[cursor] == (uint8_t)'-' || data[cursor] == (uint8_t)'+'))
    {
        if (data[cursor] == (uint8_t)'-')
        {
            sign = -1.0f;
        }
        cursor++;
    }

    float value = 0.0f;
    float decimal_scale = 1.0f;
    bool has_dot = false;
    bool has_digit = false;
    while (cursor < len && data[cursor] != (uint8_t)'#')
    {
        const uint8_t ch = data[cursor++];
        if (ch == (uint8_t)'.' && !has_dot)
        {
            has_dot = true;
        }
        else if (ch >= (uint8_t)'0' && ch <= (uint8_t)'9')
        {
            has_digit = true;
            if (has_dot)
            {
                decimal_scale *= 0.1f;
                value += (float)(ch - (uint8_t)'0') * decimal_scale;
            }
            else
            {
                value = value * 10.0f + (float)(ch - (uint8_t)'0');
            }
            if (!isfinite(value))
            {
                return false;
            }
        }
        else
        {
            return false;
        }
    }

    if (cursor >= len || data[cursor] != (uint8_t)'#' || !has_digit)
    {
        return false;
    }

    const float final_val = sign * value;
    if (!isfinite(final_val))
    {
        return false;
    }

    *out_index = matched_index;
    *out_value = final_val;
    return true;
}

static void erictool_uart_rx_callback(void)
{
    if (uart_active_inst == NULL || uart_active_inst->usart == NULL)
    {
        return;
    }
    EricToolFeedRxBytes(uart_active_inst,
                        uart_active_inst->usart->recv_buff,
                        uart_active_inst->usart->recv_buff_size);
}

static void erictool_usb_rx_callback(uint16_t recv_len)
{
    if (usb_active_inst == NULL || usb_active_inst->usb_rx_buff == NULL)
    {
        return;
    }
    EricToolFeedRxBytes(usb_active_inst, usb_active_inst->usb_rx_buff, recv_len);
}

void EricToolFeedRxBytes(EricToolInstance *inst, const uint8_t *data, uint16_t len)
{
    if (inst == NULL || !inst->initialized || data == NULL || len == 0U ||
        inst->param_count == 0U || inst->param_names == NULL)
    {
        return;
    }

    /* 支持一次接收缓冲中包含多条以 '#' 结尾的指令，跳过前导空白/换行/NUL */
    uint16_t pos = 0U;
    while (pos < len)
    {
        while (pos < len && (data[pos] == 0U || data[pos] == (uint8_t)' ' ||
                             data[pos] == (uint8_t)'\r' || data[pos] == (uint8_t)'\n' ||
                             data[pos] == (uint8_t)'\t'))
        {
            pos++;
        }
        if (pos >= len)
        {
            break;
        }

        uint16_t end = pos;
        while (end < len && data[end] != (uint8_t)'#' && data[end] != 0U)
        {
            end++;
        }
        if (end >= len || data[end] != (uint8_t)'#')
        {
            break;
        }

        const uint16_t cmd_len = (uint16_t)(end - pos + 1U);
        int32_t parsed_index = -1;
        float parsed_value = 0.0f;
        if (erictool_parse_one_cmd(&data[pos], cmd_len, inst->param_names,
                                   inst->param_count, &parsed_index, &parsed_value))
        {
            const uint32_t primask = erictool_enter_critical();
            inst->last_param_index = parsed_index;
            inst->last_param_value = parsed_value;
            inst->has_new_param = true;
            if (inst->param_ptrs != NULL && inst->param_ptrs[parsed_index] != NULL)
            {
                *(inst->param_ptrs[parsed_index]) = parsed_value;
            }
            erictool_exit_critical(primask);

            if (inst->on_param_cb != NULL)
            {
                inst->on_param_cb(parsed_index, parsed_value);
            }
        }

        pos = (uint16_t)(end + 1U);
    }
}

EricToolInstance *EricToolRegister(const EricTool_Init_Config_s *config)
{
    if (config == NULL)
    {
        return NULL;
    }
    if (config->param_count > 0U && config->param_names == NULL)
    {
        return NULL;
    }

    EricToolInstance *inst = NULL;
    if (config->transport == ERICTOOL_TRANSPORT_UART)
    {
        if (config->usart_handle == NULL || uart_active_inst != NULL)
        {
            return NULL;
        }
        inst = &erictool_pool[0];
    }
    else if (config->transport == ERICTOOL_TRANSPORT_USB)
    {
        if (usb_active_inst != NULL)
        {
            return NULL;
        }
        inst = &erictool_pool[1];
    }
    else
    {
        return NULL;
    }

    memset(inst, 0, sizeof(*inst));
    inst->transport = config->transport;
    inst->param_count = config->param_count;
    inst->param_names = config->param_names;
    inst->param_ptrs = config->param_ptrs;
    inst->on_param_cb = config->on_param_cb;
    inst->frame_tail = (config->frame_tail != 0U) ? config->frame_tail : ERICTOOL_DEFAULT_FRAME_TAIL;
    inst->last_param_index = -1;
    inst->last_param_value = 0.0f;
    inst->has_new_param = false;

    if (config->transport == ERICTOOL_TRANSPORT_UART)
    {
        inst->usart_tx_mode = (config->usart_tx_mode != USART_TRANSFER_NONE)
                                  ? config->usart_tx_mode
                                  : USART_TRANSFER_DMA;

        uint8_t rx_size = (config->usart_rx_buff_size != 0U) ? config->usart_rx_buff_size : 128U;
        if (rx_size > (uint8_t)(USART_RXBUFF_LIMIT - 1U))
        {
            rx_size = (uint8_t)(USART_RXBUFF_LIMIT - 1U);
        }

        uart_active_inst = inst;
        inst->initialized = true;

        USART_Init_Config_s usart_conf = {
            .recv_buff_size = rx_size,
            .usart_handle = config->usart_handle,
            .module_callback = erictool_uart_rx_callback,
        };
        inst->usart = USARTRegister(&usart_conf);
    }
    else
    {
        usb_active_inst = inst;
        inst->initialized = true;

        USB_Init_Config_s usb_conf = {
            .tx_cbk = NULL,
            .rx_cbk = erictool_usb_rx_callback,
        };
        inst->usb_rx_buff = USBInit(usb_conf);
    }

    return inst;
}

bool EricToolSetChannels(EricToolInstance *inst,
                         const volatile float *const *channels,
                         uint8_t count)
{
    if (inst == NULL || !inst->initialized || count > ERICTOOL_MAX_CHANNELS ||
        (count != 0U && channels == NULL))
    {
        return false;
    }
    for (uint8_t i = 0U; i < count; i++)
    {
        if (channels[i] == NULL)
        {
            return false;
        }
    }

    const uint32_t primask = erictool_enter_critical();
    for (uint8_t i = 0U; i < count; i++)
    {
        inst->channels[i] = channels[i];
    }
    inst->channel_count = count;
    erictool_exit_critical(primask);
    return true;
}

bool EricToolSend(EricToolInstance *inst)
{
    if (inst == NULL || !inst->initialized)
    {
        return false;
    }

    const volatile float *snapshot[ERICTOOL_MAX_CHANNELS];
    const uint32_t primask = erictool_enter_critical();
    const uint8_t count = (inst->channel_count <= ERICTOOL_MAX_CHANNELS)
                              ? inst->channel_count
                              : ERICTOOL_MAX_CHANNELS;
    for (uint8_t i = 0U; i < count; i++)
    {
        snapshot[i] = inst->channels[i];
    }
    erictool_exit_critical(primask);

    if (count == 0U)
    {
        return false;
    }

    if (inst->transport == ERICTOOL_TRANSPORT_UART)
    {
        if (inst->usart == NULL)
        {
            return false;
        }
        if (inst->usart_tx_mode != USART_TRANSFER_BLOCKING && !USARTIsReady(inst->usart))
        {
            return false;
        }
    }

    for (uint8_t i = 0U; i < count; i++)
    {
        const float val = (snapshot[i] != NULL) ? *snapshot[i] : 0.0f;
        memcpy(inst->tx_buff + (size_t)i * sizeof(float), &val, sizeof(float));
    }
    const size_t payload_bytes = (size_t)count * sizeof(float);
    memcpy(inst->tx_buff + payload_bytes, &inst->frame_tail, sizeof(inst->frame_tail));
    const uint16_t frame_len = (uint16_t)(payload_bytes + sizeof(inst->frame_tail));

    if (inst->transport == ERICTOOL_TRANSPORT_UART)
    {
        USARTSend(inst->usart, inst->tx_buff, frame_len, inst->usart_tx_mode);
        return true;
    }

    USBTransmit(inst->tx_buff, frame_len);
    return true;
}

bool EricToolPopParam(EricToolInstance *inst, int32_t *out_index, float *out_value)
{
    if (inst == NULL || !inst->initialized || out_index == NULL || out_value == NULL)
    {
        return false;
    }

    bool popped = false;
    const uint32_t primask = erictool_enter_critical();
    if (inst->has_new_param)
    {
        *out_index = inst->last_param_index;
        *out_value = inst->last_param_value;
        inst->has_new_param = false;
        popped = true;
    }
    erictool_exit_critical(primask);
    return popped;
}

int32_t EricToolGetLastParamIndex(const EricToolInstance *inst)
{
    return (inst != NULL && inst->initialized) ? inst->last_param_index : -1;
}

float EricToolGetLastParamValue(const EricToolInstance *inst)
{
    return (inst != NULL && inst->initialized) ? inst->last_param_value : 0.0f;
}
