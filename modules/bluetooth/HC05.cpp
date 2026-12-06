/**
 * @file HC05.cpp
 * @brief HC-05 蓝牙串口通信模块实现，负责定长帧封装发送与帧头帧尾校验接收
 */
#include "HC05.hpp"

#include <cstring>

namespace mod {

/**
 * @brief 按完整配置初始化 HC-05 串口设备与接收回调
 */
bool Hc05::init(const Config& config)
{
    if (initialized_ || config.usart_handle == nullptr) {
        return false;
    }

    tx_mode_  = config.tx_mode;
    on_rx_    = config.on_rx;
    user_ctx_ = config.user_ctx;
    send_buf_.fill(0);
    recv_data_.fill(0);

    bsp::UsartDevice::Config usart_cfg{};
    usart_cfg.recv_buff_size  = kBufferSize;
    usart_cfg.usart_handle    = config.usart_handle;
    usart_cfg.device_callback = &Hc05::usartRxCallback;
    usart_cfg.owner           = this;

    if (!usart_.init(usart_cfg)) {
        return false;
    }

    initialized_ = true;
    return true;
}

/**
 * @brief 使用默认配置通过 UART 句柄初始化 HC-05
 */
bool Hc05::init(UART_HandleTypeDef* usart_handle)
{
    Config cfg{};
    cfg.usart_handle = usart_handle;
    return init(cfg);
}

/**
 * @brief 打包并发送一帧蓝牙数据（格式：[帧头][有效载荷][帧尾]）
 */
bool Hc05::sendData(const uint8_t* data, uint8_t data_num)
{
    if (!initialized_ || data == nullptr || data_num == 0U || data_num > kDataSize) {
        return false;
    }

    // 帧格式：[kFrameHead][data_num 字节载荷][kFrameEnd]
    send_buf_[0] = kFrameHead;
    std::memcpy(&send_buf_[1], data, data_num);
    send_buf_[static_cast<std::size_t>(data_num) + 1U] = kFrameEnd;

    usart_.send(send_buf_.data(), static_cast<uint16_t>(data_num + 2U), tx_mode_);
    return true;
}

/**
 * @brief 串口接收静态回调跳板，将底层回调转发给对应 Hc05 实例
 */
void Hc05::usartRxCallback(bsp::UsartDevice* dev)
{
    if (dev == nullptr) {
        return;
    }
    auto* self = static_cast<Hc05*>(dev->owner());
    if (self != nullptr) {
        self->onReceive(dev->rxBuff(), dev->rxLen());
    }
}

/**
 * @brief 解析接收到的原始串口字节流，校验帧头帧尾后提取载荷并触发用户回调
 */
void Hc05::onReceive(const uint8_t* buf, uint16_t len)
{
    if (buf == nullptr || len < kBufferSize) {
        return;
    }

    // 校验固定帧头与帧尾，合法时剥离首尾字节提取中间 kDataSize 字节数据
    if (buf[0] == kFrameHead && buf[kBufferSize - 1U] == kFrameEnd) {
        for (uint8_t i = 0; i < kDataSize; ++i) {
            recv_data_[i] = buf[i + 1U];
        }
        if (on_rx_ != nullptr) {
            on_rx_(recv_data_, user_ctx_);
        }
    }
}

} // namespace mod
