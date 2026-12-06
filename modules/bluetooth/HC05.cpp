#include "HC05.hpp"

#include <cstring>

namespace mod {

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

bool Hc05::init(UART_HandleTypeDef* usart_handle)
{
    Config cfg{};
    cfg.usart_handle = usart_handle;
    return init(cfg);
}

bool Hc05::sendData(const uint8_t* data, uint8_t data_num)
{
    if (!initialized_ || data == nullptr || data_num == 0U || data_num > kDataSize) {
        return false;
    }

    send_buf_[0] = kFrameHead;
    std::memcpy(&send_buf_[1], data, data_num);
    send_buf_[static_cast<std::size_t>(data_num) + 1U] = kFrameEnd;

    usart_.send(send_buf_.data(), static_cast<uint16_t>(data_num + 2U), tx_mode_);
    return true;
}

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

void Hc05::onReceive(const uint8_t* buf, uint16_t len)
{
    if (buf == nullptr || len < kBufferSize) {
        return;
    }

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
