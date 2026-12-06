#include "master_process.hpp"

#include "bsp_log.h"
#include "bsp_usb.hpp"

namespace mod {

MasterProcess* MasterProcess::s_vcp_owner_ = nullptr;

MasterProcess& MasterProcess::instance() noexcept {
    static MasterProcess s_instance;
    return s_instance;
}

void MasterProcess::setFlag(EnemyColor enemy_color,
                            WorkMode work_mode,
                            BulletSpeed bullet_speed) noexcept {
    send_data_.enemy_color  = enemy_color;
    send_data_.work_mode    = work_mode;
    send_data_.bullet_speed = bullet_speed;
}

void MasterProcess::setAltitude(float yaw, float pitch, float roll) noexcept {
    send_data_.yaw   = yaw;
    send_data_.pitch = pitch;
    send_data_.roll  = roll;
}

void MasterProcess::decodeFrame(const uint8_t* raw_buf) {
    if (raw_buf == nullptr) {
        return;
    }
    daemon_.reload();
    uint16_t flag_register = 0;
    const uint16_t cmd_id  = SeaskyProtocol::parseRecvData(
        raw_buf,
        flag_register,
        reinterpret_cast<uint8_t*>(&recv_data_.pitch),
        static_cast<uint16_t>(2u * sizeof(float)));
    if (cmd_id != 0) {
        last_rx_flags_ = flag_register;
    }
}

void MasterProcess::uartRxCallback(bsp::UsartDevice* device) {
    if (device == nullptr || device->owner() == nullptr) {
        return;
    }
    auto* self = static_cast<MasterProcess*>(device->owner());
    self->decodeFrame(device->rxBuff());
}

void MasterProcess::vcpRxCallback(uint16_t recv_len) {
    (void)recv_len;
    if (s_vcp_owner_ == nullptr || s_vcp_owner_->vcp_rx_buff_ == nullptr) {
        return;
    }
    s_vcp_owner_->decodeFrame(s_vcp_owner_->vcp_rx_buff_);
}

void MasterProcess::offlineCallback(void* owner) {
    if (owner == nullptr) {
        return;
    }
    auto* self = static_cast<MasterProcess*>(owner);
    if (self->transport_ == Transport::Uart) {
        self->usart_dev_.serviceInit();
    }
    bsp::log::warning("[vision] vision offline, restart communication.");
}

VisionRecvData* MasterProcess::visionInit(const Config& config) {
    if (initialized_) {
        return &recv_data_;
    }

    recv_data_     = VisionRecvData{};
    send_data_     = VisionSendData{};
    last_rx_flags_ = 0;
    transport_     = config.transport;

    uint16_t reload_count = config.daemon_reload_count;

    if (transport_ == Transport::Uart) {
        if (config.usart_handle == nullptr) {
            return nullptr;
        }

        bsp::UsartDevice::Config usart_cfg{};
        usart_cfg.recv_buff_size  = kVisionRecvSize;
        usart_cfg.usart_handle    = config.usart_handle;
        usart_cfg.device_callback = &MasterProcess::uartRxCallback;
        usart_cfg.owner           = this;
        if (!usart_dev_.init(usart_cfg)) {
            return nullptr;
        }
        if (reload_count == 0) {
            reload_count = kUartDaemonReload;
        }
    } else {
        s_vcp_owner_ = this;
        bsp::UsbVcp::Config usb_cfg{};
        usb_cfg.tx_cbk = nullptr;
        usb_cfg.rx_cbk = &MasterProcess::vcpRxCallback;
        vcp_rx_buff_   = bsp::UsbVcp::init(usb_cfg);
        if (reload_count == 0) {
            reload_count = kVcpDaemonReload;
        }
    }

    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = reload_count;
    daemon_cfg.init_count   = 0;
    daemon_cfg.callback     = &MasterProcess::offlineCallback;
    daemon_cfg.owner        = this;
    if (!daemon_.init(daemon_cfg)) {
        return nullptr;
    }

    initialized_ = true;
    return &recv_data_;
}

VisionRecvData* MasterProcess::visionInit(UART_HandleTypeDef* handle) {
    Config cfg{};
    if (handle != nullptr) {
        cfg.transport    = Transport::Uart;
        cfg.usart_handle = handle;
    } else {
        cfg.transport    = Transport::Vcp;
        cfg.usart_handle = nullptr;
    }
    return visionInit(cfg);
}

void MasterProcess::visionSend() {
    if (!initialized_) {
        return;
    }

    const uint16_t flag_register = static_cast<uint16_t>((30u << 8) | 0x01u);
    const uint16_t tx_len        = SeaskyProtocol::packSendData(
        kDefaultCmdId,
        flag_register,
        &send_data_.yaw,
        3,
        send_buff_.data());

    if (tx_len == 0) {
        return;
    }

    if (transport_ == Transport::Uart) {
        usart_dev_.send(send_buff_.data(), tx_len, bsp::UsartDevice::TransferMode::Dma);
    } else {
        bsp::UsbVcp::transmit(send_buff_.data(), tx_len);
    }
}

} // namespace mod
