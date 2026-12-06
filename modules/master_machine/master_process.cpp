/**
 * @file master_process.cpp
 * @brief 上位机（视觉/导航）通信管理模块实现，基于 Seasky 协议支持 UART 与 USB VCP 双链路
 */
#include "master_process.hpp"

#include "bsp_log.h"
#include "bsp_usb.hpp"

namespace mod {

MasterProcess* MasterProcess::s_vcp_owner_ = nullptr;

/**
 * @brief 获取全局唯一 MasterProcess 单例引用
 */
MasterProcess& MasterProcess::instance() noexcept {
    static MasterProcess s_instance;
    return s_instance;
}

/**
 * @brief 设置发送给视觉上位机的敌方颜色、工作模式与弹速标志
 */
void MasterProcess::setFlag(EnemyColor enemy_color,
                            WorkMode work_mode,
                            BulletSpeed bullet_speed) noexcept {
    send_data_.enemy_color  = enemy_color;
    send_data_.work_mode    = work_mode;
    send_data_.bullet_speed = bullet_speed;
}

/**
 * @brief 更新发送给视觉上位机的当前云台姿态角（Yaw/Pitch/Roll）
 */
void MasterProcess::setAltitude(float yaw, float pitch, float roll) noexcept {
    send_data_.yaw   = yaw;
    send_data_.pitch = pitch;
    send_data_.roll  = roll;
}

/**
 * @brief 按 Seasky 协议解包一帧视觉下行数据并喂狗刷新在线状态
 */
void MasterProcess::decodeFrame(const uint8_t* raw_buf) {
    if (raw_buf == nullptr) {
        return;
    }
    daemon_.reload();
    uint16_t flag_register = 0;
    // 解析目标 pitch/yaw 两个 float 载荷并提取 16 位状态标志寄存器
    const uint16_t cmd_id  = SeaskyProtocol::parseRecvData(
        raw_buf,
        flag_register,
        reinterpret_cast<uint8_t*>(&recv_data_.pitch),
        static_cast<uint16_t>(2u * sizeof(float)));
    if (cmd_id != 0) {
        last_rx_flags_ = flag_register;
    }
}

/**
 * @brief UART 接收静态回调跳板，将原始接收缓冲区交由对应实例解包
 */
void MasterProcess::uartRxCallback(bsp::UsartDevice* device) {
    if (device == nullptr || device->owner() == nullptr) {
        return;
    }
    auto* self = static_cast<MasterProcess*>(device->owner());
    self->decodeFrame(device->rxBuff());
}

/**
 * @brief USB VCP 接收静态回调跳板，将虚拟串口数据交由激活实例解包
 */
void MasterProcess::vcpRxCallback(uint16_t recv_len) {
    (void)recv_len;
    if (s_vcp_owner_ == nullptr || s_vcp_owner_->vcp_rx_buff_ == nullptr) {
        return;
    }
    s_vcp_owner_->decodeFrame(s_vcp_owner_->vcp_rx_buff_);
}

/**
 * @brief 视觉通信离线守护静态回调跳板，超时失联时重启 UART 接收服务并输出警告
 */
void MasterProcess::offlineCallback(void* owner) {
    if (owner == nullptr) {
        return;
    }
    auto* self = static_cast<MasterProcess*>(owner);
    // UART 模式下重新初始化接收 DMA/中断以尝试从异常帧错误中恢复
    if (self->transport_ == Transport::Uart) {
        self->usart_dev_.serviceInit();
    }
    bsp::log::warning("[vision] vision offline, restart communication.");
}

/**
 * @brief 按配置初始化视觉通信链路（UART 或 USB VCP）并注册离线守护模块
 */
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

    // 注册离线看门狗以监控视觉链路活性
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

/**
 * @brief 便捷初始化重载：传入非空 UART 句柄时启用串口模式，传 nullptr 时启用 USB VCP 模式
 */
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

/**
 * @brief 将当前姿态与标志位按 Seasky 协议组帧并发送至上位机
 */
void MasterProcess::visionSend() {
    if (!initialized_) {
        return;
    }

    // 组合标志寄存器与 3 轴欧拉角浮点载荷，经 Seasky 协议附加帧头与 CRC8/CRC16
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
