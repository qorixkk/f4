/**
 * @file referee_vt.cpp
 * @brief 裁判系统图传链路（VT）串口通信模块实现，负责自定义控制器/自定义客户端帧解析与发送
 */
#include "referee_vt.hpp"
#include "bsp_log.h"
#include "cmsis_os.h"
#include "crc_ref.hpp"

#include <cstring>

namespace mod {

/**
 * @brief 获取全局唯一 RefereeVt 单例引用
 */
RefereeVt &RefereeVt::instance() noexcept {
    static RefereeVt s_instance;
    return s_instance;
}

/**
 * @brief 逐帧解析图传链路接收缓冲区中的连续裁判系统协议包（校验 SOF、CRC8 与 CRC16）
 */
void RefereeVt::parseBuffer(const uint8_t *buff, uint16_t total_len) noexcept {
    if (buff == nullptr) {
        return;
    }

    constexpr uint16_t kHeaderLen = static_cast<uint16_t>(JudgeFrameLength::Header);
    constexpr uint16_t kCmdIdLen  = static_cast<uint16_t>(JudgeFrameLength::CmdId);
    constexpr uint16_t kTailLen   = static_cast<uint16_t>(JudgeFrameLength::Tail);
    constexpr uint16_t kDataOff   = static_cast<uint16_t>(JudgeFrameOffset::Data);

    // 循环扫描粘包缓冲，按帧长步进解包
    uint16_t offset = 0;
    while (offset + kHeaderLen <= total_len) {
        const uint8_t *frame = buff + offset;
        if (frame[static_cast<uint8_t>(FrameHeaderOffset::Sof)] != kRefereeSof) {
            break;
        }

        std::memcpy(&info_.frame_header, frame, kHeaderLen);

        // 校验 5 字节帧头 CRC8
        if (!RefereeCrc::verifyCrc8(frame, kHeaderLen)) {
            break;
        }

        const uint16_t frame_len = static_cast<uint16_t>(info_.frame_header.data_length + kHeaderLen + kCmdIdLen + kTailLen);
        if (frame_len == 0 || offset + frame_len > total_len) {
            break;
        }

        // 校验整帧 CRC16 通过后按命令 ID 分发至对应结构体
        if (RefereeCrc::verifyCrc16(frame, frame_len)) {
            info_.cmd_id = static_cast<uint16_t>((static_cast<uint16_t>(frame[6]) << 8) | frame[5]);
            const uint8_t *payload = frame + kDataOff;

            switch (static_cast<RefereeCmdId>(info_.cmd_id)) {
            case RefereeCmdId::Custom2Robot:
                std::memcpy(&info_.custom2robot, payload, static_cast<uint16_t>(JudgeDataLength::Custom2RobotData));
                break;
            case RefereeCmdId::SelfClient2Robot:
                std::memcpy(&info_.self_client2robot, payload, static_cast<uint16_t>(JudgeDataLength::SelfClient2Robot));
                break;
            default:
                break;
            }
        }

        offset = static_cast<uint16_t>(offset + frame_len);
    }
}

/**
 * @brief 图传串口接收实例处理函数：喂狗并解析接收缓冲区
 */
void RefereeVt::onRx(bsp::UsartDevice *dev) noexcept {
    daemon_.reload();
    if (dev != nullptr) {
        parseBuffer(dev->rxBuff(), dev->rxSize());
    }
}

/**
 * @brief 图传链路离线恢复处理：重启串口接收 DMA 并记录告警日志
 */
void RefereeVt::onLost() noexcept {
    usart_.serviceInit();
    bsp::log::warning("[ref_vt] lost referee vt data");
}

/**
 * @brief 串口接收静态回调跳板，转发给对应 RefereeVt 实例
 */
void RefereeVt::rxTrampoline(bsp::UsartDevice *dev) {
    if (dev != nullptr && dev->owner() != nullptr) {
        static_cast<RefereeVt *>(dev->owner())->onRx(dev);
    }
}

/**
 * @brief 离线守护静态回调跳板，转发给对应 RefereeVt 实例
 */
void RefereeVt::lostTrampoline(void *owner) {
    if (owner != nullptr) {
        static_cast<RefereeVt *>(owner)->onLost();
    }
}

/**
 * @brief 初始化图传链路串口设备与离线守护模块
 */
bool RefereeVt::init(UART_HandleTypeDef *vt_usart_handle) {
    if (vt_usart_handle == nullptr || initialized_) {
        return false;
    }

    bsp::UsartDevice::Config usart_cfg{};
    usart_cfg.recv_buff_size  = kRxBufferSize;
    usart_cfg.usart_handle    = vt_usart_handle;
    usart_cfg.device_callback = &RefereeVt::rxTrampoline;
    usart_cfg.owner           = this;
    if (!usart_.init(usart_cfg)) {
        return false;
    }

    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = 30;
    daemon_cfg.init_count   = 0;
    daemon_cfg.callback     = &RefereeVt::lostTrampoline;
    daemon_cfg.owner        = this;
    if (!daemon_.init(daemon_cfg)) {
        return false;
    }

    initialized_    = true;
    info_.init_flag = 1;
    return true;
}

/**
 * @brief 通过图传链路向自定义客户端发送数据（按协议限频延时 20ms）
 */
void RefereeVt::sendSelfClient(const uint8_t *data, uint16_t tx_len) const {
    if (!initialized_ || data == nullptr || tx_len == 0) {
        return;
    }
    usart_.send(data, tx_len, bsp::UsartDevice::TransferMode::Dma);
    osDelay(20);
}

/**
 * @brief 通过图传链路向自定义控制器发送数据（按协议 10Hz 限频延时 100ms）
 */
void RefereeVt::sendCustom(const uint8_t *data, uint16_t tx_len) const {
    if (!initialized_ || data == nullptr || tx_len == 0) {
        return;
    }
    usart_.send(data, tx_len, bsp::UsartDevice::TransferMode::Dma);
    osDelay(100);
}

/**
 * @brief 查询图传链路是否已初始化且处于在线状态
 */
bool RefereeVt::isOnline() const noexcept {
    return initialized_ && daemon_.isOnline();
}

} // namespace mod
