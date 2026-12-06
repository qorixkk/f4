#include "referee_vt.hpp"
#include "bsp_log.h"
#include "cmsis_os.h"
#include "crc_ref.hpp"

#include <cstring>

namespace mod {

RefereeVt &RefereeVt::instance() noexcept {
    static RefereeVt s_instance;
    return s_instance;
}

void RefereeVt::parseBuffer(const uint8_t *buff, uint16_t total_len) noexcept {
    if (buff == nullptr) {
        return;
    }

    constexpr uint16_t kHeaderLen = static_cast<uint16_t>(JudgeFrameLength::Header);
    constexpr uint16_t kCmdIdLen  = static_cast<uint16_t>(JudgeFrameLength::CmdId);
    constexpr uint16_t kTailLen   = static_cast<uint16_t>(JudgeFrameLength::Tail);
    constexpr uint16_t kDataOff   = static_cast<uint16_t>(JudgeFrameOffset::Data);

    uint16_t offset = 0;
    while (offset + kHeaderLen <= total_len) {
        const uint8_t *frame = buff + offset;
        if (frame[static_cast<uint8_t>(FrameHeaderOffset::Sof)] != kRefereeSof) {
            break;
        }

        std::memcpy(&info_.frame_header, frame, kHeaderLen);

        if (!RefereeCrc::verifyCrc8(frame, kHeaderLen)) {
            break;
        }

        const uint16_t frame_len = static_cast<uint16_t>(info_.frame_header.data_length + kHeaderLen + kCmdIdLen + kTailLen);
        if (frame_len == 0 || offset + frame_len > total_len) {
            break;
        }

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

void RefereeVt::onRx(bsp::UsartDevice *dev) noexcept {
    daemon_.reload();
    if (dev != nullptr) {
        parseBuffer(dev->rxBuff(), dev->rxSize());
    }
}

void RefereeVt::onLost() noexcept {
    usart_.serviceInit();
    bsp::log::warning("[ref_vt] lost referee vt data");
}

void RefereeVt::rxTrampoline(bsp::UsartDevice *dev) {
    if (dev != nullptr && dev->owner() != nullptr) {
        static_cast<RefereeVt *>(dev->owner())->onRx(dev);
    }
}

void RefereeVt::lostTrampoline(void *owner) {
    if (owner != nullptr) {
        static_cast<RefereeVt *>(owner)->onLost();
    }
}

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

void RefereeVt::sendSelfClient(const uint8_t *data, uint16_t tx_len) const {
    if (!initialized_ || data == nullptr || tx_len == 0) {
        return;
    }
    usart_.send(data, tx_len, bsp::UsartDevice::TransferMode::Dma);
    osDelay(20);
}

void RefereeVt::sendCustom(const uint8_t *data, uint16_t tx_len) const {
    if (!initialized_ || data == nullptr || tx_len == 0) {
        return;
    }
    usart_.send(data, tx_len, bsp::UsartDevice::TransferMode::Dma);
    osDelay(100);
}

bool RefereeVt::isOnline() const noexcept {
    return initialized_ && daemon_.isOnline();
}

} // namespace mod
