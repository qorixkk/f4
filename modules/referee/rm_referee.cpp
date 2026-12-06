/**
 * @file rm_referee.cpp
 * @brief RoboMaster 裁判系统主串口通信模块实现，负责多包粘包解析、CRC 校验与离线重启恢复
 */
#include "rm_referee.hpp"
#include "bsp_log.h"
#include "cmsis_os.h"
#include "crc_ref.hpp"

#include <cstring>

namespace mod {

/**
 * @brief 获取全局唯一 Referee 单例引用
 */
Referee &Referee::instance() noexcept {
    static Referee s_instance;
    return s_instance;
}

/**
 * @brief 根据裁判系统上报的机器人 ID 判定红蓝阵营并推算对应操作手客户端 ID
 */
void Referee::determineRobotId() noexcept {
    // 机器人 ID > 7 为蓝方（101~107），其余为红方（1~7）；客户端 ID = 0x0100 + robot_id
    info_.referee_id.robot_color       = info_.game_robot_state.robot_id > 7 ? kRobotBlue : kRobotRed;
    info_.referee_id.robot_id          = info_.game_robot_state.robot_id;
    info_.referee_id.client_id         = static_cast<uint16_t>(0x0100u + info_.referee_id.robot_id);
    info_.referee_id.receiver_robot_id = 0;
}

/**
 * @brief 逐帧解析裁判系统接收缓冲区中的连续协议帧，通过 SOF/CRC8/CRC16 校验后按 cmd_id 分发
 */
void Referee::parseBuffer(const uint8_t *buff, uint16_t total_len) noexcept {
    if (buff == nullptr) {
        return;
    }

    constexpr uint16_t kHeaderLen = static_cast<uint16_t>(JudgeFrameLength::Header);
    constexpr uint16_t kCmdIdLen  = static_cast<uint16_t>(JudgeFrameLength::CmdId);
    constexpr uint16_t kTailLen   = static_cast<uint16_t>(JudgeFrameLength::Tail);
    constexpr uint16_t kDataOff   = static_cast<uint16_t>(JudgeFrameOffset::Data);

    // 遍历粘包缓冲区，按单帧总长（Header + CmdID + DataLen + Tail）连续解包
    uint16_t offset = 0;
    while (offset + kHeaderLen <= total_len) {
        const uint8_t *frame = buff + offset;
        if (frame[static_cast<uint8_t>(FrameHeaderOffset::Sof)] != kRefereeSof) {
            break;
        }

        std::memcpy(&info_.frame_header, frame, kHeaderLen);

        // 先校验 5 字节帧头 CRC8，避免使用损坏的 data_length 导致越界
        if (!RefereeCrc::verifyCrc8(frame, kHeaderLen)) {
            break;
        }

        const uint16_t frame_len = static_cast<uint16_t>(info_.frame_header.data_length + kHeaderLen + kCmdIdLen + kTailLen);
        if (frame_len == 0 || offset + frame_len > total_len) {
            break;
        }

        // 整帧 CRC16 校验通过后，依据小端 16 位 cmd_id 拷贝载荷至对应裁判数据结构
        if (RefereeCrc::verifyCrc16(frame, frame_len)) {
            info_.cmd_id = static_cast<uint16_t>((static_cast<uint16_t>(frame[6]) << 8) | frame[5]);
            const uint8_t *payload = frame + kDataOff;

            switch (static_cast<RefereeCmdId>(info_.cmd_id)) {
            case RefereeCmdId::GameState:
                std::memcpy(&info_.game_state, payload, static_cast<uint16_t>(JudgeDataLength::GameState));
                break;
            case RefereeCmdId::GameResult:
                std::memcpy(&info_.game_result, payload, static_cast<uint16_t>(JudgeDataLength::GameResult));
                break;
            case RefereeCmdId::GameRobotSurvivors:
                std::memcpy(&info_.game_robot_hp, payload, static_cast<uint16_t>(JudgeDataLength::GameRobotHp));
                break;
            case RefereeCmdId::EventData:
                std::memcpy(&info_.event_data, payload, static_cast<uint16_t>(JudgeDataLength::EventData));
                break;
            case RefereeCmdId::RefereeWarning:
                std::memcpy(&info_.warn_data, payload, static_cast<uint16_t>(JudgeDataLength::RefereeWarning));
                break;
            case RefereeCmdId::DartInfo:
                std::memcpy(&info_.dart_data, payload, static_cast<uint16_t>(JudgeDataLength::DartInfo));
                break;
            case RefereeCmdId::GameRobotState:
                std::memcpy(&info_.game_robot_state, payload, static_cast<uint16_t>(JudgeDataLength::GameRobotState));
                break;
            case RefereeCmdId::PowerHeatData:
                std::memcpy(&info_.power_heat_data, payload, static_cast<uint16_t>(JudgeDataLength::PowerHeatData));
                break;
            case RefereeCmdId::GameRobotPos:
                std::memcpy(&info_.game_robot_pos, payload, static_cast<uint16_t>(JudgeDataLength::GameRobotPos));
                break;
            case RefereeCmdId::BuffMusk:
                std::memcpy(&info_.buff_musk, payload, static_cast<uint16_t>(JudgeDataLength::BuffMusk));
                break;
            case RefereeCmdId::RobotHurt:
                std::memcpy(&info_.robot_hurt, payload, static_cast<uint16_t>(JudgeDataLength::RobotHurt));
                break;
            case RefereeCmdId::ShootData:
                std::memcpy(&info_.shoot_data, payload, static_cast<uint16_t>(JudgeDataLength::ShootData));
                break;
            case RefereeCmdId::ProjectileAllowance:
                std::memcpy(&info_.allowance_data, payload, static_cast<uint16_t>(JudgeDataLength::ProjectileAllowance));
                break;
            case RefereeCmdId::RfidStatus:
                std::memcpy(&info_.rfid_data, payload, static_cast<uint16_t>(JudgeDataLength::RfidStatus));
                break;
            case RefereeCmdId::StudentInteractive:
                std::memcpy(&info_.receive_data, payload, static_cast<uint16_t>(JudgeDataLength::ReceiveData));
                break;
            case RefereeCmdId::MapInteractData:
                std::memcpy(&info_.map_data, payload, static_cast<uint16_t>(JudgeDataLength::MapInteractData));
                break;
            default:
                break;
            }
        }

        offset = static_cast<uint16_t>(offset + frame_len);
    }
}

/**
 * @brief 裁判系统串口接收处理：喂狗刷新在线状态并解析缓冲区
 */
void Referee::onRx(bsp::UsartDevice *dev) noexcept {
    daemon_.reload();
    if (dev != nullptr) {
        parseBuffer(dev->rxBuff(), dev->rxSize());
    }
}

/**
 * @brief 裁判系统离线守护恢复处理：重启串口接收 DMA 并输出警告日志
 */
void Referee::onLost() noexcept {
    usart_.serviceInit();
    bsp::log::warning("[rm_ref] lost referee data");
}

/**
 * @brief 串口接收静态回调跳板，转发给对应 Referee 实例
 */
void Referee::rxTrampoline(bsp::UsartDevice *dev) {
    if (dev != nullptr && dev->owner() != nullptr) {
        static_cast<Referee *>(dev->owner())->onRx(dev);
    }
}

/**
 * @brief 离线守护静态回调跳板，转发给对应 Referee 实例
 */
void Referee::lostTrampoline(void *owner) {
    if (owner != nullptr) {
        static_cast<Referee *>(owner)->onLost();
    }
}

/**
 * @brief 初始化裁判系统串口设备与离线看门狗
 */
bool Referee::init(UART_HandleTypeDef *usart_handle) {
    if (usart_handle == nullptr || initialized_) {
        return false;
    }

    bsp::UsartDevice::Config usart_cfg{};
    usart_cfg.recv_buff_size  = kRxBufferSize;
    usart_cfg.usart_handle    = usart_handle;
    usart_cfg.device_callback = &Referee::rxTrampoline;
    usart_cfg.owner           = this;
    if (!usart_.init(usart_cfg)) {
        return false;
    }

    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = 30; // 0.3s没有收到数据则认为丢失,重启串口接收
    daemon_cfg.init_count   = 0;
    daemon_cfg.callback     = &Referee::lostTrampoline;
    daemon_cfg.owner        = this;
    if (!daemon_.init(daemon_cfg)) {
        return false;
    }

    initialized_    = true;
    info_.init_flag = 1;
    return true;
}

/**
 * @brief 通过 DMA 向裁判系统发送 UI/交互数据帧，并按官方 30Hz 上限延时 34ms 限频
 */
void Referee::send(const uint8_t *data, uint16_t tx_len) const {
    if (!initialized_ || data == nullptr || tx_len == 0) {
        return;
    }
    usart_.send(data, tx_len, bsp::UsartDevice::TransferMode::Dma);
    osDelay(34);
}

/**
 * @brief 查询裁判系统串口链路是否已初始化且在线
 */
bool Referee::isOnline() const noexcept {
    return initialized_ && daemon_.isOnline();
}

} // namespace mod
