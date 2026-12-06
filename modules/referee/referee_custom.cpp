/**
 * @file referee_custom.cpp
 * @brief 机器人经图传链路向自定义控制器回传数据的协议组帧模块实现
 */
#include "referee_custom.hpp"
#include "crc_ref.hpp"

namespace mod {

/**
 * @brief 获取全局唯一 RefereeCustom 单例引用（默认绑定 RefereeVt 单例）
 */
RefereeCustom &RefereeCustom::instance() noexcept {
    static RefereeCustom s_instance(&RefereeVt::instance());
    return s_instance;
}

/**
 * @brief 封装机器人至自定义控制器的数据帧（含帧头 CRC8 与整帧 CRC16）并经图传串口发送
 */
void RefereeCustom::refresh(const Robot2CustomData &robot_data) {
    if (vt_ == nullptr) {
        return;
    }

    constexpr uint16_t kHeaderLen = static_cast<uint16_t>(JudgeFrameLength::Header);
    constexpr uint16_t kCmdIdLen  = static_cast<uint16_t>(JudgeFrameLength::CmdId);
    constexpr uint16_t kTailLen   = static_cast<uint16_t>(JudgeFrameLength::Tail);
    constexpr uint16_t kCrc8Len   = static_cast<uint16_t>(JudgeFrameLength::Crc8);
    constexpr uint16_t kDataLen   = static_cast<uint16_t>(InteractiveDataLength::RobotCustomData);

    // 按裁判系统协议封装帧头、命令码（0x0309）、载荷与帧尾 CRC16
    RobotCustomRefreshFrame frame{};
    frame.frame_header.sof         = kRefereeSof;
    frame.frame_header.data_length = kDataLen;
    frame.frame_header.seq         = seq_;
    frame.frame_header.crc8        = RefereeCrc::getCrc8(reinterpret_cast<const uint8_t *>(&frame), kCrc8Len);

    frame.cmd_id          = static_cast<uint16_t>(RefereeCmdId::Robot2Custom);
    frame.controller_data = robot_data;

    frame.frame_tail = RefereeCrc::getCrc16(
        reinterpret_cast<const uint8_t *>(&frame),
        static_cast<uint32_t>(kHeaderLen + kCmdIdLen + kDataLen));

    vt_->sendCustom(reinterpret_cast<const uint8_t *>(&frame),
                    static_cast<uint16_t>(kHeaderLen + kCmdIdLen + kDataLen + kTailLen));
    ++seq_;
}

} // namespace mod
