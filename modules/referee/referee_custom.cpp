#include "referee_custom.hpp"
#include "crc_ref.hpp"

namespace mod {

RefereeCustom &RefereeCustom::instance() noexcept {
    static RefereeCustom s_instance(&RefereeVt::instance());
    return s_instance;
}

void RefereeCustom::refresh(const Robot2CustomData &robot_data) {
    if (vt_ == nullptr) {
        return;
    }

    constexpr uint16_t kHeaderLen = static_cast<uint16_t>(JudgeFrameLength::Header);
    constexpr uint16_t kCmdIdLen  = static_cast<uint16_t>(JudgeFrameLength::CmdId);
    constexpr uint16_t kTailLen   = static_cast<uint16_t>(JudgeFrameLength::Tail);
    constexpr uint16_t kCrc8Len   = static_cast<uint16_t>(JudgeFrameLength::Crc8);
    constexpr uint16_t kDataLen   = static_cast<uint16_t>(InteractiveDataLength::RobotCustomData);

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
