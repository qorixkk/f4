#pragma once

#include "referee_protocol.hpp"
#include "referee_vt.hpp"

#include <cstdint>

namespace mod {

#pragma pack(1)
struct RobotCustomRefreshFrame {
    FrameHeader      frame_header;
    uint16_t         cmd_id;
    Robot2CustomData controller_data;
    uint16_t         frame_tail;
};
#pragma pack()

/**
 * @brief Video-transmission link robot-to-custom-controller transmitter (cmd_id 0x0309).
 */
class RefereeCustom {
public:
    explicit RefereeCustom(RefereeVt *vt = nullptr) noexcept : vt_(vt) {}

    void bind(RefereeVt &vt) noexcept { vt_ = &vt; }
    [[nodiscard]] uint8_t seq() const noexcept { return seq_; }

    /**
     * @brief Pack and transmit a Robot2CustomData frame via the bound RefereeVt link.
     */
    void refresh(const Robot2CustomData &robot_data);

    static RefereeCustom &instance() noexcept;

private:
    RefereeVt *vt_  = nullptr;
    uint8_t    seq_ = 0;
};

} // namespace mod
