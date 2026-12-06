#pragma once

#include <cstdint>

namespace mod {

/**
 * @brief Standard normalized robot command container (chassis, gimbal, shoot).
 *
 * Decouples heterogeneous control inputs (RC, keyboard/mouse, vision/master,
 * gamepad, video link) from downstream RobotCMD / actuator controllers.
 */
class StdCmd {
public:
    enum class Source : uint8_t {
        None = 0,
        RemoteControl,
        KeyMouse,
        MasterMachine,
        PsHandle,
        VideoLink,
    };

    struct ChassisCmd {
        float vx = 0.0f;
        float vy = 0.0f;
        float wz = 0.0f;
    };

    struct GimbalCmd {
        float yaw        = 0.0f;
        float pitch      = 0.0f;
        float yaw_rate   = 0.0f;
        float pitch_rate = 0.0f;
    };

    struct ShootCmd {
        float fire_rate  = 0.0f;
        bool fire        = false;
        bool friction_on = false;
    };

    struct Command {
        ChassisCmd chassis{};
        GimbalCmd gimbal{};
        ShootCmd shoot{};
        Source source = Source::None;
    };

    StdCmd()  = default;
    ~StdCmd() = default;

    void reset() noexcept;

    void setSource(Source source) noexcept { cmd_.source = source; }
    void setChassis(float vx, float vy, float wz) noexcept;
    void setGimbal(float yaw, float pitch, float yaw_rate = 0.0f, float pitch_rate = 0.0f) noexcept;
    void setShoot(bool fire, float fire_rate = 0.0f, bool friction_on = false) noexcept;
    void setCommand(const Command& cmd) noexcept { cmd_ = cmd; }

    [[nodiscard]] const Command& command() const noexcept { return cmd_; }
    [[nodiscard]] const ChassisCmd& chassis() const noexcept { return cmd_.chassis; }
    [[nodiscard]] const GimbalCmd& gimbal() const noexcept { return cmd_.gimbal; }
    [[nodiscard]] const ShootCmd& shoot() const noexcept { return cmd_.shoot; }
    [[nodiscard]] Source source() const noexcept { return cmd_.source; }

private:
    Command cmd_{};
};

} // namespace mod
