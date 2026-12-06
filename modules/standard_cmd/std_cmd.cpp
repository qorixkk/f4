#include "std_cmd.hpp"

namespace mod {

void StdCmd::reset() noexcept
{
    cmd_ = Command{};
}

void StdCmd::setChassis(float vx, float vy, float wz) noexcept
{
    cmd_.chassis.vx = vx;
    cmd_.chassis.vy = vy;
    cmd_.chassis.wz = wz;
}

void StdCmd::setGimbal(float yaw, float pitch, float yaw_rate, float pitch_rate) noexcept
{
    cmd_.gimbal.yaw        = yaw;
    cmd_.gimbal.pitch      = pitch;
    cmd_.gimbal.yaw_rate   = yaw_rate;
    cmd_.gimbal.pitch_rate = pitch_rate;
}

void StdCmd::setShoot(bool fire, float fire_rate, bool friction_on) noexcept
{
    cmd_.shoot.fire        = fire;
    cmd_.shoot.fire_rate   = fire_rate;
    cmd_.shoot.friction_on = friction_on;
}

} // namespace mod
