/**
 * @file std_cmd.cpp
 * @brief 标准机器人控制指令容器实现，用于统一封装底盘、云台与发射机构的目标量
 */
#include "std_cmd.hpp"

namespace mod {

/**
 * @brief 将全部控制指令复位为默认零值状态
 */
void StdCmd::reset() noexcept
{
    cmd_ = Command{};
}

/**
 * @brief 设置底盘三自由度速度指令（vx、vy、wz）
 */
void StdCmd::setChassis(float vx, float vy, float wz) noexcept
{
    cmd_.chassis.vx = vx;
    cmd_.chassis.vy = vy;
    cmd_.chassis.wz = wz;
}

/**
 * @brief 设置云台目标角度及角速度前馈指令（yaw、pitch、yaw_rate、pitch_rate）
 */
void StdCmd::setGimbal(float yaw, float pitch, float yaw_rate, float pitch_rate) noexcept
{
    cmd_.gimbal.yaw        = yaw;
    cmd_.gimbal.pitch      = pitch;
    cmd_.gimbal.yaw_rate   = yaw_rate;
    cmd_.gimbal.pitch_rate = pitch_rate;
}

/**
 * @brief 设置发射机构击发标志、射频与摩擦轮开关指令
 */
void StdCmd::setShoot(bool fire, float fire_rate, bool friction_on) noexcept
{
    cmd_.shoot.fire        = fire;
    cmd_.shoot.fire_rate   = fire_rate;
    cmd_.shoot.friction_on = friction_on;
}

} // namespace mod
