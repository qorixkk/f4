#pragma once

#include "ins_task.hpp"
#include "master_process.hpp"

#include <cstdint>

/* 开发板类型定义：只能存在一个定义 */
#define ONE_BOARD
// #define CHASSIS_BOARD
// #define GIMBAL_BOARD

#define VISION_USE_VCP
// #define VISION_USE_UART

#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

namespace app {

/* ------------------------- 机器人物理参数 ------------------------- */
inline constexpr uint16_t kYawChassisAlignEcd = 2711;
inline constexpr bool kYawEcdGreaterThan4096 = false;
inline constexpr uint16_t kPitchHorizonEcd = 3412;
inline constexpr float kPitchMaxAngle = 0.0f;
inline constexpr float kPitchMinAngle = 0.0f;

inline constexpr float kOneBulletDeltaAngle = 36.0f;
inline constexpr float kReductionRatioLoader = 36.0f;
inline constexpr float kNumPerCircle = 10.0f;

inline constexpr float kWheelBase = 350.0f;
inline constexpr float kTrackWidth = 300.0f;
inline constexpr float kCenterGimbalOffsetX = 0.0f;
inline constexpr float kCenterGimbalOffsetY = 0.0f;
inline constexpr float kRadiusWheel = 60.0f;
inline constexpr float kReductionRatioWheel = 19.0f;

inline constexpr float kGyro2GimbalDirYaw = 1.0f;
inline constexpr float kGyro2GimbalDirPitch = 1.0f;
inline constexpr float kGyro2GimbalDirRoll = 1.0f;

/* ------------------------- 控制模式枚举 ------------------------- */
enum class RobotStatus : uint8_t {
    Stop = 0,
    Ready,
};

enum class AppStatus : uint8_t {
    Offline = 0,
    Online,
    Error,
};

enum class ChassisMode : uint8_t {
    ZeroForce = 0,
    Rotate,
    NoFollow,
    FollowGimbalYaw,
};

enum class GimbalMode : uint8_t {
    ZeroForce = 0,
    FreeMode,
    GyroMode,
};

enum class ShootMode : uint8_t {
    Off = 0,
    On,
};

enum class FrictionMode : uint8_t {
    Off = 0,
    On,
};

enum class LidMode : uint8_t {
    Open = 0,
    Close,
};

enum class LoaderMode : uint8_t {
    Stop = 0,
    Reverse,
    SingleBullet,
    TripleBullet,
    BurstFire,
};

enum class UiMode : uint8_t {
    Keep = 0,
    Refresh,
};

#pragma pack(push, 1)

struct ChassisPowerData {
    float chassis_power_mx = 0.0f;
};

struct ChassisCtrlCmd {
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    float offset_angle = 0.0f;
    ChassisMode chassis_mode = ChassisMode::ZeroForce;
    int32_t chassis_speed_buff = 0;
};

struct GimbalCtrlCmd {
    float yaw = 0.0f;
    float pitch = 0.0f;
    float chassis_rotate_wz = 0.0f;
    GimbalMode gimbal_mode = GimbalMode::ZeroForce;
};

struct ShootCtrlCmd {
    ShootMode shoot_mode = ShootMode::Off;
    LoaderMode load_mode = LoaderMode::Stop;
    LidMode lid_mode = LidMode::Close;
    FrictionMode friction_mode = FrictionMode::Off;
    mod::BulletSpeed bullet_speed = mod::BulletSpeed::SmallAmu15;
    uint8_t rest_heat = 0;
    float shoot_rate = 0.0f;
};

struct ChassisUploadData {
    uint8_t rest_heat = 0;
    mod::BulletSpeed bullet_speed = mod::BulletSpeed::SmallAmu15;
    mod::EnemyColor enemy_color = mod::EnemyColor::Blue;
};

struct GimbalUploadData {
    mod::AttitudeData gimbal_imu_data{};
    uint16_t yaw_motor_single_round_angle = 0;
};

struct ShootUploadData {
    uint8_t reserved = 0;
};

#pragma pack(pop)

} // namespace app
