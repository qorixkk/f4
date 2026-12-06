#pragma once

#include "alg_pid.hpp"
#include "bsp_can.hpp"

#include <cstdint>

namespace mod {

/** @brief 闭环类型（支持位或组合串级闭环） */
enum class CloseLoopType : uint8_t {
    OpenLoop            = 0b0000,
    CurrentLoop         = 0b0001,
    SpeedLoop           = 0b0010,
    AngleLoop           = 0b0100,

    SpeedAndCurrentLoop = 0b0011,
    AngleAndSpeedLoop   = 0b0110,
    AllThreeLoop        = 0b0111,
};

inline constexpr CloseLoopType operator|(CloseLoopType a, CloseLoopType b) noexcept
{
    return static_cast<CloseLoopType>(static_cast<uint8_t>(a) | static_cast<uint8_t>(b));
}

inline constexpr bool hasLoop(CloseLoopType mask, CloseLoopType flag) noexcept
{
    return (static_cast<uint8_t>(mask) & static_cast<uint8_t>(flag)) != 0;
}

/** @brief 前馈标志（支持位或组合） */
enum class FeedforwardType : uint8_t {
    None            = 0b000,
    Current         = 0b001,
    Speed           = 0b010,
    Force           = 0b100,
    CurrentAndSpeed = 0b011,
};

inline constexpr FeedforwardType operator|(FeedforwardType a, FeedforwardType b) noexcept
{
    return static_cast<FeedforwardType>(static_cast<uint8_t>(a) | static_cast<uint8_t>(b));
}

inline constexpr bool hasFeedforward(FeedforwardType mask, FeedforwardType flag) noexcept
{
    return (static_cast<uint8_t>(mask) & static_cast<uint8_t>(flag)) != 0;
}

/** @brief 反馈来源 */
enum class FeedbackSource : uint8_t {
    MotorFeed = 0,
    OtherFeed = 1,
};

/** @brief 电机正反转标志 */
enum class MotorDirection : uint8_t {
    Normal  = 0,
    Reverse = 1,
};

/** @brief 反馈量正反标志 */
enum class FeedbackDirection : uint8_t {
    Normal  = 0,
    Reverse = 1,
};

/** @brief 电机使能状态 */
enum class MotorWorkingState : uint8_t {
    Stop    = 0,
    Enabled = 1,
};

/** @brief 电机类型枚举 */
enum class MotorType : uint8_t {
    None = 0,
    GM6020,
    M3508,
    M2006,
    LK9025,
    HT04,
    DM4310,
};

/** @brief 电机初始化就绪状态 */
enum class MotorState : uint8_t {
    Init = 0,
    Ready,
};

/** @brief 通用电机控制设置 */
struct MotorControlSetting {
    CloseLoopType outer_loop_type = CloseLoopType::OpenLoop;
    CloseLoopType close_loop_type = CloseLoopType::OpenLoop;
    MotorDirection motor_reverse_flag = MotorDirection::Normal;
    FeedbackDirection feedback_reverse_flag = FeedbackDirection::Normal;
    FeedbackSource angle_feedback_source = FeedbackSource::MotorFeed;
    FeedbackSource speed_feedback_source = FeedbackSource::MotorFeed;
    FeedforwardType feedforward_flag = FeedforwardType::None;
};

/** @brief DM 电机普通模式控制设置 */
struct DmMotorControlSetting {
    CloseLoopType outer_loop_type = CloseLoopType::OpenLoop;
    CloseLoopType close_loop_type = CloseLoopType::OpenLoop;
    MotorDirection motor_reverse_flag = MotorDirection::Normal;
    FeedbackSource angle_feedback_source = FeedbackSource::MotorFeed;
    FeedbackSource speed_feedback_source = FeedbackSource::MotorFeed;
    FeedforwardType feedforward_flag = FeedforwardType::None;
};

/** @brief 电机三环 PID 控制器配置 */
struct MotorControllerConfig {
    const float *other_angle_feedback_ptr = nullptr;
    const float *other_speed_feedback_ptr = nullptr;
    const float *speed_feedforward_ptr = nullptr;
    const float *current_feedforward_ptr = nullptr;

    alg::Pid::Config current_pid{};
    alg::Pid::Config speed_pid{};
    alg::Pid::Config angle_pid{};
};

/** @brief DM 电机双环 PID 控制器配置 */
struct DmMotorControllerConfig {
    const float *other_angle_feedback_ptr = nullptr;
    const float *other_speed_feedback_ptr = nullptr;
    const float *speed_feedforward_ptr = nullptr;
    const float *force_feedforward_ptr = nullptr;

    alg::Pid::Config speed_pid{};
    alg::Pid::Config angle_pid{};
};

/** @brief 电机运行时三环 PID 控制器状态 */
struct MotorController {
    const float *other_angle_feedback_ptr = nullptr;
    const float *other_speed_feedback_ptr = nullptr;
    const float *speed_feedforward_ptr = nullptr;
    const float *current_feedforward_ptr = nullptr;

    alg::Pid current_pid{};
    alg::Pid speed_pid{};
    alg::Pid angle_pid{};

    float pid_ref = 0.0f;

    void init(const MotorControllerConfig &cfg)
    {
        other_angle_feedback_ptr = cfg.other_angle_feedback_ptr;
        other_speed_feedback_ptr = cfg.other_speed_feedback_ptr;
        speed_feedforward_ptr = cfg.speed_feedforward_ptr;
        current_feedforward_ptr = cfg.current_feedforward_ptr;
        current_pid.init(cfg.current_pid);
        speed_pid.init(cfg.speed_pid);
        angle_pid.init(cfg.angle_pid);
        pid_ref = 0.0f;
    }

    void reset()
    {
        current_pid.reset();
        speed_pid.reset();
        angle_pid.reset();
        pid_ref = 0.0f;
    }
};

/** @brief 通用 CAN 电机初始化配置 */
struct MotorInitConfig {
    MotorControllerConfig controller_param_init_config{};
    MotorControlSetting controller_setting_init_config{};
    MotorType motor_type = MotorType::None;
    bsp::CanDevice::Config can_init_config{};
};

/** @brief DM 电机普通模式初始化配置 */
struct DmMotorInitConfig {
    DmMotorControllerConfig controller_param_init_config{};
    DmMotorControlSetting controller_setting_init_config{};
    bsp::CanDevice::Config can_init_config{};
};

/** @brief MIT 模式参数 */
struct MitControllerConfig {
    float kp = 0.0f;
    float kd = 0.0f;
};

/** @brief MIT 模式初始化配置 */
struct MitInitConfig {
    MitControllerConfig controller_param_init_config{};
    MotorDirection motor_reverse_flag = MotorDirection::Normal;
    bsp::CanDevice::Config can_init_config{};
};

/**
 * @brief 电机统一抽象基类（提供使能/失能、设参考值、在线状态等通用接口）
 */
class MotorBase {
public:
    virtual ~MotorBase() = default;

    virtual void enable() noexcept { stop_flag_ = MotorWorkingState::Enabled; }
    virtual void stop() noexcept { stop_flag_ = MotorWorkingState::Stop; }
    virtual void setRef(float ref) noexcept = 0;
    virtual bool isOnline() const noexcept = 0;

    bool isEnabled() const noexcept { return stop_flag_ == MotorWorkingState::Enabled; }
    MotorWorkingState workingState() const noexcept { return stop_flag_; }

protected:
    MotorWorkingState stop_flag_ = MotorWorkingState::Enabled;
};

} // namespace mod
