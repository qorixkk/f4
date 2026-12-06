/**
 * @file alg_trajectory.hpp
 * @brief 单轴三阶 S 曲线在线轨迹生成器（纯 C++20）
 *
 * 在速度、加速度与加加速度（jerk）对称限幅约束下生成平滑轨迹：
 *   - 位置目标模式：最多 7 段恒 jerk 曲线，以零速度、零加速度平稳到达目标；
 *   - 速度目标模式：最多 3 段恒 jerk 曲线，到达目标速度后保持匀速且加速度归零；
 *   - 支持运行中随时修改目标，下一周期从当前规划状态无冲击接续；
 *   - 公开接口为单精度 float，内部使用 double 计算段时间与积分以降低重规划累积误差。
 */

#pragma once

#include <array>
#include <cstdint>

namespace alg {

/**
 * @brief 单轴三阶 S 曲线轨迹生成器
 * @note  在 STM32F407（单精度 FPU）上，内部 double 运算在重规划（仅目标变更时触发）
 *        会带来一次数十次二分的软件浮点计算；常规 1 kHz 推进（advance）仅做一次多项式求值。
 */
class Trajectory {
public:
    /** @brief 轨迹生成器运行状态 */
    enum class Status : uint8_t {
        Uninitialized = 0, /**< 尚未初始化 */
        Running,           /**< 正在沿轨迹运动 */
        Finished,          /**< 已到达目标（位置模式静止 / 速度模式匀速） */
        Error,             /**< 重规划失败（继续沿旧轨迹运行，直至新目标或 reset） */
    };

    Trajectory() = default;

    /**
     * @brief 构造并初始化轨迹生成器约束并复位至零点静止状态
     * @param velocity_max     最大速度绝对值（> 0）
     * @param acceleration_max 最大加速度绝对值（> 0）
     * @param jerk_max         最大加加速度绝对值（> 0）
     * @param d_t              固定调用周期（s，> 0，如 0.001f）
     */
    Trajectory(float velocity_max, float acceleration_max, float jerk_max, float d_t);

    /**
     * @brief 初始化轨迹生成器约束并复位至零点静止状态
     * @param velocity_max     最大速度绝对值（> 0）
     * @param acceleration_max 最大加速度绝对值（> 0）
     * @param jerk_max         最大加加速度绝对值（> 0）
     * @param d_t              固定调用周期（s，> 0，如 0.001f）
     * @return 参数合法且初始化成功返回 true；失败返回 false 且保留原状态
     */
    bool init(float velocity_max, float acceleration_max, float jerk_max, float d_t);

    /**
     * @brief 对齐到合法初始运动状态；若初速度/初加速度非零，则规划平滑收至零加速度并保持该速度
     * @return 成功返回 true；越界或非法参数返回 false 且保留原状态和轨迹
     */
    bool reset(float position = 0.0f, float velocity = 0.0f, float acceleration = 0.0f);

    /**
     * @brief 设置位置目标（终点速度 = 0、加速度 = 0）；重复相同目标不触发重规划
     */
    bool setTargetPosition(float position);

    /**
     * @brief 设置速度目标（终点加速度 = 0，到达后保持匀速）；重复相同目标不触发重规划
     */
    bool setTargetVelocity(float velocity);

    /**
     * @brief 推进一个控制周期 d_t（若目标已变更则先执行在线重规划）
     * @return 当前轨迹状态
     */
    Status calculate();

    /* 只读状态查询 */
    float position() const { return static_cast<float>(state_.position); }
    float velocity() const { return static_cast<float>(state_.velocity); }
    float acceleration() const { return static_cast<float>(state_.acceleration); }
    Status status() const { return status_; }

private:
    enum class TargetType : uint8_t {
        Position = 0,
        Velocity,
    };

    struct State {
        double position = 0.0;
        double velocity = 0.0;
        double acceleration = 0.0;
    };

    struct Segment {
        double duration = 0.0;
        double jerk = 0.0;
    };

    struct Profile {
        std::array<Segment, 7> segment{};
        double end_position = 0.0;
        double end_velocity = 0.0;
        uint8_t length = 0U;
    };

    static State integrate(const State &state, double jerk, double time);
    void buildVelocity(double velocity, double acceleration, double target, Segment *segments) const;
    double buildPosition(double middle_velocity, double cruise_time, Profile &profile) const;
    bool checkProfile(const Profile &profile, double distance) const;
    bool planPosition(Profile &profile) const;
    bool planVelocity(Profile &profile) const;
    void advance();

    double velocity_max_ = 0.0;
    double acceleration_max_ = 0.0;
    double jerk_max_ = 0.0;
    double d_t_ = 0.0;

    State state_{};
    State segment_start_{};
    Profile profile_{};
    double segment_time_ = 0.0;
    uint8_t segment_index_ = 0U;

    double target_ = 0.0;
    TargetType target_type_ = TargetType::Position;
    bool target_changed_ = false;
    Status status_ = Status::Uninitialized;
};

} // namespace alg
