#pragma once

#include "alg_pid.hpp"
#include "bsp_can.hpp"
#include "motor_def.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief 达妙 (DM) 电机 C++20 驱动类，支持普通 PID 模式与 MIT 模式
 *
 * 零动态内存分配：支持成员/栈对象 init() 初始化，也支持静态池 registerInstance() 注册。
 */
class DmMotor : public MotorBase {
public:
    static constexpr std::size_t kMaxCount = 6;   /**< 达妙电机注册数量最大值 */
    static constexpr uint8_t kTaskCycle = 2;      /**< 任务运行分频周期（ms） */

    /* 位置、速度、力矩映射范围（需与 DM 调试助手一致） */
    static constexpr float kPosMin = -3.14159265358979f;
    static constexpr float kPosMax = 3.14159265358979f;
    static constexpr float kVelMin = -45.0f;
    static constexpr float kVelMax = 45.0f;
    static constexpr float kTorqueMin = -54.0f;
    static constexpr float kTorqueMax = 54.0f;

    /* KP / KD 固定映射范围 */
    static constexpr float kKpMin = 0.0f;
    static constexpr float kKpMax = 500.0f;
    static constexpr float kKdMin = 0.0f;
    static constexpr float kKdMax = 5.0f;

    /* 离线判定周期阈值（单位：任务周期数） */
    static constexpr int kOfflineRefreshThreshold = 50;

    /** @brief 电机反馈状态/错误码 */
    enum class ErrState : uint8_t {
        Disable           = 0x0,
        Enable            = 0x1,
        OverVoltage       = 0x8,
        UnderVoltage      = 0x9,
        OverCurrent       = 0xA,
        MosOverTemp       = 0xB,
        MotorCoilOverTemp = 0xC,
        CommLost          = 0xD,
        Overload          = 0xE,
    };

    /** @brief DM 电机控制模式 */
    enum class ControlMode : uint8_t {
        Normal = 0,
        Mit    = 1,
    };

    /** @brief DM 电机特殊控制帧命令 */
    enum class Mode : uint8_t {
        Enable   = 0xFC, /**< 使能，响应控制指令 */
        Disable  = 0xFD, /**< 失能/停止 */
        SetZero  = 0xFE, /**< 将当前位置设为编码器零位 */
        ClearErr = 0xFB, /**< 清除电机错误状态 */
    };

    /** @brief 电机反馈测量量 */
    struct Measure {
        ErrState state = ErrState::Disable;
        float velocity = 0.0f;
        float last_position = 0.0f;
        float position = 0.0f;
        float total_position = 0.0f;
        float torque = 0.0f;
        float t_mos = 0.0f;
        float t_rotor = 0.0f;
        int32_t total_round = 0;
    };

    DmMotor() = default;
    ~DmMotor() override = default;

    DmMotor(const DmMotor &) = delete;
    DmMotor &operator=(const DmMotor &) = delete;
    DmMotor(DmMotor &&) = delete;
    DmMotor &operator=(DmMotor &&) = delete;

    /** @brief 普通 PID 模式初始化并注册当前对象 */
    bool init(const DmMotorInitConfig &config);

    /** @brief MIT 模式初始化并注册当前对象 */
    bool init(const MitInitConfig &config);

    /** @brief 从静态池分配并以普通 PID 模式初始化 */
    static DmMotor *registerInstance(const DmMotorInitConfig &config);

    /** @brief 从静态池分配并以 MIT 模式初始化 */
    static DmMotor *registerInstance(const MitInitConfig &config);

    /** @brief 软件开启电机（初始化后默认开启） */
    void enable() noexcept override;

    /** @brief 软件关闭电机，输出清零并复位 PID */
    void stop() noexcept override;

    /** @brief 普通模式下设置最外环参考值 */
    void setRef(float ref) noexcept override;

    /** @brief 查询电机通信是否在线 */
    [[nodiscard]] bool isOnline() const noexcept override;

    /** @brief 发送特殊模式指令帧（使能/失能/清错/设零） */
    void setMode(Mode cmd);

    /** @brief 将当前位置设为编码器零点（不推荐频繁调用） */
    void caliEncoder();

    /** @brief 普通模式下切换最外层闭环类型 */
    void setOuterLoop(CloseLoopType type) noexcept;

    /** @brief 普通模式下切换指定闭环的反馈来源 */
    void changeFeed(CloseLoopType loop, FeedbackSource type) noexcept;

    /** @brief MIT 模式设置位置参考值（rad） */
    void setMitAngle(float angle) noexcept { mit_ref_angle_ = angle; }

    /** @brief MIT 模式设置速度参考值（rad/s） */
    void setMitSpeed(float speed) noexcept { mit_ref_speed_ = speed; }

    /** @brief MIT 模式设置力矩参考值（N·m） */
    void setMitTorque(float torque) noexcept { mit_ref_torque_ = torque; }

    /** @brief MIT 模式在线更新 Kp / Kd */
    void setMitParams(float kp, float kd) noexcept
    {
        mit_kp_ = kp;
        mit_kd_ = kd;
    }

    /** @brief 获取最新反馈测量值 */
    [[nodiscard]] const Measure &measure() const noexcept { return measure_; }

    /** @brief 获取当前工作模式 */
    [[nodiscard]] ControlMode controlMode() const noexcept { return working_type_; }

    /** @brief 获取总线刷新间隔计数（用于监测通信质量） */
    [[nodiscard]] int rxRefreshDt() const noexcept { return rx_refresh_dt_; }

    /** @brief DM 电机周期控制任务（放入 MotorControlTask 中按固定频率调用） */
    static void task();

private:
    struct SendMailbox {
        uint16_t position_des = 0;
        uint16_t velocity_des = 0;
        uint16_t torque_des = 0;
        uint16_t kp = 0;
        uint16_t kd = 0;
    };

    static uint16_t floatToUint(float x, float x_min, float x_max, uint8_t bits) noexcept;
    static float uintToFloat(int x_int, float x_min, float x_max, int bits) noexcept;
    static void decodeCallback(bsp::CanDevice *motor_can);

    void decode(const uint8_t *rx_buff);
    void autoRecoverComm();
    void packAndTransmit(const SendMailbox &mailbox);
    bool registerSelf();

    Measure measure_{};

    /* 普通模式 PID 与反馈/前馈 */
    DmMotorControlSetting motor_settings_{};
    alg::Pid speed_pid_{};
    alg::Pid angle_pid_{};
    const float *other_angle_feedback_ptr_ = nullptr;
    const float *other_speed_feedback_ptr_ = nullptr;
    const float *speed_feedforward_ptr_ = nullptr;
    const float *force_feedforward_ptr_ = nullptr;
    float pid_ref_ = 0.0f;

    /* MIT 模式参数 */
    float mit_ref_angle_ = 0.0f;
    float mit_ref_speed_ = 0.0f;
    float mit_ref_torque_ = 0.0f;
    float mit_kp_ = 0.0f;
    float mit_kd_ = 0.0f;

    /* 通信与状态 */
    int rx_refresh_dt_ = 0;
    bool rx_init_flag_ = false;
    ControlMode working_type_ = ControlMode::Normal;
    bsp::CanDevice can_device_{};
    bool registered_ = false;

    static std::array<DmMotor *, kMaxCount> s_instances_;
    static std::size_t s_count_;
    static std::array<DmMotor, kMaxCount> s_pool_;
    static std::size_t s_pool_used_;
    static uint8_t s_cycle_cnt_;
};

} // namespace mod
