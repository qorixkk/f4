#pragma once

#include "bsp_can.hpp"
#include "motor_def.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief 张大头 Emm_V5.0 CAN 步进电机驱动类。
 *
 * 使用 bxCAN 扩展帧分包协议下发使能、停止、速度模式与位置模式指令。
 * 采用静态对象池管理，零堆内存分配。
 */
class StepMotor {
public:
    static constexpr std::size_t kMaxCount   = 6;
    static constexpr uint32_t kCmdIntervalMs = 10U;
    static constexpr uint32_t kBootDelayMs   = 500U; // 上电等待驱动板自检完成，避免同时上电丢首帧
    static constexpr uint16_t kMaxSpeedRpm   = 5000U;
    static constexpr std::size_t kMaxCmdLen  = 12;

    /** @brief 速度模式控制命令（便于应用层保存或调试器在线修改） */
    struct SpeedCmd {
        uint8_t enable       = 0; // 1: 使能并运行, 0: 立即停止
        uint8_t direction    = 0; // 0: 正转(CW), 1: 反转(CCW)
        uint16_t speed_rpm   = 0; // 目标转速 0~5000 RPM
        uint8_t acceleration = 0; // 加速度档位 0~255，0 表示直接启动
    };

    /** @brief 步进电机初始化配置 */
    struct Config {
        bsp::CanDevice::Config can_init_config{};
        MotorDirection motor_reverse_flag = MotorDirection::Normal;
    };

    StepMotor()  = default;
    ~StepMotor() = default;

    StepMotor(const StepMotor &)            = delete;
    StepMotor &operator=(const StepMotor &) = delete;
    StepMotor(StepMotor &&)                 = delete;
    StepMotor &operator=(StepMotor &&)      = delete;

    /**
     * @brief 初始化当前步进电机实例并注册到统一控制列表。
     * @param config CAN 句柄、节点地址（tx_id）与正反转方向配置。
     * @return 成功返回 true，配置无效或超出实例上限返回 false。
     */
    bool init(const Config &config);

    /**
     * @brief 从内部静态对象池分配并初始化步进电机实例（无 malloc）。
     * @param config 步进电机初始化配置。
     * @return 成功返回实例指针，池满或初始化失败返回 nullptr。
     */
    static StepMotor *registerInstance(const Config &config);

    /** @brief 提交使能请求 */
    void enable();

    /** @brief 提交停止请求，并取消尚未开始发送的运动 */
    void stop();

    /**
     * @brief 速度模式
     * @param direction    0 正向，1 反向
     * @param speed        0~5000 RPM
     * @param acceleration 0~255，0 表示直接启动
     */
    void setSpeed(uint8_t direction, uint16_t speed, uint8_t acceleration);

    /**
     * @brief 位置模式
     * @param direction    0 正向，1 反向
     * @param speed        1~5000 RPM
     * @param acceleration 0~255
     * @param pulses       脉冲数
     * @param absolute     0 相对位置，1 绝对位置
     */
    void setPosition(uint8_t direction,
                     uint16_t speed,
                     uint8_t acceleration,
                     uint32_t pulses,
                     uint8_t absolute);

    /** @brief 按速度模式命令结构体同步电机启停与速度目标（适合在控制任务中周期调用） */
    void applySpeedCmd(const volatile SpeedCmd &cmd);
    void applySpeedCmd(const volatile SpeedCmd *cmd);

    /** @brief 步进电机统一控制接口（周期调用，负责分包发送 CAN 扩展帧） */
    static void control();

    [[nodiscard]] uint8_t address() const noexcept { return address_; }
    [[nodiscard]] MotorDirection reverseFlag() const noexcept { return motor_reverse_flag_; }
    [[nodiscard]] MotorWorkingState workingState() const noexcept { return stop_flag_; }
    [[nodiscard]] bool isEnabled() const noexcept { return stop_flag_ == MotorWorkingState::Enabled; }
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }
    [[nodiscard]] CAN_HandleTypeDef *canHandle() const noexcept { return can_handle_; }

private:
    void setTarget(const uint8_t *command, uint8_t length, bool repeat);
    void loadCommand(uint32_t now);
    void sendPacket();

    CAN_HandleTypeDef *can_handle_     = nullptr;
    uint8_t address_                   = 0;
    MotorDirection motor_reverse_flag_ = MotorDirection::Normal;
    MotorWorkingState stop_flag_       = MotorWorkingState::Stop;

    /* 待处理请求 */
    bool enable_pending_ = false;
    bool stop_pending_   = false;
    bool motion_pending_ = false;

    /* 最新运动目标 */
    std::array<uint8_t, kMaxCmdLen> target_cmd_{};
    uint8_t target_len_ = 0;

    /* 当前正在发送的命令 */
    std::array<uint8_t, kMaxCmdLen> send_cmd_{};
    uint8_t send_len_     = 0;
    uint8_t send_offset_  = 0;
    uint8_t packet_index_ = 0;

    uint32_t last_tx_ms_ = 0;
    bool initialized_    = false;

    static std::array<StepMotor *, kMaxCount> s_instances_;
    static std::size_t s_count_;
};

} // namespace mod
