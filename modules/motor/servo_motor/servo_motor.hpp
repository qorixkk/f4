#pragma once

#include "bsp_pwm.hpp"
#include "bsp_usart.hpp"
#include "main.h"
#include "tim.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief 舵机驱动类，支持总线舵机（USART）与 PWM 舵机两种类型。
 *
 * 采用静态对象池管理，零堆内存分配；既支持成员/静态对象通过 init() 初始化，
 * 也支持通过 registerInstance() 从静态池分配。
 */
class ServoMotor {
public:
    static constexpr std::size_t kMaxCount = 7;
    static constexpr uint8_t kFrameFirst   = 0x55U;
    static constexpr uint8_t kFrameSecond  = 0x55U;
    static constexpr uint16_t kMaxBuff     = 10U;
    static constexpr uint8_t kMoveCmd      = 0x03U;
    static constexpr uint8_t kUnloadCmd    = 0x14U;
    static constexpr uint8_t kPosReadCmd   = 0x15U;

    enum class ServoType : uint8_t {
        None = 0,
        Bus  = 1,
        Pwm  = 2,
    };

    struct Config {
        bsp::PwmChannel::Config pwm_init_config{};
        ServoType servo_type             = ServoType::None;
        UART_HandleTypeDef *usart_handle = nullptr;
        uint8_t servo_id                 = 0;
    };

    ServoMotor()  = default;
    ~ServoMotor() = default;

    ServoMotor(const ServoMotor &)            = delete;
    ServoMotor &operator=(const ServoMotor &) = delete;
    ServoMotor(ServoMotor &&)                 = delete;
    ServoMotor &operator=(ServoMotor &&)      = delete;

    /**
     * @brief 初始化当前舵机实例并注册到内部静态列表。
     * @param config 舵机初始化配置。
     * @return 成功返回 true，配置无效或超出上限返回 false。
     */
    bool init(const Config &config);

    /**
     * @brief 从内部静态对象池分配并初始化一个舵机实例（无 malloc）。
     * @param config 舵机初始化配置。
     * @return 成功返回实例指针，池满或初始化失败返回 nullptr。
     */
    static ServoMotor *registerInstance(const Config &config);

    /**
     * @brief 设置舵机目标角度（总线舵机发送串口帧，PWM 舵机设置占空比）。
     * @param angle 目标角度值（总线舵机为位置指令值，PWM 舵机为占空比）。
     */
    void setAngle(float angle);

    /**
     * @brief 发送总线舵机位置读取指令（仅 Bus 类型有效）。
     */
    void requestAngleRead();

    /**
     * @brief 发送总线舵机卸力指令（仅 Bus 类型有效）。
     */
    void unload();

    [[nodiscard]] uint8_t servoId() const noexcept { return servo_id_; }
    [[nodiscard]] float angle() const noexcept { return angle_; }
    [[nodiscard]] uint16_t recvAngle() const noexcept { return recv_angle_; }
    [[nodiscard]] ServoType type() const noexcept { return servo_type_; }
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

    [[nodiscard]] bsp::PwmChannel &pwm() noexcept { return pwm_; }
    [[nodiscard]] const bsp::PwmChannel &pwm() const noexcept { return pwm_; }
    [[nodiscard]] bsp::UsartDevice &usart() noexcept { return usart_; }
    [[nodiscard]] const bsp::UsartDevice &usart() const noexcept { return usart_; }

private:
    static void decodeCallback(bsp::UsartDevice *device);

    bsp::PwmChannel pwm_{};
    bsp::UsartDevice usart_{};

    uint8_t servo_id_     = 0;
    float angle_          = 0.0f;
    uint16_t recv_angle_  = 0;
    ServoType servo_type_ = ServoType::None;
    bool initialized_     = false;

    std::array<uint8_t, 16> angle_write_frame_{
        0x55U, 0x55U, 0x08U, kMoveCmd, 0x01U, 0xF4U, 0x01U, 0x01U,
        0x20U, 0x03U, 0x55U, 0x55U,    0x04U, kPosReadCmd, 0x01U, 0x01U,
    };

    static constexpr std::array<uint8_t, 6> kAngleReadFrame{
        0x55U, 0x55U, 0x04U, kPosReadCmd, 0x01U, 0x01U,
    };
    static constexpr std::array<uint8_t, 6> kUnloadFrame{
        0x55U, 0x55U, 0x04U, kUnloadCmd, 0x01U, 0x01U,
    };

    static std::array<ServoMotor *, kMaxCount> s_instances_;
    static std::size_t s_count_;
};

} // namespace mod
