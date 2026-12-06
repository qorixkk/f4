#pragma once

#include "referee_UI.hpp"
#include "rm_referee.hpp"

#include <array>
#include <cstdint>

namespace mod {

/**
 * @brief Robot UI task manager (decoupled from application/robot_def.h).
 *
 * Application layer updates DisplayState fields; RefereeUiTask detects changes
 * and pushes incremental UI updates over Referee/RefereeUi.
 */
class RefereeUiTask {
public:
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

    struct DirtyFlags {
        uint32_t chassis_flag : 1;
        uint32_t gimbal_flag : 1;
        uint32_t shoot_flag : 1;
        uint32_t lid_flag : 1;
        uint32_t friction_flag : 1;
        uint32_t power_flag : 1;
    };

    struct DisplayState {
        DirtyFlags   flags{};
        ChassisMode  chassis_mode  = ChassisMode::ZeroForce;
        GimbalMode   gimbal_mode   = GimbalMode::ZeroForce;
        ShootMode    shoot_mode    = ShootMode::Off;
        FrictionMode friction_mode = FrictionMode::Off;
        LidMode      lid_mode      = LidMode::Open;
        float        chassis_power_mx = 0.0f;

        ChassisMode  chassis_last_mode  = ChassisMode::ZeroForce;
        GimbalMode   gimbal_last_mode   = GimbalMode::ZeroForce;
        ShootMode    shoot_last_mode    = ShootMode::Off;
        FrictionMode friction_last_mode = FrictionMode::Off;
        LidMode      lid_last_mode      = LidMode::Open;
        float        chassis_last_power_mx = 0.0f;
    };

    RefereeUiTask() = default;
    ~RefereeUiTask() = default;

    RefereeUiTask(const RefereeUiTask &)            = delete;
    RefereeUiTask &operator=(const RefereeUiTask &) = delete;
    RefereeUiTask(RefereeUiTask &&)                 = delete;
    RefereeUiTask &operator=(RefereeUiTask &&)      = delete;

    /**
     * @brief Initialize referee USART (via Referee::instance()) and bind DisplayState.
     */
    RefereeInfo *init(UART_HandleTypeDef *referee_usart_handle, DisplayState *ui_data);

    /**
     * @brief Bind an already-initialized Referee instance and DisplayState.
     */
    bool init(Referee &referee, DisplayState *ui_data) noexcept;

    /**
     * @brief Draw static UI elements once after robot_id is received (call before periodic task loop).
     */
    void initUi();

    /**
     * @brief Periodic UI task entry (runs test mode if enabled and refreshes changed UI elements).
     */
    void task();

    /**
     * @brief Refresh only the UI elements whose mode/value changed since the last refresh.
     */
    void refresh();

    /**
     * @brief Optional self-test helper that cycles modes automatically to verify referee UI link.
     */
    void runModeTest() noexcept;

    [[nodiscard]] RefereeUi &ui() noexcept { return ui_; }
    [[nodiscard]] DisplayState *displayState() noexcept { return interactive_data_; }

    static RefereeUiTask &instance() noexcept;

private:
    void checkChanges() noexcept;

    Referee     *referee_          = nullptr;
    RefereeUi    ui_{};
    DisplayState *interactive_data_ = nullptr;

    std::array<GraphData, 10>  shoot_lines_{};
    std::array<GraphData, 3>   energy_{};
    std::array<StringData, 6>  state_static_{};
    std::array<StringData, 6>  state_dynamic_{};
    std::array<uint32_t, 5>    shoot_line_location_{540, 960, 490, 515, 565};

    uint8_t  test_count_  = 0;
    uint16_t test_count1_ = 0;
};

} // namespace mod
