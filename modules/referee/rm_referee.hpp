#pragma once

#include "bsp_usart.hpp"
#include "daemon.hpp"
#include "referee_protocol.hpp"

#include <cstdint>

namespace mod {

#pragma pack(1)
struct RefereeId {
    uint8_t  robot_color       = 0; // 机器人颜色 (kRobotRed / kRobotBlue)
    uint16_t robot_id          = 0; // 本机器人 ID
    uint16_t client_id         = 0; // 本机器人对应的客户端 ID
    uint16_t receiver_robot_id = 0; // 机器人车间通信时接收者的 ID，必须和本机器人同颜色
};

struct RefereeInfo {
    RefereeId              referee_id{};
    FrameHeader            frame_header{};
    uint16_t               cmd_id = 0;
    GameState              game_state{};       // 0x0001
    GameResult             game_result{};      // 0x0002
    GameRobotHp            game_robot_hp{};    // 0x0003
    EventData              event_data{};       // 0x0101
    RefereeWarning         warn_data{};        // 0x0104
    DartInfo               dart_data{};        // 0x0105
    GameRobotState         game_robot_state{}; // 0x0201
    PowerHeatData          power_heat_data{};  // 0x0202
    GameRobotPos           game_robot_pos{};   // 0x0203
    BuffMusk               buff_musk{};        // 0x0204
    RobotHurt              robot_hurt{};       // 0x0206
    ShootData              shoot_data{};       // 0x0207
    ProjectileAllowance    allowance_data{};   // 0x0208
    RfidStatus             rfid_data{};        // 0x0209
    MapCommand             map_data{};         // 0x0303
    CommunicateReceiveData receive_data{};     // 0x0301
    uint8_t                init_flag = 0;
};
#pragma pack()

/**
 * @brief Conventional-link RoboMaster referee receiver & transmitter.
 */
class Referee {
public:
    static constexpr uint16_t kRxBufferSize = 255;

    Referee() = default;
    ~Referee() = default;

    Referee(const Referee &)            = delete;
    Referee &operator=(const Referee &) = delete;
    Referee(Referee &&)                 = delete;
    Referee &operator=(Referee &&)      = delete;

    /**
     * @brief Initialize referee USART (DMA+IDLE) and Daemon timeout supervision.
     * @param usart_handle UART handle (e.g. USART6 on C-board).
     */
    bool init(UART_HandleTypeDef *usart_handle);

    /**
     * @brief Send UI or inter-robot communication frame via DMA, followed by rate-limiting osDelay(34).
     */
    void send(const uint8_t *data, uint16_t tx_len) const;

    /**
     * @brief Populate referee_id (color, robot_id, client_id) from received GameRobotState.
     */
    void determineRobotId() noexcept;

    [[nodiscard]] bool isOnline() const noexcept;
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

    [[nodiscard]] RefereeInfo &info() noexcept { return info_; }
    [[nodiscard]] const RefereeInfo &info() const noexcept { return info_; }

    static Referee &instance() noexcept;

private:
    void parseBuffer(const uint8_t *buff, uint16_t total_len) noexcept;
    void onRx(bsp::UsartDevice *dev) noexcept;
    void onLost() noexcept;

    static void rxTrampoline(bsp::UsartDevice *dev);
    static void lostTrampoline(void *owner);

    RefereeInfo      info_{};
    bsp::UsartDevice usart_{};
    Daemon           daemon_{};
    bool             initialized_ = false;
};

} // namespace mod
