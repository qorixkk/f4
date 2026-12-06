#pragma once

#include "bsp_usart.hpp"
#include "daemon.hpp"
#include "referee_protocol.hpp"
#include "rm_referee.hpp"

#include <cstdint>

namespace mod {

#pragma pack(1)
struct RefereeVtInfo {
    RefereeId        referee_id{};
    FrameHeader      frame_header{};
    uint16_t         cmd_id = 0;
    Custom2RobotData custom2robot{};      // 0x0302 自定义控制器发机器人
    Client2RobotData self_client2robot{}; // 0x0311 自定义客户端发机器人
    uint8_t          init_flag = 0;
};
#pragma pack()

/**
 * @brief Video-transmission (图传) link referee receiver & transmitter.
 *
 * Independent from the conventional referee link so single-board robots
 * can run both links simultaneously.
 */
class RefereeVt {
public:
    static constexpr uint16_t kRxBufferSize = 255;

    RefereeVt() = default;
    ~RefereeVt() = default;

    RefereeVt(const RefereeVt &)            = delete;
    RefereeVt &operator=(const RefereeVt &) = delete;
    RefereeVt(RefereeVt &&)                 = delete;
    RefereeVt &operator=(RefereeVt &&)      = delete;

    /**
     * @brief Initialize VT-link USART (DMA+IDLE) and Daemon timeout supervision.
     */
    bool init(UART_HandleTypeDef *vt_usart_handle);

    /**
     * @brief Send packet to custom client via VT link (DMA + osDelay(20)).
     */
    void sendSelfClient(const uint8_t *data, uint16_t tx_len) const;

    /**
     * @brief Send packet to custom controller via VT link (DMA + osDelay(100)).
     */
    void sendCustom(const uint8_t *data, uint16_t tx_len) const;

    [[nodiscard]] bool isOnline() const noexcept;
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

    [[nodiscard]] RefereeVtInfo &info() noexcept { return info_; }
    [[nodiscard]] const RefereeVtInfo &info() const noexcept { return info_; }

    static RefereeVt &instance() noexcept;

private:
    void parseBuffer(const uint8_t *buff, uint16_t total_len) noexcept;
    void onRx(bsp::UsartDevice *dev) noexcept;
    void onLost() noexcept;

    static void rxTrampoline(bsp::UsartDevice *dev);
    static void lostTrampoline(void *owner);

    RefereeVtInfo    info_{};
    bsp::UsartDevice usart_{};
    Daemon           daemon_{};
    bool             initialized_ = false;
};

} // namespace mod
