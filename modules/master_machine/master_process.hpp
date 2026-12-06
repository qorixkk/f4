#pragma once

#include "bsp_usart.hpp"
#include "daemon.hpp"
#include "seasky_protocol.hpp"

#include <array>
#include <cstdint>

namespace mod {

enum class FireMode : uint8_t {
    NoFire   = 0,
    AutoFire = 1,
    AutoAim  = 2,
};

enum class TargetState : uint8_t {
    NoTarget    = 0,
    Converging  = 1,
    ReadyToFire = 2,
};

enum class TargetType : uint8_t {
    NoTarget  = 0,
    Hero1     = 1,
    Engineer2 = 2,
    Infantry3 = 3,
    Infantry4 = 4,
    Infantry5 = 5,
    Outpost   = 6,
    Sentry    = 7,
    Base      = 8,
};

enum class EnemyColor : uint8_t {
    None = 0,
    Blue = 1,
    Red  = 2,
};

enum class WorkMode : uint8_t {
    Aim       = 0,
    SmallBuff = 1,
    BigBuff   = 2,
};

enum class BulletSpeed : uint8_t {
    None       = 0,
    BigAmu10   = 10,
    SmallAmu15 = 15,
    BigAmu16   = 16,
    SmallAmu18 = 18,
    SmallAmu30 = 30,
};

#pragma pack(push, 1)
struct VisionRecvData {
    FireMode fire_mode       = FireMode::NoFire;
    TargetState target_state = TargetState::NoTarget;
    TargetType target_type   = TargetType::NoTarget;

    float pitch = 0.0f;
    float yaw   = 0.0f;
};

struct VisionSendData {
    EnemyColor enemy_color   = EnemyColor::None;
    WorkMode work_mode       = WorkMode::Aim;
    BulletSpeed bullet_speed = BulletSpeed::None;

    float yaw   = 0.0f;
    float pitch = 0.0f;
    float roll  = 0.0f;
};
#pragma pack(pop)

/**
 * @brief Vision / host-PC communication module over UART or USB VCP using SeaskyProtocol
 *        and mod::Daemon offline detection.
 */
class MasterProcess {
public:
    static constexpr uint16_t kVisionRecvSize   = 18u;
    static constexpr uint16_t kVisionSendSize   = 36u;
    static constexpr uint16_t kDefaultCmdId     = 0x02u;
    static constexpr uint16_t kUartDaemonReload = 10u;
    static constexpr uint16_t kVcpDaemonReload  = 5u;

    enum class Transport : uint8_t {
        Uart = 0,
        Vcp  = 1,
    };

    struct Config {
        Transport transport              = Transport::Vcp;
        UART_HandleTypeDef* usart_handle = nullptr;
        uint16_t daemon_reload_count     = 0; ///< 0 uses transport default (10 UART / 5 VCP)
    };

    MasterProcess()  = default;
    ~MasterProcess() = default;

    MasterProcess(const MasterProcess&)            = delete;
    MasterProcess& operator=(const MasterProcess&) = delete;
    MasterProcess(MasterProcess&&)                 = delete;
    MasterProcess& operator=(MasterProcess&&)      = delete;

    /**
     * @brief Access the default global MasterProcess instance.
     */
    static MasterProcess& instance() noexcept;

    /**
     * @brief Initialize vision communication with explicit transport configuration.
     * @return Pointer to internal VisionRecvData on success, or nullptr on failure.
     */
    VisionRecvData* visionInit(const Config& config);

    /**
     * @brief Initialize vision communication (uses UART when handle != nullptr, otherwise USB VCP).
     * @return Pointer to internal VisionRecvData on success, or nullptr on failure.
     */
    VisionRecvData* visionInit(UART_HandleTypeDef* handle = nullptr);

    /**
     * @brief Pack and transmit the current VisionSendData via the configured transport.
     */
    void visionSend();

    /**
     * @brief Update enemy color, work mode, and bullet speed flags in outgoing data.
     */
    void setFlag(EnemyColor enemy_color, WorkMode work_mode, BulletSpeed bullet_speed) noexcept;

    /**
     * @brief Update IMU Euler attitude (yaw, pitch, roll) in outgoing data.
     */
    void setAltitude(float yaw, float pitch, float roll) noexcept;

    [[nodiscard]] VisionRecvData& recvData() noexcept { return recv_data_; }
    [[nodiscard]] const VisionRecvData& recvData() const noexcept { return recv_data_; }
    [[nodiscard]] const VisionSendData& sendData() const noexcept { return send_data_; }
    [[nodiscard]] bool isOnline() const noexcept { return daemon_.isOnline(); }
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }
    [[nodiscard]] Transport transport() const noexcept { return transport_; }
    [[nodiscard]] uint16_t lastFlagsRegister() const noexcept { return last_rx_flags_; }

private:
    static void uartRxCallback(bsp::UsartDevice* device);
    static void vcpRxCallback(uint16_t recv_len);
    static void offlineCallback(void* owner);

    void decodeFrame(const uint8_t* raw_buf);

    bsp::UsartDevice usart_dev_{};
    Daemon daemon_{};
    uint8_t* vcp_rx_buff_ = nullptr;

    std::array<uint8_t, kVisionSendSize> send_buff_{};
    VisionRecvData recv_data_{};
    VisionSendData send_data_{};

    Transport transport_    = Transport::Vcp;
    uint16_t last_rx_flags_ = 0;
    bool initialized_       = false;

    static MasterProcess* s_vcp_owner_;
};

} // namespace mod
