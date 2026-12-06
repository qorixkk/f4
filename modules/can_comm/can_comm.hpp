#pragma once

#include "bsp_can.hpp"
#include "daemon.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief Multi-board CAN communication module with frame header/tail,
 *        multi-frame chunking/reassembly (8-byte bxCAN frames), CRC8 verification,
 *        and daemon-based offline detection.
 *
 * Frame layout:
 *   [0]               : kHeader ('s')
 *   [1]               : data_len
 *   [2 .. 2+len-1]    : payload bytes
 *   [2+len]           : crc8(payload, data_len)
 *   [3+len]           : kTail ('e')
 */
class CanComm {
public:
    static constexpr std::size_t kMaxCount    = 4;
    static constexpr uint8_t kMaxBuffSize     = 60;
    static constexpr uint8_t kHeader          = 's';
    static constexpr uint8_t kTail            = 'e';
    static constexpr uint8_t kOffsetBytes     = 4; // 's' + data_len + crc8 + 'e'
    static constexpr uint8_t kMaxRawBuffSize  = kMaxBuffSize + kOffsetBytes;

    struct Config {
        bsp::CanDevice::Config can_config{};
        uint8_t send_data_len = 0;
        uint8_t recv_data_len = 0;
        uint16_t daemon_count = 100;
    };

    CanComm()  = default;
    ~CanComm() = default;

    CanComm(const CanComm&)            = delete;
    CanComm& operator=(const CanComm&) = delete;
    CanComm(CanComm&&)                 = delete;
    CanComm& operator=(CanComm&&)      = delete;

    /**
     * @brief Initialize this CanComm instance (zero heap allocation).
     */
    bool init(const Config& config);

    /**
     * @brief Allocate a CanComm from the internal static pool (no malloc) and initialize it.
     */
    static CanComm* registerInstance(const Config& config);

    /**
     * @brief Pack payload with header/length/CRC8/tail and transmit over CAN in <=8-byte chunks.
     * @param data Pointer to payload of length send_data_len configured during init().
     */
    void send(const uint8_t* data);

    /**
     * @brief Get pointer to the latest unpacked receive payload and clear the update flag.
     */
    [[nodiscard]] void* get() noexcept;

    /**
     * @brief Typed accessor for unpacked receive payload (clears update flag).
     */
    template <typename T>
    [[nodiscard]] const T* getAs() noexcept {
        static_assert(sizeof(T) <= kMaxBuffSize, "Payload type exceeds CanComm::kMaxBuffSize");
        return static_cast<const T*>(get());
    }

    /**
     * @brief Read-only access to the unpacked receive buffer without clearing update flag.
     */
    [[nodiscard]] const uint8_t* data() const noexcept { return unpacked_recv_data_.data(); }

    [[nodiscard]] bool isOnline() const noexcept { return daemon_.isOnline(); }
    [[nodiscard]] bool isUpdated() const noexcept { return update_flag_; }
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }
    [[nodiscard]] uint8_t sendDataLen() const noexcept { return send_data_len_; }
    [[nodiscard]] uint8_t recvDataLen() const noexcept { return recv_data_len_; }

private:
    void resetRx() noexcept;

    static void rxCallback(bsp::CanDevice* device);
    static void lostCallback(void* owner);

    bsp::CanDevice can_dev_{};
    Daemon daemon_{};

    uint8_t send_data_len_ = 0;
    uint8_t send_buf_len_  = 0;
    std::array<uint8_t, kMaxRawBuffSize> raw_sendbuf_{};

    uint8_t recv_data_len_ = 0;
    uint8_t recv_buf_len_  = 0;
    std::array<uint8_t, kMaxRawBuffSize> raw_recvbuf_{};
    std::array<uint8_t, kMaxBuffSize> unpacked_recv_data_{};

    uint8_t recv_state_    = 0;
    uint8_t cur_recv_len_  = 0;
    bool update_flag_      = false;
    bool initialized_      = false;

    static std::array<CanComm, kMaxCount> s_pool_;
    static std::size_t s_pool_used_;
};

} // namespace mod
