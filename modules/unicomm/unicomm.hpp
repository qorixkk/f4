#pragma once

#include <cstdint>

namespace mod {

/**
 * @brief Hardware-agnostic universal framing & checksum protocol utility.
 *
 * Operates purely on raw byte buffers so upper-layer modules can define custom
 * frame headers, optional length fields, optional tails, and CRC8/CRC16 checks
 * independent of the underlying transport (CAN, UART, USB, SPI, etc.).
 *
 * Frame layout:
 *   [header (1B)] [len (1B, if variable_length)] [payload (N B)]
 *   [checksum (0/1/2 B, LE)] [tail (1B, if use_tail)]
 */
class UniComm {
public:
    static constexpr uint16_t kMaxPayloadSize   = 128;
    static constexpr uint16_t kMaxFrameOverhead = 5; // header(1) + len(1) + crc16(2) + tail(1)

    enum class ChecksumType : uint8_t {
        None  = 0,
        Crc8  = 1,
        Crc16 = 2,
    };

    struct Config {
        uint8_t header             = 0xA5;
        uint8_t tail               = 0x00;
        bool use_tail              = false;
        bool variable_length       = false;
        uint16_t fixed_payload_len = 0;
        ChecksumType checksum      = ChecksumType::Crc8;
    };

    UniComm() = default;
    explicit UniComm(const Config& config) noexcept : config_(config) {}

    void configure(const Config& config) noexcept { config_ = config; }
    [[nodiscard]] const Config& config() const noexcept { return config_; }

    /**
     * @brief Total non-payload overhead bytes for the current frame configuration.
     */
    [[nodiscard]] uint16_t frameOverhead() const noexcept;

    /**
     * @brief Pack a payload into a framed byte buffer.
     * @return Total framed byte count on success, or 0 on invalid arguments / insufficient capacity.
     */
    [[nodiscard]] uint16_t pack(const uint8_t* payload,
                                uint16_t payload_len,
                                uint8_t* out_buf,
                                uint16_t out_capacity) const noexcept;

    /**
     * @brief Locate header, validate length/tail/checksum, and extract payload from a raw buffer.
     * @return Extracted payload length in bytes on success, or 0 if no valid frame is found.
     */
    [[nodiscard]] uint16_t unpack(const uint8_t* raw_buf,
                                  uint16_t raw_len,
                                  uint8_t* out_payload,
                                  uint16_t out_capacity) const noexcept;

private:
    [[nodiscard]] uint16_t checksumSize() const noexcept;

    Config config_{};
};

} // namespace mod
