#pragma once

#include <cstdint>

namespace mod {

/**
 * @brief Seasky host/vision serial communication protocol encoder and decoder.
 *
 * Frame format:
 *   [0]                 : kSof (0xA5)
 *   [1..2]              : data_length (uint16_t LE) = float_length * 4 + 2
 *   [3]                 : CRC8 of bytes [0..2]
 *   [4..5]              : cmd_id (uint16_t LE)
 *   [6..7]              : flags_register (uint16_t LE)
 *   [8..8+4*N-1]        : N floats (IEEE-754 LE)
 *   [6+data_len..7+len] : CRC16 of bytes [0..5+data_len] (uint16_t LE)
 */
class SeaskyProtocol {
public:
    static constexpr uint8_t kSof         = 0xA5;
    static constexpr uint8_t kOffsetBytes = 8; // bytes excluding data_length segment

    struct Header {
        uint8_t sof          = 0;
        uint16_t data_length = 0;
        uint8_t crc_check    = 0;
    };

    struct Frame {
        Header header{};
        uint16_t cmd_id     = 0;
        uint16_t frame_tail = 0;
    };

    SeaskyProtocol() = delete;

    [[nodiscard]] static uint8_t calcCrc8(const uint8_t* data, uint16_t len);
    [[nodiscard]] static bool verifyCrc8(const uint8_t* data, uint16_t len);

    [[nodiscard]] static uint16_t calcCrc16(const uint8_t* data, uint16_t len);
    [[nodiscard]] static bool verifyCrc16(const uint8_t* data, uint16_t len);

    [[nodiscard]] static bool checkHeader(Frame& frame, const uint8_t* rx_buf);

    /**
     * @brief Pack float payload and 16-bit flags register into a Seasky frame.
     * @param send_id        Signal/command ID.
     * @param flags_register 16-bit flags register.
     * @param tx_data        Pointer to float payload array.
     * @param float_length   Number of float elements in tx_data.
     * @param tx_buf         Output frame buffer (must hold at least float_length*4 + 10 bytes).
     * @param tx_buf_len     Optional output parameter receiving the total frame length.
     * @return Total packed frame length in bytes (0 if tx_buf is nullptr or tx_data is null with float_length > 0).
     */
    static uint16_t packSendData(uint16_t send_id,
                                 uint16_t flags_register,
                                 const float* tx_data,
                                 uint8_t float_length,
                                 uint8_t* tx_buf,
                                 uint16_t* tx_buf_len = nullptr);

    /**
     * @brief Parse and verify a received Seasky protocol frame.
     * @param rx_buf         Raw received frame buffer.
     * @param flags_register Output 16-bit flags register.
     * @param rx_data        Output payload buffer (receives data_length - 2 bytes).
     * @param max_rx_len     Optional capacity guard for rx_data (0 disables capacity check).
     * @return Parsed cmd_id on success, or 0 on header/CRC/length error.
     */
    [[nodiscard]] static uint16_t parseRecvData(const uint8_t* rx_buf,
                                                uint16_t& flags_register,
                                                uint8_t* rx_data,
                                                uint16_t max_rx_len = 0);
};

} // namespace mod
