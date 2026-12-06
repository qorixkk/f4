#pragma once

#include <cstdint>

namespace mod {

/**
 * @brief Official RoboMaster referee system CRC8 and CRC16 checksum utilities.
 */
class RefereeCrc {
public:
    static constexpr uint8_t  kCrc8Init  = 0xFF;
    static constexpr uint16_t kCrc16Init = 0xFFFF;

    RefereeCrc() = delete;

    static uint8_t getCrc8(const uint8_t *message, uint16_t length, uint8_t crc8 = kCrc8Init) noexcept;
    static bool verifyCrc8(const uint8_t *message, uint16_t length) noexcept;
    static void appendCrc8(uint8_t *message, uint16_t length) noexcept;

    static uint16_t getCrc16(const uint8_t *message, uint32_t length, uint16_t crc16 = kCrc16Init) noexcept;
    static bool verifyCrc16(const uint8_t *message, uint32_t length) noexcept;
    static void appendCrc16(uint8_t *message, uint32_t length) noexcept;
};

} // namespace mod
