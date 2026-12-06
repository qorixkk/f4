#pragma once

#include <cstdint>

extern "C" {
#include "main.h"
}

namespace bsp {

/**
 * @brief STM32F4 internal Flash erase/read/write utility.
 */
class Flash {
public:
    /* Base addresses of Flash sectors */
    static constexpr uint32_t kSector0  = 0x08000000u; /* 16 Kbytes  */
    static constexpr uint32_t kSector1  = 0x08004000u; /* 16 Kbytes  */
    static constexpr uint32_t kSector2  = 0x08008000u; /* 16 Kbytes  */
    static constexpr uint32_t kSector3  = 0x0800C000u; /* 16 Kbytes  */
    static constexpr uint32_t kSector4  = 0x08010000u; /* 64 Kbytes  */
    static constexpr uint32_t kSector5  = 0x08020000u; /* 128 Kbytes */
    static constexpr uint32_t kSector6  = 0x08040000u; /* 128 Kbytes */
    static constexpr uint32_t kSector7  = 0x08060000u; /* 128 Kbytes */
    static constexpr uint32_t kSector8  = 0x08080000u; /* 128 Kbytes */
    static constexpr uint32_t kSector9  = 0x080A0000u; /* 128 Kbytes */
    static constexpr uint32_t kSector10 = 0x080C0000u; /* 128 Kbytes */
    static constexpr uint32_t kSector11 = 0x080E0000u; /* 128 Kbytes */

    static constexpr uint32_t kEndAddr  = 0x08100000u;

    static constexpr uint32_t kSector12 = 0x08100000u; /* 16 Kbytes  */
    static constexpr uint32_t kSector13 = 0x08104000u; /* 16 Kbytes  */
    static constexpr uint32_t kSector14 = 0x08108000u; /* 16 Kbytes  */
    static constexpr uint32_t kSector15 = 0x0810C000u; /* 16 Kbytes  */
    static constexpr uint32_t kSector16 = 0x08110000u; /* 64 Kbytes  */
    static constexpr uint32_t kSector17 = 0x08120000u; /* 128 Kbytes */
    static constexpr uint32_t kSector18 = 0x08140000u; /* 128 Kbytes */
    static constexpr uint32_t kSector19 = 0x08160000u; /* 128 Kbytes */
    static constexpr uint32_t kSector20 = 0x08180000u; /* 128 Kbytes */
    static constexpr uint32_t kSector21 = 0x081A0000u; /* 128 Kbytes */
    static constexpr uint32_t kSector22 = 0x081C0000u; /* 128 Kbytes */
    static constexpr uint32_t kSector23 = 0x081E0000u; /* 128 Kbytes */

    Flash() = delete;

    /**
     * @brief Erase Flash sectors starting at @p address.
     * @param address Flash address
     * @param sector_count Number of sectors to erase
     */
    static void erase(uint32_t address, uint16_t sector_count) noexcept;

    /**
     * @brief Write 32-bit words into a single Flash sector.
     * @param start_address Start Flash address
     * @param buf Source word buffer
     * @param len Number of 32-bit words
     * @return true on success, false on failure
     */
    static bool writeSingle(uint32_t start_address, const uint32_t *buf, uint32_t len) noexcept;

    /**
     * @brief Write 32-bit words across multiple Flash sectors up to @p end_address.
     * @param start_address Start Flash address
     * @param end_address End Flash address (inclusive bound)
     * @param buf Source word buffer
     * @param len Number of 32-bit words
     * @return true on success, false on failure
     */
    static bool writeMulti(uint32_t start_address, uint32_t end_address, const uint32_t *buf, uint32_t len) noexcept;

    /**
     * @brief Read 32-bit words from Flash.
     * @param address Flash address
     * @param buf Destination word buffer
     * @param len Number of 32-bit words
     */
    static void read(uint32_t address, uint32_t *buf, uint32_t len) noexcept;

    /**
     * @brief Get the base address of the next Flash sector.
     */
    static constexpr uint32_t getNextAddress(uint32_t address) noexcept {
        if ((address < kSector1) && (address >= kSector0)) {
            return kSector1;
        }
        if ((address < kSector2) && (address >= kSector1)) {
            return kSector2;
        }
        if ((address < kSector3) && (address >= kSector2)) {
            return kSector3;
        }
        if ((address < kSector4) && (address >= kSector3)) {
            return kSector4;
        }
        if ((address < kSector5) && (address >= kSector4)) {
            return kSector5;
        }
        if ((address < kSector6) && (address >= kSector5)) {
            return kSector6;
        }
        if ((address < kSector7) && (address >= kSector6)) {
            return kSector7;
        }
        if ((address < kSector8) && (address >= kSector7)) {
            return kSector8;
        }
        if ((address < kSector9) && (address >= kSector8)) {
            return kSector9;
        }
        if ((address < kSector10) && (address >= kSector9)) {
            return kSector10;
        }
        if ((address < kSector11) && (address >= kSector10)) {
            return kSector11;
        }
        return kEndAddr;
    }

    /**
     * @brief Get the HAL sector index for @p address.
     */
    static uint32_t getSector(uint32_t address) noexcept;
};

} // namespace bsp
