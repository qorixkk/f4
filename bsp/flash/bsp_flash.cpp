#include "bsp_flash.hpp"

#include <cstring>

namespace bsp {

void Flash::erase(uint32_t address, uint16_t sector_count) noexcept {
    FLASH_EraseInitTypeDef flash_erase{};
    uint32_t error = 0;

    flash_erase.Sector = getSector(address);
    flash_erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    flash_erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    flash_erase.NbSectors = sector_count;

    HAL_FLASH_Unlock();
    HAL_FLASHEx_Erase(&flash_erase, &error);
    HAL_FLASH_Lock();
}

bool Flash::writeSingle(uint32_t start_address, const uint32_t *buf, uint32_t len) noexcept {
    if (len == 0u) {
        return true;
    }
    if (buf == nullptr) {
        return false;
    }

    HAL_FLASH_Unlock();

    uint32_t uw_address = start_address;
    const uint32_t end_address = getNextAddress(start_address);
    const uint32_t *data_buf = buf;
    uint32_t data_len = 0u;

    while (uw_address <= end_address) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, uw_address, *data_buf) == HAL_OK) {
            uw_address += 4u;
            data_buf++;
            data_len++;
            if (data_len == len) {
                break;
            }
        } else {
            HAL_FLASH_Lock();
            return false;
        }
    }

    HAL_FLASH_Lock();
    return true;
}

bool Flash::writeMulti(uint32_t start_address, uint32_t end_address, const uint32_t *buf, uint32_t len) noexcept {
    if (len == 0u) {
        return true;
    }
    if (buf == nullptr) {
        return false;
    }

    HAL_FLASH_Unlock();

    uint32_t uw_address = start_address;
    const uint32_t *data_buf = buf;
    uint32_t data_len = 0u;

    while (uw_address <= end_address) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, uw_address, *data_buf) == HAL_OK) {
            uw_address += 4u;
            data_buf++;
            data_len++;
            if (data_len == len) {
                break;
            }
        } else {
            HAL_FLASH_Lock();
            return false;
        }
    }

    HAL_FLASH_Lock();
    return true;
}

void Flash::read(uint32_t address, uint32_t *buf, uint32_t len) noexcept {
    if (buf == nullptr || len == 0u) {
        return;
    }
    std::memcpy(buf, reinterpret_cast<const void *>(static_cast<uintptr_t>(address)), len * sizeof(uint32_t));
}

uint32_t Flash::getSector(uint32_t address) noexcept {
    if ((address < kSector1) && (address >= kSector0)) {
        return FLASH_SECTOR_0;
    }
    if ((address < kSector2) && (address >= kSector1)) {
        return FLASH_SECTOR_1;
    }
    if ((address < kSector3) && (address >= kSector2)) {
        return FLASH_SECTOR_2;
    }
    if ((address < kSector4) && (address >= kSector3)) {
        return FLASH_SECTOR_3;
    }
    if ((address < kSector5) && (address >= kSector4)) {
        return FLASH_SECTOR_4;
    }
    if ((address < kSector6) && (address >= kSector5)) {
        return FLASH_SECTOR_5;
    }
    if ((address < kSector7) && (address >= kSector6)) {
        return FLASH_SECTOR_6;
    }
    if ((address < kSector8) && (address >= kSector7)) {
        return FLASH_SECTOR_7;
    }
    if ((address < kSector9) && (address >= kSector8)) {
        return FLASH_SECTOR_8;
    }
    if ((address < kSector10) && (address >= kSector9)) {
        return FLASH_SECTOR_9;
    }
    if ((address < kSector11) && (address >= kSector10)) {
        return FLASH_SECTOR_10;
    }
    if ((address < kSector12) && (address >= kSector11)) {
        return FLASH_SECTOR_11;
    }
    return FLASH_SECTOR_11;
}

} // namespace bsp
