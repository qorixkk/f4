/**
 * @file bsp_flash.cpp
 * @brief BSP 层 STM32F4 片上 Flash 驱动实现，提供扇区擦除、单/跨扇区按字编程、读取及扇区映射功能。
 */

#include "bsp_flash.hpp"

#include <cstring>

namespace bsp {

/**
 * @brief 按扇区擦除指定起始地址对应的片上 Flash 区域。
 * @param address 目标起始地址（自动映射到所属扇区编号）。
 * @param sector_count 连续擦除的扇区数量。
 */
void Flash::erase(uint32_t address, uint16_t sector_count) noexcept {
    FLASH_EraseInitTypeDef flash_erase{};
    uint32_t error = 0;

    flash_erase.Sector = getSector(address);
    flash_erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    // 供电电压范围 2.7V~3.6V（3.3V 系统），支持 32 位字宽并行擦写
    flash_erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    flash_erase.NbSectors = sector_count;

    // 操作 Flash 寄存器前需解锁，操作完成后立即上锁防止误写
    HAL_FLASH_Unlock();
    HAL_FLASHEx_Erase(&flash_erase, &error);
    HAL_FLASH_Lock();
}

/**
 * @brief 在单个扇区范围内按 32 位字顺序写入数据。
 * @param start_address 写入起始地址（须 4 字节对齐）。
 * @param buf 源数据缓冲区指针（uint32_t 数组）。
 * @param len 写入字数（单位：32 位字）。
 * @return 全部写入成功返回 true；参数无效或编程失败返回 false。
 */
bool Flash::writeSingle(uint32_t start_address, const uint32_t *buf, uint32_t len) noexcept {
    if (len == 0u) {
        return true;
    }
    if (buf == nullptr) {
        return false;
    }

    HAL_FLASH_Unlock();

    uint32_t uw_address = start_address;
    // 以当前扇区的下一扇区首地址作为写入上界，防止越界覆盖相邻扇区
    const uint32_t end_address = getNextAddress(start_address);
    const uint32_t *data_buf = buf;
    uint32_t data_len = 0u;

    while (uw_address <= end_address) {
        // 按 32 位字（FLASH_TYPEPROGRAM_WORD）逐字编程，每次地址步进 4 字节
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

/**
 * @brief 在指定的起止地址区间内（可跨多个扇区）按 32 位字顺序写入数据。
 * @param start_address 写入起始地址（须 4 字节对齐）。
 * @param end_address 允许写入的结束地址上界。
 * @param buf 源数据缓冲区指针（uint32_t 数组）。
 * @param len 写入字数（单位：32 位字）。
 * @return 全部写入成功返回 true；参数无效或编程失败返回 false。
 */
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

/**
 * @brief 从指定 Flash 物理地址连续读取若干个 32 位字到 RAM 缓冲区。
 * @param address 源 Flash 地址。
 * @param buf 目标 RAM 缓冲区指针。
 * @param len 读取字数（单位：32 位字）。
 */
void Flash::read(uint32_t address, uint32_t *buf, uint32_t len) noexcept {
    if (buf == nullptr || len == 0u) {
        return;
    }
    // Flash 映射到统一内存地址空间，可直接通过 memcpy 读取
    std::memcpy(buf, reinterpret_cast<const void *>(static_cast<uintptr_t>(address)), len * sizeof(uint32_t));
}

/**
 * @brief 根据 Flash 物理地址查询对应的 STM32F4 HAL 扇区编号（Sector 0 ~ 11）。
 * @param address 目标 Flash 地址。
 * @return 对应的 FLASH_SECTOR_x 常量；超出范围时回退返回 FLASH_SECTOR_11。
 */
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
