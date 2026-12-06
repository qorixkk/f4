/**
 ******************************************************************************
 * @file    bsp_dwt.cpp
 * @author  Wang Hongxi
 * @author  modified by Neo with annotation
 * @version V1.2.0
 * @date    2022/3/8
 * @brief   DWT high-resolution timer and delay implementation
 ******************************************************************************
 */

#include "bsp_dwt.h"

#include <cstdint>

namespace bsp {

Dwt::Time Dwt::sys_time_{};
uint32_t Dwt::cpu_freq_hz_ = 0;
uint32_t Dwt::cpu_freq_hz_ms_ = 0;
uint32_t Dwt::cpu_freq_hz_us_ = 0;
uint32_t Dwt::cyccnt_round_count_ = 0;
uint32_t Dwt::cyccnt_last_ = 0;
uint64_t Dwt::cyccnt64_ = 0;

void Dwt::cntUpdate() noexcept {
    static volatile uint8_t bit_locker = 0;
    if (!bit_locker) {
        bit_locker = 1;
        const volatile uint32_t cnt_now = DWT->CYCCNT;
        if (cnt_now < cyccnt_last_) {
            cyccnt_round_count_++;
        }

        cyccnt_last_ = DWT->CYCCNT;
        bit_locker = 0;
    }
}

void Dwt::init(uint32_t cpu_freq_mhz) noexcept {
    /* 使能DWT外设 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* DWT CYCCNT寄存器计数清0 */
    DWT->CYCCNT = 0u;

    /* 使能Cortex-M DWT CYCCNT寄存器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    cpu_freq_hz_ = cpu_freq_mhz * 1000000u;
    cpu_freq_hz_ms_ = cpu_freq_hz_ / 1000u;
    cpu_freq_hz_us_ = cpu_freq_hz_ / 1000000u;
    cyccnt_round_count_ = 0u;

    cntUpdate();
}

float Dwt::getDeltaT(uint32_t *cnt_last) noexcept {
    const volatile uint32_t cnt_now = DWT->CYCCNT;
    const float dt = static_cast<float>(static_cast<uint32_t>(cnt_now - *cnt_last)) /
                     static_cast<float>(cpu_freq_hz_);
    *cnt_last = cnt_now;

    cntUpdate();

    return dt;
}

double Dwt::getDeltaT64(uint32_t *cnt_last) noexcept {
    const volatile uint32_t cnt_now = DWT->CYCCNT;
    const double dt = static_cast<double>(static_cast<uint32_t>(cnt_now - *cnt_last)) /
                      static_cast<double>(cpu_freq_hz_);
    *cnt_last = cnt_now;

    cntUpdate();

    return dt;
}

void Dwt::sysTimeUpdate() noexcept {
    const volatile uint32_t cnt_now = DWT->CYCCNT;

    cntUpdate();

    cyccnt64_ = static_cast<uint64_t>(cyccnt_round_count_) * static_cast<uint64_t>(UINT32_MAX) +
                static_cast<uint64_t>(cnt_now);
    const uint64_t cnt_temp1 = cyccnt64_ / cpu_freq_hz_;
    const uint64_t cnt_temp2 = cyccnt64_ - cnt_temp1 * cpu_freq_hz_;
    sys_time_.s = static_cast<uint32_t>(cnt_temp1);
    sys_time_.ms = static_cast<uint16_t>(cnt_temp2 / cpu_freq_hz_ms_);
    const uint64_t cnt_temp3 = cnt_temp2 - static_cast<uint64_t>(sys_time_.ms) * cpu_freq_hz_ms_;
    sys_time_.us = static_cast<uint16_t>(cnt_temp3 / cpu_freq_hz_us_);
}

float Dwt::getTimelineS() noexcept {
    sysTimeUpdate();

    return static_cast<float>(sys_time_.s) +
           static_cast<float>(sys_time_.ms) * 0.001f +
           static_cast<float>(sys_time_.us) * 0.000001f;
}

float Dwt::getTimelineMs() noexcept {
    sysTimeUpdate();

    return static_cast<float>(sys_time_.s) * 1000.0f +
           static_cast<float>(sys_time_.ms) +
           static_cast<float>(sys_time_.us) * 0.001f;
}

uint64_t Dwt::getTimelineUs() noexcept {
    sysTimeUpdate();

    return static_cast<uint64_t>(sys_time_.s) * 1000000ULL +
           static_cast<uint64_t>(sys_time_.ms) * 1000ULL +
           static_cast<uint64_t>(sys_time_.us);
}

void Dwt::delay(float delay_s) noexcept {
    const uint32_t tickstart = DWT->CYCCNT;
    const float wait_cycles = delay_s * static_cast<float>(cpu_freq_hz_);

    while (static_cast<float>(DWT->CYCCNT - tickstart) < wait_cycles) {
    }
}

} // namespace bsp

extern "C" {

void DWT_Init(uint32_t CPU_Freq_mHz) { bsp::Dwt::init(CPU_Freq_mHz); }

float DWT_GetDeltaT(uint32_t *cnt_last) { return bsp::Dwt::getDeltaT(cnt_last); }

double DWT_GetDeltaT64(uint32_t *cnt_last) { return bsp::Dwt::getDeltaT64(cnt_last); }

void DWT_SysTimeUpdate(void) { bsp::Dwt::sysTimeUpdate(); }

float DWT_GetTimeline_s(void) { return bsp::Dwt::getTimelineS(); }

float DWT_GetTimeline_ms(void) { return bsp::Dwt::getTimelineMs(); }

uint64_t DWT_GetTimeline_us(void) { return bsp::Dwt::getTimelineUs(); }

void DWT_Delay(float Delay) { bsp::Dwt::delay(Delay); }

} // extern "C"
