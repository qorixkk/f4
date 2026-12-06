/**
 ******************************************************************************
 * @file    bsp_dwt.cpp
 * @author  Wang Hongxi
 * @author  modified by Neo with annotation
 * @version V1.2.0
 * @date    2022/3/8
 * @brief   基于 Cortex-M DWT（数据观察点与跟踪单元）的高精度计时、时间轴与微秒级延时实现。
 ******************************************************************************
 */

#include "bsp_dwt.h"

#include <cstdint>

namespace bsp {

/// 系统运行时间（秒/毫秒/微秒拆分结构体）
Dwt::Time Dwt::sys_time_{};
/// CPU 主频（Hz）
uint32_t Dwt::cpu_freq_hz_ = 0;
/// 每毫秒对应的 CPU 周期数
uint32_t Dwt::cpu_freq_hz_ms_ = 0;
/// 每微秒对应的 CPU 周期数
uint32_t Dwt::cpu_freq_hz_us_ = 0;
/// 32 位 CYCCNT 计数器溢出回绕次数
uint32_t Dwt::cyccnt_round_count_ = 0;
/// 上一次采样记录的 CYCCNT 计数值
uint32_t Dwt::cyccnt_last_ = 0;
/// 扩展后的 64 位累计 CPU 周期计数
uint64_t Dwt::cyccnt64_ = 0;

/**
 * @brief 检测 32 位 DWT->CYCCNT 寄存器是否发生溢出回绕并累加回绕计数。
 */
void Dwt::cntUpdate() noexcept {
    // 简易非重入锁标志，防止中断与主循环并发更新回绕计数导致重复累加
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

/**
 * @brief 初始化并使能 Cortex-M 内核 DWT 周期计数器。
 * @param cpu_freq_mhz CPU 主频（单位：MHz）。
 */
void Dwt::init(uint32_t cpu_freq_mhz) noexcept {
    // 使能 CoreDebug 跟踪与调试模块（TRCENA 位），否则 DWT 寄存器无法工作
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    // 清零 32 位周期计数器 CYCCNT
    DWT->CYCCNT = 0u;

    // 置位 DWT->CTRL 的 CYCCNTENA，开始按 CPU 主频递增计数
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    cpu_freq_hz_ = cpu_freq_mhz * 1000000u;
    cpu_freq_hz_ms_ = cpu_freq_hz_ / 1000u;
    cpu_freq_hz_us_ = cpu_freq_hz_ / 1000000u;
    cyccnt_round_count_ = 0u;

    cntUpdate();
}

/**
 * @brief 计算距上次记录的 CYCCNT 的时间间隔（单精度秒）并更新记录值。
 * @param cnt_last 指向调用者维护的上次 CYCCNT 计数值指针。
 * @return 时间间隔（单位：s）。
 */
float Dwt::getDeltaT(uint32_t *cnt_last) noexcept {
    const volatile uint32_t cnt_now = DWT->CYCCNT;
    // 利用 32 位无符号减法的模运算特性，天然兼容单次回绕
    const float dt = static_cast<float>(static_cast<uint32_t>(cnt_now - *cnt_last)) /
                     static_cast<float>(cpu_freq_hz_);
    *cnt_last = cnt_now;

    cntUpdate();

    return dt;
}

/**
 * @brief 计算距上次记录的 CYCCNT 的时间间隔（双精度秒）并更新记录值。
 * @param cnt_last 指向调用者维护的上次 CYCCNT 计数值指针。
 * @return 时间间隔（单位：s）。
 */
double Dwt::getDeltaT64(uint32_t *cnt_last) noexcept {
    const volatile uint32_t cnt_now = DWT->CYCCNT;
    const double dt = static_cast<double>(static_cast<uint32_t>(cnt_now - *cnt_last)) /
                      static_cast<double>(cpu_freq_hz_);
    *cnt_last = cnt_now;

    cntUpdate();

    return dt;
}

/**
 * @brief 更新 64 位累计周期数，并将其拆分为系统时间（秒、毫秒、微秒）。
 */
void Dwt::sysTimeUpdate() noexcept {
    const volatile uint32_t cnt_now = DWT->CYCCNT;

    cntUpdate();

    // 将回绕次数与当前 32 位计数值合成 64 位总周期数
    cyccnt64_ = static_cast<uint64_t>(cyccnt_round_count_) * static_cast<uint64_t>(UINT32_MAX) +
                static_cast<uint64_t>(cnt_now);
    const uint64_t cnt_temp1 = cyccnt64_ / cpu_freq_hz_;
    const uint64_t cnt_temp2 = cyccnt64_ - cnt_temp1 * cpu_freq_hz_;
    sys_time_.s = static_cast<uint32_t>(cnt_temp1);
    sys_time_.ms = static_cast<uint16_t>(cnt_temp2 / cpu_freq_hz_ms_);
    const uint64_t cnt_temp3 = cnt_temp2 - static_cast<uint64_t>(sys_time_.ms) * cpu_freq_hz_ms_;
    sys_time_.us = static_cast<uint16_t>(cnt_temp3 / cpu_freq_hz_us_);
}

/**
 * @brief 获取自 DWT 初始化以来的系统时间轴（单位：秒）。
 * @return 当前时间轴（s）。
 */
float Dwt::getTimelineS() noexcept {
    sysTimeUpdate();

    return static_cast<float>(sys_time_.s) +
           static_cast<float>(sys_time_.ms) * 0.001f +
           static_cast<float>(sys_time_.us) * 0.000001f;
}

/**
 * @brief 获取自 DWT 初始化以来的系统时间轴（单位：毫秒）。
 * @return 当前时间轴（ms）。
 */
float Dwt::getTimelineMs() noexcept {
    sysTimeUpdate();

    return static_cast<float>(sys_time_.s) * 1000.0f +
           static_cast<float>(sys_time_.ms) +
           static_cast<float>(sys_time_.us) * 0.001f;
}

/**
 * @brief 获取自 DWT 初始化以来的系统时间轴（单位：微秒）。
 * @return 当前时间轴（us）。
 */
uint64_t Dwt::getTimelineUs() noexcept {
    sysTimeUpdate();

    return static_cast<uint64_t>(sys_time_.s) * 1000000ULL +
           static_cast<uint64_t>(sys_time_.ms) * 1000ULL +
           static_cast<uint64_t>(sys_time_.us);
}

/**
 * @brief 基于 DWT->CYCCNT 的高精度忙等待延时。
 * @param delay_s 延时时长（单位：秒）。
 */
void Dwt::delay(float delay_s) noexcept {
    const uint32_t tickstart = DWT->CYCCNT;
    const float wait_cycles = delay_s * static_cast<float>(cpu_freq_hz_);

    // 忙等直至经过的 CPU 周期数达到目标值
    while (static_cast<float>(DWT->CYCCNT - tickstart) < wait_cycles) {
    }
}

} // namespace bsp

extern "C" {

/** @brief C 语言桥接接口：初始化 DWT 计时器。 */
void DWT_Init(uint32_t CPU_Freq_mHz) { bsp::Dwt::init(CPU_Freq_mHz); }

/** @brief C 语言桥接接口：获取单精度时间间隔（s）。 */
float DWT_GetDeltaT(uint32_t *cnt_last) { return bsp::Dwt::getDeltaT(cnt_last); }

/** @brief C 语言桥接接口：获取双精度时间间隔（s）。 */
double DWT_GetDeltaT64(uint32_t *cnt_last) { return bsp::Dwt::getDeltaT64(cnt_last); }

/** @brief C 语言桥接接口：刷新系统时间结构体。 */
void DWT_SysTimeUpdate(void) { bsp::Dwt::sysTimeUpdate(); }

/** @brief C 语言桥接接口：获取系统时间轴（s）。 */
float DWT_GetTimeline_s(void) { return bsp::Dwt::getTimelineS(); }

/** @brief C 语言桥接接口：获取系统时间轴（ms）。 */
float DWT_GetTimeline_ms(void) { return bsp::Dwt::getTimelineMs(); }

/** @brief C 语言桥接接口：获取系统时间轴（us）。 */
uint64_t DWT_GetTimeline_us(void) { return bsp::Dwt::getTimelineUs(); }

/** @brief C 语言桥接接口：高精度忙等待延时（s）。 */
void DWT_Delay(float Delay) { bsp::Dwt::delay(Delay); }

} // extern "C"
