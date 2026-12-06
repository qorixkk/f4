#pragma once

#include "bsp_dwt.h"
#include "bsp_log.h"

namespace bsp {

/**
 * @brief Unified BSP layer initialization entry point.
 *
 * Initializes core BSP components before the RTOS starts (called by RobotInit).
 * Instance-based peripherals (CAN, USART, etc.) initialize upon registration.
 */
inline void init() {
    Dwt::init(168u);
    log::init();
}

} // namespace bsp
