#pragma once

#include <array>
#include <cstdint>

extern "C" {
#include "cmsis_os.h"
}
#include "bsp_log.h"

namespace bsp {

/**
 * @brief Signal-driven RTOS callback task registry.
 *
 * Creates a FreeRTOS thread that executes @p cbk once and then suspends on
 * osSignalWait(sig, osWaitForever) until woken via osSignalSet.
 */
class CallbackTask {
public:
    using Callback = void (*)(void const *);

    static constexpr uint8_t kMaxSignalCount = 32u;
    static constexpr uint32_t kDefaultStackSize = 128u;

    CallbackTask() = delete;

    /**
     * @brief Register and start a callback task.
     * @param name Null-terminated task name
     * @param cbk Callback function executed on each wakeup
     * @param instance Instance pointer passed to @p cbk
     * @param priority CMSIS-RTOS thread priority
     * @param stack_size Stack size in words (default 128)
     * @return Signal bitmask used to wake this task
     */
    static uint32_t create(const char *name,
                           Callback cbk,
                           void *instance,
                           osPriority priority,
                           uint32_t stack_size = kDefaultStackSize);

    static osThreadId threadId(uint8_t index) noexcept;
    static uint8_t count() noexcept { return sig_idx_; }

private:
    struct TaskInfo {
        Callback callback = nullptr;
        uint32_t signal = 0u;
        void *instance = nullptr;
    };

    [[noreturn]] static void taskEntry(void const *arg);

    static uint8_t sig_idx_;
    static std::array<osThreadId, kMaxSignalCount> thread_ids_;
    static std::array<TaskInfo, kMaxSignalCount> task_infos_;
};

} // namespace bsp
