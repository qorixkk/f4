#include "bsp_tools.hpp"

namespace bsp {

uint8_t CallbackTask::sig_idx_ = 0u;
std::array<osThreadId, CallbackTask::kMaxSignalCount> CallbackTask::thread_ids_{};
std::array<CallbackTask::TaskInfo, CallbackTask::kMaxSignalCount> CallbackTask::task_infos_{};

[[noreturn]] void CallbackTask::taskEntry(void const *arg) {
    const auto *info = static_cast<const TaskInfo *>(arg);
    const Callback cbk_func = info->callback;
    void const *ins = info->instance;
    const uint32_t sig = info->signal;

    for (;;) {
        cbk_func(ins);
        osSignalWait(static_cast<int32_t>(sig), osWaitForever);
    }
}

uint32_t CallbackTask::create(const char *name,
                              Callback cbk,
                              void *instance,
                              osPriority priority,
                              uint32_t stack_size) {
    if (sig_idx_ >= kMaxSignalCount) {
        while (true) {
            LOGERROR("[rtos:cbk_register] CallbackTask::create: sig_idx >= kMaxSignalCount");
        }
    }

    auto &info = task_infos_[sig_idx_];
    info.callback = cbk;
    info.signal = 1u << sig_idx_;
    info.instance = instance;

    osThreadDef_t thread_def{};
    thread_def.name = const_cast<char *>(name);
    thread_def.pthread = &CallbackTask::taskEntry;
    thread_def.tpriority = priority;
    thread_def.instances = 0u;
    thread_def.stacksize = stack_size;

    thread_ids_[sig_idx_] = osThreadCreate(&thread_def, static_cast<void *>(&info));

    return task_infos_[sig_idx_++].signal;
}

osThreadId CallbackTask::threadId(uint8_t index) noexcept {
    if (index >= sig_idx_) {
        return nullptr;
    }
    return thread_ids_[index];
}

} // namespace bsp
