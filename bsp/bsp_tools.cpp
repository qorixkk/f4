/**
 * @file bsp_tools.cpp
 * @brief BSP 层通用工具实现，提供基于 CMSIS-RTOS 信号机制的回调任务注册与调度封装。
 */

#include "bsp_tools.hpp"

namespace bsp {

/// 已分配的信号位索引（同时表示已创建的回调任务数量）
uint8_t CallbackTask::sig_idx_ = 0u;
/// 回调任务线程句柄表
std::array<osThreadId, CallbackTask::kMaxSignalCount> CallbackTask::thread_ids_{};
/// 回调任务元信息表（回调函数、所属实例指针及唤醒信号掩码）
std::array<CallbackTask::TaskInfo, CallbackTask::kMaxSignalCount> CallbackTask::task_infos_{};

/**
 * @brief 回调任务的统一 RTOS 线程入口函数。
 * @param arg 指向对应 TaskInfo 结构体的只读指针。
 */
[[noreturn]] void CallbackTask::taskEntry(void const *arg) {
    const auto *info = static_cast<const TaskInfo *>(arg);
    const Callback cbk_func = info->callback;
    void const *ins = info->instance;
    const uint32_t sig = info->signal;

    for (;;) {
        // 先执行一次用户回调，随后阻塞等待对应的 RTOS 线程信号触发下一次执行
        cbk_func(ins);
        osSignalWait(static_cast<int32_t>(sig), osWaitForever);
    }
}

/**
 * @brief 创建一个受信号驱动的回调任务线程。
 * @param name 线程名称字符串。
 * @param cbk 线程被唤醒后执行的回调函数。
 * @param instance 传递给回调函数的上下文实例指针。
 * @param priority CMSIS-RTOS 线程优先级。
 * @param stack_size 线程栈大小（单位：字）。
 * @return 分配给该任务的独占信号位掩码（1 << index）。
 */
uint32_t CallbackTask::create(const char *name,
                              Callback cbk,
                              void *instance,
                              osPriority priority,
                              uint32_t stack_size) {
    // 信号位数量达到上限时停机告警，防止数组越界与信号位溢出
    if (sig_idx_ >= kMaxSignalCount) {
        while (true) {
            LOGERROR("[rtos:cbk_register] CallbackTask::create: sig_idx >= kMaxSignalCount");
        }
    }

    auto &info = task_infos_[sig_idx_];
    info.callback = cbk;
    // 为每个任务分配独立的单比特信号掩码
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

/**
 * @brief 按注册索引查询已创建回调任务的线程句柄。
 * @param index 任务注册索引（从 0 开始）。
 * @return 对应的 osThreadId；索引越界时返回 nullptr。
 */
osThreadId CallbackTask::threadId(uint8_t index) noexcept {
    if (index >= sig_idx_) {
        return nullptr;
    }
    return thread_ids_[index];
}

} // namespace bsp
