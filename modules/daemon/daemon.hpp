#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

class Daemon {
public:
    static constexpr std::size_t kMaxCount = 64;
    using OfflineCallback = void (*)(void *);

    struct Config {
        uint16_t reload_count = 100;
        uint16_t init_count = 0;
        OfflineCallback callback = nullptr;
        void *owner = nullptr;
    };

    Daemon() = default;
    Daemon(const Daemon &) = delete;
    Daemon &operator=(const Daemon &) = delete;

    /** @brief 初始化并注册当前对象到守护列表（零动态内存分配） */
    bool init(const Config &config);

    /** @brief 从静态池分配并注册一个 Daemon 实例 */
    static Daemon *registerInstance(const Config &config);

    /** @brief 喂狗，重置超时计数 */
    void reload() noexcept { temp_count_ = reload_count_; }

    /** @brief 查询模块是否在线 */
    bool isOnline() const noexcept { return temp_count_ > 0; }

    void *owner() const noexcept { return owner_; }

    /** @brief RTOS 守护任务周期调用，递减所有实例计数并在超时时触发回调 */
    static void task();

private:
    uint16_t reload_count_ = 100;
    OfflineCallback callback_ = nullptr;
    volatile uint16_t temp_count_ = 0;
    void *owner_ = nullptr;
    bool registered_ = false;

    static std::array<Daemon *, kMaxCount> s_instances_;
    static std::size_t s_count_;
    static std::array<Daemon, kMaxCount> s_pool_;
    static std::size_t s_pool_used_;
};

} // namespace mod
