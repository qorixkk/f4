/**
 * @file daemon.cpp
 * @brief 软件看门狗（守护）模块实现，用于外设与通信链路的离线检测及超时恢复
 */
#include "daemon.hpp"

namespace mod {

std::array<Daemon *, Daemon::kMaxCount> Daemon::s_instances_{};
std::size_t Daemon::s_count_ = 0;
std::array<Daemon, Daemon::kMaxCount> Daemon::s_pool_{};
std::size_t Daemon::s_pool_used_ = 0;

/**
 * @brief 初始化守护实例的重载计数、初始计数与离线回调，并注册到全局轮询列表
 */
bool Daemon::init(const Config &config)
{
    owner_ = config.owner;
    // 未显式配置 reload_count 时默认使用 100 个守护周期
    reload_count_ = (config.reload_count == 0) ? 100 : config.reload_count;
    callback_ = config.callback;
    temp_count_ = (config.init_count == 0) ? reload_count_ : config.init_count;

    if (!registered_)
    {
        if (s_count_ >= kMaxCount)
        {
            return false;
        }
        s_instances_[s_count_++] = this;
        registered_ = true;
    }
    return true;
}

/**
 * @brief 从静态对象池分配并初始化一个 Daemon 实例
 */
Daemon *Daemon::registerInstance(const Config &config)
{
    if (s_pool_used_ >= kMaxCount)
    {
        return nullptr;
    }
    Daemon *inst = &s_pool_[s_pool_used_++];
    if (!inst->init(config))
    {
        return nullptr;
    }
    return inst;
}

/**
 * @brief 守护模块周期调度任务，递减各实例计数并在归零时触发离线回调
 */
void Daemon::task()
{
    for (std::size_t i = 0; i < s_count_; ++i)
    {
        Daemon *dins = s_instances_[i];
        if (dins == nullptr)
        {
            continue;
        }
        if (dins->temp_count_ > 0)
        {
            dins->temp_count_ = static_cast<uint16_t>(dins->temp_count_ - 1);
        }
        else if (dins->callback_ != nullptr)
        {
            // 计数归零说明对应模块在超时时间内未喂狗，执行离线恢复/告警回调
            dins->callback_(dins->owner_);
        }
    }
}

} // namespace mod
