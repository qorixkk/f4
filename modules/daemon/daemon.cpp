#include "daemon.hpp"

namespace mod {

std::array<Daemon *, Daemon::kMaxCount> Daemon::s_instances_{};
std::size_t Daemon::s_count_ = 0;
std::array<Daemon, Daemon::kMaxCount> Daemon::s_pool_{};
std::size_t Daemon::s_pool_used_ = 0;

bool Daemon::init(const Config &config)
{
    owner_ = config.owner;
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
            dins->callback_(dins->owner_);
        }
    }
}

} // namespace mod
