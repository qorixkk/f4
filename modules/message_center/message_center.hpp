#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief 类型安全、零堆分配的轻量级发布-订阅话题（单元素最新值覆盖队列）
 * @tparam T   消息结构体类型
 * @tparam Tag 同类型多话题时的区分标签（默认 void）
 */
template <typename T, typename Tag = void>
class Topic {
public:
    static constexpr std::size_t kMaxSubscribers = 8;

    class Subscriber {
    public:
        Subscriber() = default;

        /** @brief 获取最新消息，若有新消息写入 out 并返回 true，否则返回 false */
        bool pop(T &out)
        {
            if (!has_new_)
            {
                return false;
            }
            out = data_;
            has_new_ = false;
            return true;
        }

        bool hasNew() const noexcept { return has_new_; }

    private:
        friend class Topic<T, Tag>;

        void push(const T &msg)
        {
            data_ = msg;
            has_new_ = true;
        }

        T data_{};
        volatile bool has_new_ = false;
    };

    class Publisher {
    public:
        Publisher() = default;

        /** @brief 向所有已订阅者推送消息，返回成功推送的订阅者数量 */
        std::size_t publish(const T &msg) const
        {
            return (topic_ != nullptr) ? topic_->publish(msg) : 0;
        }

    private:
        friend class Topic<T, Tag>;
        explicit Publisher(Topic *topic) : topic_(topic) {}
        Topic *topic_ = nullptr;
    };

    static Topic &instance()
    {
        static Topic topic;
        return topic;
    }

    Publisher createPublisher() { return Publisher(this); }

    Subscriber *createSubscriber()
    {
        if (sub_count_ >= kMaxSubscribers)
        {
            return nullptr;
        }
        return &subscribers_[sub_count_++];
    }

    std::size_t publish(const T &msg)
    {
        for (std::size_t i = 0; i < sub_count_; ++i)
        {
            subscribers_[i].push(msg);
        }
        return sub_count_;
    }

private:
    Topic() = default;
    std::array<Subscriber, kMaxSubscribers> subscribers_{};
    std::size_t sub_count_ = 0;
};

} // namespace mod
