# Message Center（类型安全发布-订阅中心）

`modules/message_center/message_center.hpp` 是纯头文件实现的轻量级、零堆分配、编译期类型安全的发布-订阅话题中心，定义在 `namespace mod` 下的 `mod::Topic<T, Tag>` 模板类中。

## 总览与设计理念

**核心概念：**

- **发布者（`Publisher`）**：向特定话题推送消息 `T` 的对象，推送时会广播给该话题下的所有已注册订阅者。
- **订阅者（`Subscriber`）**：从特定话题拉取最新消息的对象，内部维护单元素最新值覆盖槽位。
- **话题（`mod::Topic<T, Tag>`）**：以消息结构体类型 `T`（及可选区分标签 `Tag`）作为编译期唯一标识。不同 `application/` 应用之间不再需要互相 `#include`，只需共享公共消息结构体定义并依赖 `message_center.hpp`，即可实现松耦合通信。

相比早期 C 版本基于字符串名称和堆链表的设计，C++20 的 `mod::Topic<T, Tag>` 具有以下优势：

1. **零动态内存分配**：订阅者存储在固定大小 `std::array<Subscriber, kMaxSubscribers>` 中（默认 `kMaxSubscribers = 8`），完全不使用 `malloc`/`new`。
2. **编译期类型安全**：不再需要手写话题字符串和 `sizeof()`，也不需要 `void*` 强转，彻底杜绝话题名拼写错误或消息长度不匹配问题。
3. **无初始化顺序依赖**：通过 Meyer's Singleton `mod::Topic<T, Tag>::instance()` 按需获取话题单例，发布者与订阅者谁先初始化均可正常工作。
4. **同类型多话题区分**：若多个独立话题使用相同的载荷类型（如 `float`），只需提供不同的空标签结构体 `Tag`（如 `mod::Topic<float, struct ChassisSpeedTag>`）。

## 核心接口

- **头文件**：`#include "message_center.hpp"`

```cpp
namespace mod {

template <typename T, typename Tag = void>
class Topic {
public:
    static constexpr std::size_t kMaxSubscribers = 8;

    class Subscriber {
    public:
        bool pop(T &out);            // 若有新消息则拷贝写入 out 并返回 true，否则返回 false
        bool hasNew() const noexcept;
    };

    class Publisher {
    public:
        std::size_t publish(const T &msg) const; // 向所有订阅者推送消息，返回推送数量
    };

    static Topic &instance();
    Publisher createPublisher();
    Subscriber *createSubscriber();
    std::size_t publish(const T &msg);
};

} // namespace mod
```

## 结构示意

![Message Center 结构示意](../../.assets/image-20221201150945052.png)

> 多个 `Publisher` 可向同一个 `mod::Topic<T, Tag>` 推送消息；每个 `Subscriber` 绑定到单个话题，若某应用需要订阅多个话题，创建对应数量的 `Subscriber *` 即可。

## 使用范例（C++20）

```cpp
#include "message_center.hpp"

struct ChassisCmd {
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
};

// 1. 获取同一话题的发布者与订阅者（顺序无关）
auto &topic = mod::Topic<ChassisCmd>::instance();
auto pub    = topic.createPublisher();
auto *sub1  = topic.createSubscriber();
auto *sub2  = topic.createSubscriber();

// 2. 发布消息
ChassisCmd cmd{.vx = 1.5f, .vy = 0.0f, .wz = 0.8f};
pub.publish(cmd);

// 3. 订阅者消费消息
ChassisCmd rx1{};
if (sub1 != nullptr && sub1->pop(rx1)) {
    // 处理最新指令 rx1
}

// 4. 若相同载荷类型需要区分不同话题，使用 Tag 标签
struct LeftMotorTag {};
struct RightMotorTag {};
auto left_pub  = mod::Topic<float, LeftMotorTag>::instance().createPublisher();
auto *right_sub = mod::Topic<float, RightMotorTag>::instance().createSubscriber();
```
