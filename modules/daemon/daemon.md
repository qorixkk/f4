# Daemon（离线守护模块）

`modules/daemon/daemon.hpp` / `daemon.cpp` 用于监测各模块与应用的在线/离线状态（类似官方代码中的 `detect_task`），定义在 `namespace mod` 下的 `mod::Daemon` 类中。

## 核心接口

- **头文件**：`#include "daemon.hpp"`
- **最大守护实例数**：`mod::Daemon::kMaxCount`（`64`）
- **回调类型**：`using OfflineCallback = void (*)(void *);`

```cpp
namespace mod {

class Daemon {
public:
    static constexpr std::size_t kMaxCount = 64;
    using OfflineCallback = void (*)(void *);

    struct Config {
        uint16_t reload_count = 100;       // 喂狗重载值
        uint16_t init_count   = 0;         // 初始计数值（为 0 表示上电默认离线，直到首次喂狗）
        OfflineCallback callback = nullptr; // 离线回调函数，无需处理可置 nullptr
        void *owner           = nullptr;   // 拥有者指针（如 this），用于在静态回调中区分实例
    };

    bool init(const Config &config);
    static Daemon *registerInstance(const Config &config);

    void reload() noexcept;
    bool isOnline() const noexcept;
    void *owner() const noexcept;

    static void task();
};

} // namespace mod
```

### 参数说明

- `reload_count`：每次调用 `reload()`（“喂狗”）时写入内部计数器的重载值，应结合 RTOS 守护任务 `mod::Daemon::task()` 的调用频率（参见 `freertos.c` 中守护任务周期，通常为 100 Hz 或 1 kHz）以及目标模块的数据更新频率合理设定。
- `init_count`：上电初始计数值，默认为 `0`（未收到数据时判定为离线）；若希望上电后延迟一段时间再触发离线报警，可设为大于 0 的值。
- `callback`：当计数器递减至 `0` 时触发的离线异常处理回调（如重新初始化外设、触发报警、清零控制量等）。
- `owner`：拥有该 `Daemon` 的模块实例地址（parent pointer 模式），使多个同类实例可以共享同一个静态回调函数并通过 `static_cast<YourClass*>(owner)` 访问各自状态。

## 使用范例（C++20）

### 方式一：作为类成员零分配初始化（推荐）

```cpp
#include "daemon.hpp"

class MySensor {
public:
    void init() {
        mod::Daemon::Config cfg{
            .reload_count = 100,
            .init_count   = 0,
            .callback     = &MySensor::onOffline,
            .owner        = this,
        };
        daemon_.init(cfg);
    }

    void onDataReceived() {
        daemon_.reload(); // 收到数据时喂狗
    }

    bool isOnline() const noexcept {
        return daemon_.isOnline();
    }

private:
    static void onOffline(void *owner) {
        auto *self = static_cast<MySensor *>(owner);
        // 执行离线恢复或报警逻辑
        (void)self;
    }

    mod::Daemon daemon_{};
};
```

### 方式二：从静态池注册

```cpp
mod::Daemon *d = mod::Daemon::registerInstance({
    .reload_count = 50,
    .callback     = nullptr,
    .owner        = nullptr,
});
```

## 周期调度

在 RTOS 守护任务中周期性调用 `mod::Daemon::task()`，该函数会遍历所有已注册的 `Daemon` 实例，递减其内部计数器，并在计数归零时调用对应的 `callback(owner)`。具体实现见 `daemon.cpp`。
