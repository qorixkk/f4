# Buzzer（蜂鸣器报警模块）

`modules/alarm/buzzer.hpp` / `buzzer.cpp` 提供基于 PWM 的多级优先级蜂鸣器报警管理，定义在 `namespace mod` 下的 `mod::Buzzer` 类中。

## 核心类型与接口

- **命名空间**：`mod`
- **头文件**：`#include "buzzer.hpp"`
- **最大报警实例数**：`mod::Buzzer::kMaxDeviceCount`（默认为 `5`）
- **预定义音阶频率常量**：`kDoFreq` (523 Hz)、`kReFreq` (587 Hz)、`kMiFreq` (659 Hz)、`kFaFreq` (698 Hz)、`kSoFreq` (784 Hz)、`kLaFreq` (880 Hz)、`kSiFreq` (988 Hz)

### 枚举与配置

| 类型 | 说明 |
|---|---|
| `mod::Buzzer::Octave` | 音阶枚举：`Octave1` ~ `Octave8` |
| `mod::Buzzer::AlarmLevel` | 报警优先级：`High`、`AboveMedium`、`Medium`、`BelowMedium`、`Low`（同一时刻仅响应最高优先级） |
| `mod::Buzzer::AlarmState` | 报警状态：`Off`、`On` |
| `mod::Buzzer::AlarmConfig` | 注册配置：`alarm_level`、`octave`、`loudness`（响度 / 占空比） |

### 主要方法

```cpp
// 系统初始化与周期任务
static void mod::Buzzer::init();
static void mod::Buzzer::task();

// 从内部静态池注册一个报警器实例
static mod::Buzzer::Alarm *mod::Buzzer::registerAlarm(const AlarmConfig &config);

// Alarm 实例控制与查询
void mod::Buzzer::Alarm::setStatus(AlarmState state) noexcept;
AlarmState mod::Buzzer::Alarm::status() const noexcept;
AlarmLevel mod::Buzzer::Alarm::level() const noexcept;
Octave mod::Buzzer::Alarm::octave() const noexcept;
float mod::Buzzer::Alarm::loudness() const noexcept;
```

## 使用范例（C++20）

```cpp
#include "buzzer.hpp"

// 1. 系统初始化时初始化蜂鸣器底层 PWM
mod::Buzzer::init();

// 2. 注册一个报警实例
mod::Buzzer::AlarmConfig cfg{
    .alarm_level = mod::Buzzer::AlarmLevel::High, // 设置警报等级，高等级优先响应
    .octave      = mod::Buzzer::Octave::Octave1,  // 设置音阶
    .loudness    = 0.4f,                          // 设置响度
};
mod::Buzzer::Alarm *alarm = mod::Buzzer::registerAlarm(cfg);

// 3. 在业务逻辑中开启/关闭报警
if (alarm != nullptr) {
    alarm->setStatus(mod::Buzzer::AlarmState::On);
    // ...
    alarm->setStatus(mod::Buzzer::AlarmState::Off);
}

// 4. 在 RTOS 守护/外设任务中周期调用
mod::Buzzer::task();
```

> `@todo`：将音阶改为可供选择的搭配，如 `Do Re Mi Fa So La Si` 自由组合，支持通过字符串播放旋律。
