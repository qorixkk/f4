# bsp_dwt

DWT（Data Watchpoint and Trace）是 Cortex-M 内核自带的调试跟踪单元，其内部的 32 位 `CYCCNT` 寄存器随 CPU 时钟逐周期递增，可提供纳秒/微秒级的高精度计时与延时能力。

## 文件组成

- `bsp/dwt/bsp_dwt.h`：C/C++20 双兼容头文件（提供 `extern "C"` 接口与 `bsp::Dwt` 静态类）。
- `bsp/dwt/bsp_dwt.cpp`：`bsp::Dwt` 实现及 C 接口桥接函数。

## 设计说明

- `bsp::Dwt` 为纯静态工具类（`Dwt() = delete`），无动态内存分配，通过内部静态成员维护 32 位 `CYCCNT` 溢出圈数 `cyccnt_round_count_` 与 64 位扩展计数值 `cyccnt64_`，防止约 25.5 秒（168 MHz 下）后计数回绕导致时间轴跳变。
- `bsp::init()` 已在启动阶段默认调用 `bsp::Dwt::init(168u)`（C 板主频 168 MHz；若使用 A 板 180 MHz 需对应调整参数）。

## 接口定义

### C++20 接口（`namespace bsp`）

```cpp
namespace bsp {

class Dwt {
public:
    using Time = DWT_Time_t; // { uint32_t s; uint16_t ms; uint16_t us; }

    Dwt() = delete;

    static void init(uint32_t cpu_freq_mhz) noexcept;
    static float getDeltaT(uint32_t *cnt_last) noexcept;
    static double getDeltaT64(uint32_t *cnt_last) noexcept;
    static float getTimelineS() noexcept;
    static float getTimelineMs() noexcept;
    static uint64_t getTimelineUs() noexcept;
    static void delay(float delay_s) noexcept;
    static void sysTimeUpdate() noexcept;
    static Time getSysTime() noexcept;
};

} // namespace bsp
```

### 兼容 C 接口与宏

- `DWT_Init(uint32_t CPU_Freq_mHz)`
- `DWT_GetDeltaT(uint32_t *cnt_last)` / `DWT_GetDeltaT64(uint32_t *cnt_last)`
- `DWT_GetTimeline_s()` / `DWT_GetTimeline_ms()` / `DWT_GetTimeline_us()`
- `DWT_Delay(float Delay)`
- `DWT_SysTimeUpdate()`
- `TIME_ELAPSE(dt, code)`：测量代码段执行时间（秒），写入 `dt` 并通过 `LOGINFO` 打印到 RTT 终端。

## C++20 使用示例

### 1. 计算两次调用的时间间隔（如 PID / INS 积分步长）

```cpp
#include "bsp_dwt.h"

static uint32_t dwt_cnt = 0;

void ControlLoop() {
    const float dt = bsp::Dwt::getDeltaT(&dwt_cnt); // 单位：秒
    // 使用 dt 更新控制算法...
}
```

### 2. 测量代码段执行耗时

```cpp
#include "bsp_dwt.h"

void ProfileWork() {
    const float t_start = bsp::Dwt::getTimelineMs();
    // 待测代码...
    const float elapsed_ms = bsp::Dwt::getTimelineMs() - t_start;
}
```

或使用便捷宏 `TIME_ELAPSE`：

```cpp
static float my_func_dt = 0.0f;
TIME_ELAPSE(my_func_dt,
            Function1(vara);
            Function2(some, var);
            Function3(your, param););
```

### 3. 临界区安全阻塞延时

```cpp
// 禁止在 __disable_irq() 与 __enable_irq() 之间使用 HAL_Delay()
// 应使用 bsp::Dwt::delay()（单位：秒）
bsp::Dwt::delay(0.0005f); // 延时 500 us
```

## 注意事项

- 若系统长时间未调用任何 `getTimeline*()` 或 `getDeltaT*()` 接口（超过 32 位 `CYCCNT` 单个回绕周期，168 MHz 约 25.5 s），需定期手动调用 `bsp::Dwt::sysTimeUpdate()` 以防溢出漏计。
- `bsp::Dwt::delay()` 为忙等延时，不依赖 SysTick 中断，可在关中断或临界区内安全使用；但长时间延时在 RTOS 任务中仍应使用 `osDelay()` / `vTaskDelay()` 以释放 CPU。
