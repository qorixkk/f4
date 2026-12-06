# bsp_log

`bsp_log` 是基于 SEGGER RTT 实现的高速零阻塞日志打印模块，支持 C 与 C++20 双接口调用。

## 文件组成

- `bsp/log/bsp_log.h`：C/C++20 双兼容头文件（提供 `extern "C"` 接口、分级日志宏以及 `namespace bsp::log` C++20 函数）。
- `bsp/log/bsp_log.cpp`：RTT 初始化、格式化输出、颜色前缀与浮点转字符串实现。

## 接口说明

### 1. C++20 接口（`namespace bsp::log`）

```cpp
namespace bsp::log {

inline constexpr unsigned kBufferIndex = BUFFER_INDEX; // 默认 0

inline void init();                              // 调用 BSPLogInit() -> SEGGER_RTT_Init()
inline void clear();                             // 清空 RTT 终端
inline void floatToStr(char *str, float value);  // 将 float 转为字符串（保留 3 位小数）

int print(const char *fmt, ...);                 // 无前缀/无颜色格式化输出
int info(const char *fmt, ...);                  // 亮绿色 "I:" 级别日志
int warning(const char *fmt, ...);               // 亮黄色 "W:" 级别日志
int error(const char *fmt, ...);                 // 亮红色 "E:" 级别日志

} // namespace bsp::log
```

### 2. 兼容 C 接口与宏

- 初始化：`BSPLogInit()`（`bsp::init()` 启动时已自动调用 `bsp::log::init()`）。
- 宏接口：
  - `LOGINFO(format, ...)`：亮绿色信息日志（`I:`）
  - `LOGWARNING(format, ...)`：亮黄色警告日志（`W:`）
  - `LOGERROR(format, ...)`：亮红色错误日志（`E:`）
  - `LOG(format, ...)`：无颜色日志
  - `LOG_CLEAR()`：清屏
- 函数接口：
  - `int PrintLog(const char *fmt, ...)`
  - `void Float2Str(char *str, float va)`

> **Release 关闭日志**：在构建配置（Makefile / CMake）中定义宏 `DISABLE_LOG_SYSTEM=1` 即可关闭 `LOGINFO` / `LOGWARNING` / `LOGERROR` 宏以及 `bsp::log::info` / `warning` / `error` 的输出，降低上车运行开销。

## C++20 使用示例

```cpp
#include "bsp_log.h"

void ReportMotorStatus(int id, int err_code, float current_feedback) {
    bsp::log::info("Motor %d online", id);
    bsp::log::warning("Motor %d warning, code=%d", id, err_code);

    // 注意：SEGGER RTT 不支持直接使用 %f 格式化浮点数，需先转换为字符串
    char str_buff[32]{};
    bsp::log::floatToStr(str_buff, current_feedback);
    bsp::log::print("Motor %d current = %s A\r\n", id, str_buff);
}
```

使用传统宏（同样适用于 C++ 与 C 文件）：

```cpp
LOGINFO("System ready, tick=%lu", HAL_GetTick());
LOGERROR("Sensor timeout!");
```

## 调试器与 RTT 查看说明

- **若想启用 RTT，必须通过 `launch.json` 的 `debug-jlink` 启动调试（不论使用什么调试器）。** 按照《VSCode + Ozone 环境配置》完成配置后的 CMSIS-DAP 和 DAPLink 也可以支持 J-Link 全家桶。
- 若使用 CMSIS-DAP 或 DAPLink，**请在 J-Link 调试任务启动之后再打开 `log` 任务**（均在 `.vscode/tasks.json` 中，可查看注释），否则可能出现 RTT Viewer 无法连接客户端的情况。
- 在 Ozone 中查看日志输出时，直接打开 Console 和 Terminal 调试窗口即可看到日志。
  > 由于 Ozone 版本原因，部分版本可能出现日志不换行或无颜色显示的现象。

## 注意事项

- SEGGER RTT 的 `SEGGER_RTT_vprintf` **不支持 `%f` 浮点格式化**，打印浮点数时务必先用 `bsp::log::floatToStr()`（或 `Float2Str()`）转换为字符串，再以 `%s` 打印。
- `floatToStr()` 会将浮点数拆分为整数部分与 3 位小数部分写入缓冲区，请确保目标 `char` 数组容量充足（推荐 ≥ 16 字节）。
