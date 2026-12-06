/**
 * @file bsp_log.cpp
 * @brief BSP 层日志输出实现，基于 SEGGER RTT 提供 C/C++ 分级彩色日志与浮点转字符串辅助函数。
 */

#include "bsp_log.h"

#include <cstdarg>
#include <cstdio>
#include <cstdlib>

extern "C" {

/**
 * @brief 初始化 SEGGER RTT 日志通道。
 */
void BSPLogInit(void) {
    SEGGER_RTT_Init();
}

/**
 * @brief C 语言日志格式化输出接口（直接写入默认 RTT 上行缓冲区）。
 * @param fmt printf 风格格式字符串。
 * @return 实际写入的字符数。
 */
int PrintLog(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    const int n = SEGGER_RTT_vprintf(BUFFER_INDEX, fmt, &args);
    va_end(args);
    return n;
}

/**
 * @brief 将单精度浮点数格式化为保留 3 位小数精度的十进制字符串（兼容无浮点 printf 的精简 RTT）。
 * @param str 目标输出字符串缓冲区指针。
 * @param va 待转换的浮点数值。
 */
void Float2Str(char *str, float va) {
    // 单独记录符号位，避免数值位于 (-1.0, 0) 区间时整数部分为 0 导致丢失负号
    const bool is_neg = va < 0.0f;
    int head = static_cast<int>(va);
    int point = static_cast<int>((va - static_cast<float>(head)) * 1000.0f);
    head = std::abs(head);
    point = std::abs(point);
    if (is_neg) {
        std::sprintf(str, "-%d.%d", head, point);
    } else {
        std::sprintf(str, "%d.%d", head, point);
    }
}

} // extern "C"

namespace bsp::log {

namespace {

/**
 * @brief 向 RTT 输出带 ANSI 颜色控制符与等级前缀的格式化日志，并在行尾重置颜色。
 * @param color RTT ANSI 颜色转义序列。
 * @param prefix 日志等级前缀（如 "I:" / "W:" / "E:"）。
 * @param fmt printf 风格格式字符串。
 * @param args 可变参数列表指针。
 * @return 累计写入的字符数。
 */
int logWithPrefix(const char *color, const char *prefix, const char *fmt, va_list *args) {
    int n = 0;
    n += static_cast<int>(SEGGER_RTT_WriteString(kBufferIndex, "  "));
    n += static_cast<int>(SEGGER_RTT_WriteString(kBufferIndex, color));
    n += static_cast<int>(SEGGER_RTT_WriteString(kBufferIndex, prefix));
    n += SEGGER_RTT_vprintf(kBufferIndex, fmt, args);
    n += static_cast<int>(SEGGER_RTT_WriteString(kBufferIndex, "\r\n" RTT_CTRL_RESET));
    return n;
}

} // namespace

/**
 * @brief 原始格式化输出到 RTT 通道（不附加颜色与换行）。
 * @param fmt printf 风格格式字符串。
 * @return 实际写入的字符数。
 */
int print(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    const int n = SEGGER_RTT_vprintf(kBufferIndex, fmt, &args);
    va_end(args);
    return n;
}

/**
 * @brief 输出亮绿色信息级（Info）日志。
 * @param fmt printf 风格格式字符串。
 * @return 实际写入的字符数；当禁用日志系统时返回 0。
 */
int info(const char *fmt, ...) {
#if defined(DISABLE_LOG_SYSTEM) && DISABLE_LOG_SYSTEM
    (void)fmt;
    return 0;
#else
    va_list args;
    va_start(args, fmt);
    const int n = logWithPrefix(RTT_CTRL_TEXT_BRIGHT_GREEN, "I:", fmt, &args);
    va_end(args);
    return n;
#endif
}

/**
 * @brief 输出亮黄色警告级（Warning）日志。
 * @param fmt printf 风格格式字符串。
 * @return 实际写入的字符数；当禁用日志系统时返回 0。
 */
int warning(const char *fmt, ...) {
#if defined(DISABLE_LOG_SYSTEM) && DISABLE_LOG_SYSTEM
    (void)fmt;
    return 0;
#else
    va_list args;
    va_start(args, fmt);
    const int n = logWithPrefix(RTT_CTRL_TEXT_BRIGHT_YELLOW, "W:", fmt, &args);
    va_end(args);
    return n;
#endif
}

/**
 * @brief 输出亮红色错误级（Error）日志。
 * @param fmt printf 风格格式字符串。
 * @return 实际写入的字符数；当禁用日志系统时返回 0。
 */
int error(const char *fmt, ...) {
#if defined(DISABLE_LOG_SYSTEM) && DISABLE_LOG_SYSTEM
    (void)fmt;
    return 0;
#else
    va_list args;
    va_start(args, fmt);
    const int n = logWithPrefix(RTT_CTRL_TEXT_BRIGHT_RED, "E:", fmt, &args);
    va_end(args);
    return n;
#endif
}

} // namespace bsp::log
