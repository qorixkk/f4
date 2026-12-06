#include "bsp_log.h"

#include <cstdarg>
#include <cstdio>
#include <cstdlib>

extern "C" {

void BSPLogInit(void) {
    SEGGER_RTT_Init();
}

int PrintLog(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    const int n = SEGGER_RTT_vprintf(BUFFER_INDEX, fmt, &args);
    va_end(args);
    return n;
}

void Float2Str(char *str, float va) {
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

int print(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    const int n = SEGGER_RTT_vprintf(kBufferIndex, fmt, &args);
    va_end(args);
    return n;
}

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
