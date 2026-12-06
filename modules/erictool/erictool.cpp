/**
 * @file erictool.cpp
 * @brief 上位机调参/波形工具模块实现（兼容 VOFA+ JustFloat 上行与文本指令下行）
 */
#include "erictool.hpp"

#include "cmsis_gcc.h"

#include <cmath>
#include <cstring>

namespace mod {

namespace {

/**
 * @brief RAII 临界区保护，进入时关中断并插入内存屏障，析构时恢复 PRIMASK
 */
class CriticalGuard {
public:
    /** @brief 进入临界区，保存原 PRIMASK 并屏蔽可屏蔽中断 */
    CriticalGuard() noexcept : primask_(__get_PRIMASK())
    {
        __disable_irq();
        __DMB();
    }

    /** @brief 退出临界区，恢复进入前的中断屏蔽状态 */
    ~CriticalGuard() noexcept
    {
        __DMB();
        __set_PRIMASK(primask_);
    }

    CriticalGuard(const CriticalGuard&)            = delete;
    CriticalGuard& operator=(const CriticalGuard&) = delete;

private:
    uint32_t primask_;
};

} // namespace

EricTool* EricTool::s_usb_active_ = nullptr;
std::array<EricTool, EricTool::kMaxInstances> EricTool::s_pool_{};
uint8_t EricTool::s_pool_used_ = 0;

/**
 * @brief 解析单条文本调参指令，格式为 "<参数名>:<浮点值>#"
 */
bool EricTool::parseOneCmd(const uint8_t* data,
                           uint16_t len,
                           const char* const* names,
                           uint8_t count,
                           int32_t& out_index,
                           float& out_value)
{
    if (data == nullptr || names == nullptr || count == 0U || len == 0U) {
        return false;
    }

    // 扫描冒号分隔符，提取参数名长度
    uint16_t name_len = 0U;
    while (name_len < len && name_len < kMaxNameLen &&
           data[name_len] != static_cast<uint8_t>(':') && data[name_len] != 0U) {
        ++name_len;
    }
    if (name_len == 0U || name_len >= len || name_len >= kMaxNameLen ||
        data[name_len] != static_cast<uint8_t>(':')) {
        return false;
    }

    // 在已注册参数名表中精确匹配
    int32_t matched_index = -1;
    for (uint8_t i = 0U; i < count; ++i) {
        if (names[i] != nullptr && std::strlen(names[i]) == name_len &&
            std::memcmp(data, names[i], name_len) == 0) {
            matched_index = static_cast<int32_t>(i);
            break;
        }
    }
    if (matched_index < 0) {
        return false;
    }

    // 解析可选正负号
    uint16_t cursor = static_cast<uint16_t>(name_len + 1U);
    float sign      = 1.0f;
    if (cursor < len && (data[cursor] == static_cast<uint8_t>('-') ||
                         data[cursor] == static_cast<uint8_t>('+'))) {
        if (data[cursor] == static_cast<uint8_t>('-')) {
            sign = -1.0f;
        }
        ++cursor;
    }

    // 逐字符解析无符号定点数（支持单个小数点），直至遇到终止符 '#'
    float value         = 0.0f;
    float decimal_scale = 1.0f;
    bool has_dot        = false;
    bool has_digit      = false;
    while (cursor < len && data[cursor] != static_cast<uint8_t>('#')) {
        const uint8_t ch = data[cursor++];
        if (ch == static_cast<uint8_t>('.') && !has_dot) {
            has_dot = true;
        } else if (ch >= static_cast<uint8_t>('0') && ch <= static_cast<uint8_t>('9')) {
            has_digit = true;
            if (has_dot) {
                decimal_scale *= 0.1f;
                value += static_cast<float>(ch - static_cast<uint8_t>('0')) * decimal_scale;
            } else {
                value = value * 10.0f + static_cast<float>(ch - static_cast<uint8_t>('0'));
            }
            if (!std::isfinite(value)) {
                return false;
            }
        } else {
            return false;
        }
    }

    if (cursor >= len || data[cursor] != static_cast<uint8_t>('#') || !has_digit) {
        return false;
    }

    const float final_val = sign * value;
    if (!std::isfinite(final_val)) {
        return false;
    }

    out_index = matched_index;
    out_value = final_val;
    return true;
}

/**
 * @brief UART 接收静态回调跳板，将底层串口数据喂给对应 EricTool 实例
 */
void EricTool::uartRxCallback(bsp::UsartDevice* dev)
{
    if (dev == nullptr) {
        return;
    }
    auto* self = static_cast<EricTool*>(dev->owner());
    if (self != nullptr) {
        self->feedRxBytes(dev->rxBuff(), dev->rxLen());
    }
}

/**
 * @brief USB VCP 接收静态回调跳板，将虚拟串口数据喂给当前激活的 USB 实例
 */
void EricTool::usbRxCallback(uint16_t recv_len)
{
    if (s_usb_active_ == nullptr || s_usb_active_->usb_rx_buff_ == nullptr) {
        return;
    }
    s_usb_active_->feedRxBytes(s_usb_active_->usb_rx_buff_, recv_len);
}

/**
 * @brief 从接收字节流中切分并解析多条以 '#' 结尾的调参指令，更新目标变量并触发回调
 */
void EricTool::feedRxBytes(const uint8_t* data, uint16_t len)
{
    if (!initialized_ || data == nullptr || len == 0U ||
        param_count_ == 0U || param_names_ == nullptr) {
        return;
    }

    uint16_t pos = 0U;
    while (pos < len) {
        // 跳过指令间空白与空字符
        while (pos < len && (data[pos] == 0U || data[pos] == static_cast<uint8_t>(' ') ||
                             data[pos] == static_cast<uint8_t>('\r') ||
                             data[pos] == static_cast<uint8_t>('\n') ||
                             data[pos] == static_cast<uint8_t>('\t'))) {
            ++pos;
        }
        if (pos >= len) {
            break;
        }

        // 查找本条指令结束符 '#'
        uint16_t end = pos;
        while (end < len && data[end] != static_cast<uint8_t>('#') && data[end] != 0U) {
            ++end;
        }
        if (end >= len || data[end] != static_cast<uint8_t>('#')) {
            break;
        }

        const uint16_t cmd_len = static_cast<uint16_t>(end - pos + 1U);
        int32_t parsed_index   = -1;
        float parsed_value     = 0.0f;
        if (parseOneCmd(&data[pos], cmd_len, param_names_, param_count_, parsed_index, parsed_value)) {
            {
                // 临界区内原子更新最新参数记录及绑定变量，避免与主循环读取竞争
                CriticalGuard guard;
                last_param_index_ = parsed_index;
                last_param_value_ = parsed_value;
                has_new_param_    = true;
                if (param_ptrs_ != nullptr && param_ptrs_[parsed_index] != nullptr) {
                    *(param_ptrs_[parsed_index]) = parsed_value;
                }
            }

            if (on_param_cb_ != nullptr) {
                on_param_cb_(parsed_index, parsed_value);
            }
        }

        pos = static_cast<uint16_t>(end + 1U);
    }
}

/**
 * @brief 初始化调参工具实例，绑定 UART 或 USB VCP 传输通道
 */
bool EricTool::init(const Config& config)
{
    if (initialized_) {
        return false;
    }
    if (config.param_count > 0U && config.param_names == nullptr) {
        return false;
    }

    if (config.transport == Transport::Uart) {
        if (config.usart_handle == nullptr) {
            return false;
        }
    } else if (config.transport == Transport::Usb) {
        if (s_usb_active_ != nullptr) {
            return false;
        }
    } else {
        return false;
    }

    transport_        = config.transport;
    param_count_      = config.param_count;
    param_names_      = config.param_names;
    param_ptrs_       = config.param_ptrs;
    on_param_cb_      = config.on_param_cb;
    frame_tail_       = (config.frame_tail != 0U) ? config.frame_tail : kDefaultFrameTail;
    channel_count_    = 0;
    channels_.fill(nullptr);
    tx_buff_.fill(0);
    last_param_index_ = -1;
    last_param_value_ = 0.0f;
    has_new_param_    = false;

    if (config.transport == Transport::Uart) {
        usart_tx_mode_ = (config.tx_mode != bsp::UsartDevice::TransferMode::None)
                             ? config.tx_mode
                             : bsp::UsartDevice::TransferMode::Dma;

        uint16_t rx_size = (config.usart_rx_buff_size != 0U) ? config.usart_rx_buff_size : 128U;
        if (rx_size > static_cast<uint16_t>(bsp::UsartDevice::kRxBuffLimit - 1U)) {
            rx_size = static_cast<uint16_t>(bsp::UsartDevice::kRxBuffLimit - 1U);
        }

        initialized_ = true;

        bsp::UsartDevice::Config usart_cfg{};
        usart_cfg.recv_buff_size  = rx_size;
        usart_cfg.usart_handle    = config.usart_handle;
        usart_cfg.device_callback = &EricTool::uartRxCallback;
        usart_cfg.owner           = this;

        if (!usart_.init(usart_cfg)) {
            initialized_ = false;
            return false;
        }
    } else {
        s_usb_active_ = this;
        initialized_  = true;

        bsp::UsbVcp::Config usb_cfg{};
        usb_cfg.tx_cbk = nullptr;
        usb_cfg.rx_cbk = &EricTool::usbRxCallback;
        usb_rx_buff_   = bsp::UsbVcp::init(usb_cfg);
    }

    return true;
}

/**
 * @brief 从静态对象池分配并初始化一个 EricTool 实例
 */
EricTool* EricTool::registerInstance(const Config& config)
{
    if (s_pool_used_ >= kMaxInstances) {
        return nullptr;
    }

    EricTool* inst = &s_pool_[s_pool_used_];
    if (!inst->init(config)) {
        return nullptr;
    }
    ++s_pool_used_;
    return inst;
}

/**
 * @brief 注册需要周期上报的浮点波形通道指针列表
 */
bool EricTool::setChannels(const volatile float* const* channels, uint8_t count)
{
    if (!initialized_ || count > kMaxChannels || (count != 0U && channels == nullptr)) {
        return false;
    }
    for (uint8_t i = 0U; i < count; ++i) {
        if (channels[i] == nullptr) {
            return false;
        }
    }

    CriticalGuard guard;
    for (uint8_t i = 0U; i < count; ++i) {
        channels_[i] = channels[i];
    }
    channel_count_ = count;
    return true;
}

/**
 * @brief 采样所有已注册浮点通道并按 JustFloat 协议（N*float + 4 字节帧尾）发送
 */
bool EricTool::send()
{
    if (!initialized_) {
        return false;
    }

    // 临界区内快照通道指针表，减少关中断时间
    std::array<const volatile float*, kMaxChannels> snapshot{};
    uint8_t count = 0U;
    {
        CriticalGuard guard;
        count = (channel_count_ <= kMaxChannels) ? channel_count_ : kMaxChannels;
        for (uint8_t i = 0U; i < count; ++i) {
            snapshot[i] = channels_[i];
        }
    }

    if (count == 0U) {
        return false;
    }

    if (transport_ == Transport::Uart) {
        if (!usart_.isInitialized()) {
            return false;
        }
        // 非阻塞模式下若上一次 DMA/IT 发送尚未完成，则放弃本次发送以防覆盖缓冲区
        if (usart_tx_mode_ != bsp::UsartDevice::TransferMode::Blocking && !usart_.isReady()) {
            return false;
        }
    }

    // 按小端 IEEE-754 float 顺序拷贝各通道值并追加 4 字节协议帧尾
    for (uint8_t i = 0U; i < count; ++i) {
        const float val = (snapshot[i] != nullptr) ? *snapshot[i] : 0.0f;
        std::memcpy(tx_buff_.data() + static_cast<std::size_t>(i) * sizeof(float), &val, sizeof(float));
    }

    const std::size_t payload_bytes = static_cast<std::size_t>(count) * sizeof(float);
    std::memcpy(tx_buff_.data() + payload_bytes, &frame_tail_, sizeof(frame_tail_));
    const uint16_t frame_len = static_cast<uint16_t>(payload_bytes + sizeof(frame_tail_));

    if (transport_ == Transport::Uart) {
        usart_.send(tx_buff_.data(), frame_len, usart_tx_mode_);
        return true;
    }

    bsp::UsbVcp::transmit(tx_buff_.data(), frame_len);
    return true;
}

/**
 * @brief 弹出最近一次解析成功的参数索引与数值（供轮询式调用）
 */
bool EricTool::popParam(int32_t& out_index, float& out_value)
{
    if (!initialized_) {
        return false;
    }

    CriticalGuard guard;
    if (!has_new_param_) {
        return false;
    }
    out_index      = last_param_index_;
    out_value      = last_param_value_;
    has_new_param_ = false;
    return true;
}

} // namespace mod
