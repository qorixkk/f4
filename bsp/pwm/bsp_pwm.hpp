#pragma once

#include "tim.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace bsp
{

class PwmChannel
{
public:
    static constexpr std::size_t kMaxDevices = 16;

    using Callback = void (*)(PwmChannel *);

    struct Config
    {
        TIM_HandleTypeDef *htim = nullptr;
        uint32_t channel = 0;
        float period = 0.0f;
        float duty_ratio = 0.0f;
        Callback callback = nullptr;
        void *owner = nullptr;
    };

    PwmChannel() = default;
    ~PwmChannel() = default;

    PwmChannel(const PwmChannel &) = delete;
    PwmChannel &operator=(const PwmChannel &) = delete;
    PwmChannel(PwmChannel &&) = delete;
    PwmChannel &operator=(PwmChannel &&) = delete;

    void init(const Config &config);

    void start();
    void stop();
    void setPeriod(float period);
    void setDutyRatio(float duty_ratio);
    void startDma(uint32_t *data, uint32_t size);

    void *owner() const { return owner_; }
    TIM_HandleTypeDef *handle() const { return htim_; }
    uint32_t channel() const { return channel_; }
    uint32_t tclk() const { return tclk_; }
    float period() const { return period_; }
    float dutyRatio() const { return duty_ratio_; }

    static void handlePulseFinishedCallback(TIM_HandleTypeDef *htim);

private:
    static uint32_t selectTclk(TIM_HandleTypeDef *htim);

    TIM_HandleTypeDef *htim_ = nullptr;
    uint32_t channel_ = 0;
    uint32_t tclk_ = 0;
    float period_ = 0.0f;
    float duty_ratio_ = 0.0f;
    Callback callback_ = nullptr;
    void *owner_ = nullptr;

    static std::array<PwmChannel *, kMaxDevices> instances_;
    static std::size_t count_;
};

} // namespace bsp
