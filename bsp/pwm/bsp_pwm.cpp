#include "bsp_pwm.hpp"

namespace bsp
{

std::array<PwmChannel *, PwmChannel::kMaxDevices> PwmChannel::instances_{};
std::size_t PwmChannel::count_ = 0;

void PwmChannel::init(const Config &config)
{
    bool already_registered = false;
    for (std::size_t i = 0; i < count_; ++i)
    {
        if (instances_[i] == this)
        {
            already_registered = true;
            break;
        }
    }

    if (!already_registered && count_ >= kMaxDevices)
    {
        while (true)
        {
        }
    }

    htim_ = config.htim;
    channel_ = config.channel;
    period_ = config.period;
    duty_ratio_ = config.duty_ratio;
    callback_ = config.callback;
    owner_ = config.owner;
    tclk_ = selectTclk(htim_);

    HAL_TIM_PWM_Start(htim_, channel_);
    setPeriod(period_);
    setDutyRatio(duty_ratio_);

    if (!already_registered)
    {
        instances_[count_++] = this;
    }
}

void PwmChannel::start()
{
    HAL_TIM_PWM_Start(htim_, channel_);
}

void PwmChannel::stop()
{
    HAL_TIM_PWM_Stop(htim_, channel_);
}

void PwmChannel::setPeriod(float period)
{
    period_ = period;
    const uint32_t arr = static_cast<uint32_t>(
        period * static_cast<float>(tclk_ / (htim_->Init.Prescaler + 1U)));
    __HAL_TIM_SetAutoreload(htim_, arr);
}

void PwmChannel::setDutyRatio(float duty_ratio)
{
    duty_ratio_ = duty_ratio;
    const uint32_t compare = static_cast<uint32_t>(
        duty_ratio * static_cast<float>(htim_->Instance->ARR));
    __HAL_TIM_SetCompare(htim_, channel_, compare);
}

void PwmChannel::startDma(uint32_t *data, uint32_t size)
{
    HAL_TIM_PWM_Start_DMA(htim_, channel_, data, size);
}

void PwmChannel::handlePulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    for (std::size_t i = 0; i < count_; ++i)
    {
        PwmChannel *pwm = instances_[i];
        if (pwm != nullptr &&
            pwm->htim_ == htim &&
            static_cast<uint32_t>(htim->Channel) == (1U << (pwm->channel_ / 4U)))
        {
            if (pwm->callback_ != nullptr)
            {
                pwm->callback_(pwm);
            }
            return;
        }
    }
}

uint32_t PwmChannel::selectTclk(TIM_HandleTypeDef *htim)
{
    const auto tclk_temp = reinterpret_cast<std::uintptr_t>(htim->Instance);
    if ((tclk_temp <= (APB1PERIPH_BASE + 0x2000UL)) &&
        (tclk_temp >= (APB1PERIPH_BASE + 0x0000UL)))
    {
        return HAL_RCC_GetPCLK1Freq() *
               (APBPrescTable[(RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos] == 0 ? 1U : 2U);
    }
    if (((tclk_temp <= (APB2PERIPH_BASE + 0x0400UL)) &&
         (tclk_temp >= (APB2PERIPH_BASE + 0x0000UL))) ||
        ((tclk_temp <= (APB2PERIPH_BASE + 0x4800UL)) &&
         (tclk_temp >= (APB2PERIPH_BASE + 0x4000UL))))
    {
        return HAL_RCC_GetPCLK2Freq() *
               (APBPrescTable[(RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos] == 0 ? 1U : 2U);
    }
    return 0;
}

} // namespace bsp

extern "C" void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    bsp::PwmChannel::handlePulseFinishedCallback(htim);
}
