/**
 * @file bsp_pwm.cpp
 * @brief BSP 层定时器 PWM 通道驱动实现，支持时钟源自动识别、周期/占空比动态调节及 DMA 脉冲完成回调分发。
 */

#include "bsp_pwm.hpp"

namespace bsp
{

/// 已注册的 PWM 通道实例指针表
std::array<PwmChannel *, PwmChannel::kMaxDevices> PwmChannel::instances_{};
/// 当前已注册的 PWM 通道数量
std::size_t PwmChannel::count_ = 0;

/**
 * @brief 初始化 PWM 通道、计算定时器输入时钟并立即按配置启动输出。
 * @param config PWM 通道配置参数（定时器句柄、通道号、初始周期与占空比等）。
 */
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

/**
 * @brief 启动当前通道的 PWM 输出。
 */
void PwmChannel::start()
{
    HAL_TIM_PWM_Start(htim_, channel_);
}

/**
 * @brief 停止当前通道的 PWM 输出。
 */
void PwmChannel::stop()
{
    HAL_TIM_PWM_Stop(htim_, channel_);
}

/**
 * @brief 动态设置 PWM 周期（通过更新定时器自动重装载寄存器 ARR）。
 * @param period 目标周期（单位：秒）。
 */
void PwmChannel::setPeriod(float period)
{
    period_ = period;
    // 定时器计数频率 = tclk_ / (PSC + 1)，ARR = period * 计数频率
    const uint32_t arr = static_cast<uint32_t>(
        period * static_cast<float>(tclk_ / (htim_->Init.Prescaler + 1U)));
    __HAL_TIM_SetAutoreload(htim_, arr);
}

/**
 * @brief 动态设置 PWM 占空比（通过更新对应通道的比较捕获寄存器 CCR）。
 * @param duty_ratio 占空比（范围 [0.0, 1.0]）。
 */
void PwmChannel::setDutyRatio(float duty_ratio)
{
    duty_ratio_ = duty_ratio;
    // 按当前 ARR 寄存器值线性计算 CCR 比较值
    const uint32_t compare = static_cast<uint32_t>(
        duty_ratio * static_cast<float>(htim_->Instance->ARR));
    __HAL_TIM_SetCompare(htim_, channel_, compare);
}

/**
 * @brief 启动基于 DMA 的 PWM 脉冲序列输出。
 * @param data 指向 CCR 比较值数组的指针。
 * @param size 传输数据长度（脉冲个数）。
 */
void PwmChannel::startDma(uint32_t *data, uint32_t size)
{
    HAL_TIM_PWM_Start_DMA(htim_, channel_, data, size);
}

/**
 * @brief 处理定时器 PWM DMA 脉冲输出完成中断，匹配定时器句柄与激活通道后派发回调。
 * @param htim 触发中断的定时器句柄。
 */
void PwmChannel::handlePulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    for (std::size_t i = 0; i < count_; ++i)
    {
        PwmChannel *pwm = instances_[i];
        // TIM_CHANNEL_1/2/3/4 分别为 0/4/8/12，右移 2 位后左移 1 即对应 HAL_TIM_ACTIVE_CHANNEL_x 位掩码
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

/**
 * @brief 根据定时器外设基地址判断其挂载于 APB1 还是 APB2，并计算实际定时器时钟频率。
 * @param htim 定时器句柄指针。
 * @return 定时器输入时钟频率（Hz）；未匹配已知地址区间时返回 0。
 */
uint32_t PwmChannel::selectTclk(TIM_HandleTypeDef *htim)
{
    const auto tclk_temp = reinterpret_cast<std::uintptr_t>(htim->Instance);
    // STM32F4 时钟树规则：当 APB 预分频系数不为 1（APBPrescTable 查表非 0）时，定时器时钟为 PCLK 的 2 倍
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

/**
 * @brief HAL 库定时器 PWM 脉冲输出完成中断回调函数。
 * @param htim 触发中断的定时器句柄。
 */
extern "C" void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    bsp::PwmChannel::handlePulseFinishedCallback(htim);
}
