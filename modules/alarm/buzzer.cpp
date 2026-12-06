/**
 * @file buzzer.cpp
 * @brief 蜂鸣器报警模块实现，基于 PWM 输出多优先级音调提示
 */
#include "buzzer.hpp"

namespace mod {

bsp::PwmChannel Buzzer::s_pwm_{};
std::array<Buzzer::Alarm, Buzzer::kMaxDeviceCount> Buzzer::s_alarms_{};

/**
 * @brief 初始化蜂鸣器底层 PWM 通道（TIM4_CH3），默认静音
 */
void Buzzer::init()
{
    bsp::PwmChannel::Config cfg{};
    cfg.htim = &htim4;
    cfg.channel = TIM_CHANNEL_3;
    cfg.period = 0.001f;
    cfg.duty_ratio = 0.0f;
    s_pwm_.init(cfg);
}

/**
 * @brief 按报警优先级槽位注册一个蜂鸣器报警实例
 */
Buzzer::Alarm *Buzzer::registerAlarm(const AlarmConfig &config)
{
    // 以 alarm_level 作为静态数组索引，数值越小优先级越高
    const auto idx = static_cast<std::size_t>(config.alarm_level);
    if (idx >= kMaxDeviceCount)
    {
        return nullptr;
    }
    Alarm &alarm = s_alarms_[idx];
    alarm.alarm_level_ = config.alarm_level;
    alarm.loudness_ = config.loudness;
    alarm.octave_ = config.octave;
    alarm.alarm_state_ = AlarmState::Off;
    alarm.registered_ = true;
    return &alarm;
}

/**
 * @brief 蜂鸣器周期调度任务，按优先级输出最高级开启报警的音高与响度
 */
void Buzzer::task()
{
    bool any_on = false;
    // 从高优先级到低优先级扫描，命中首个处于 On 状态的报警后立即输出并跳出
    for (std::size_t i = 0; i < kMaxDeviceCount; ++i)
    {
        const Alarm &buzz = s_alarms_[i];
        if (!buzz.registered_)
        {
            continue;
        }
        if (buzz.alarm_state_ == AlarmState::On)
        {
            any_on = true;
            // 占空比控制响度，PWM 周期（1/频率）控制音阶频率
            s_pwm_.setDutyRatio(buzz.loudness_);
            switch (buzz.octave_)
            {
            case Octave::Octave1: s_pwm_.setPeriod(1.0f / kDoFreq); break;
            case Octave::Octave2: s_pwm_.setPeriod(1.0f / kReFreq); break;
            case Octave::Octave3: s_pwm_.setPeriod(1.0f / kMiFreq); break;
            case Octave::Octave4: s_pwm_.setPeriod(1.0f / kFaFreq); break;
            case Octave::Octave5: s_pwm_.setPeriod(1.0f / kSoFreq); break;
            case Octave::Octave6: s_pwm_.setPeriod(1.0f / kLaFreq); break;
            case Octave::Octave7: s_pwm_.setPeriod(1.0f / kSiFreq); break;
            default: break;
            }
            break;
        }
    }
    // 若无任何报警处于开启状态，将占空比置零以关闭蜂鸣器发声
    if (!any_on)
    {
        s_pwm_.setDutyRatio(0.0f);
    }
}

} // namespace mod
