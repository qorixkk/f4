#include "buzzer.hpp"

namespace mod {

bsp::PwmChannel Buzzer::s_pwm_{};
std::array<Buzzer::Alarm, Buzzer::kMaxDeviceCount> Buzzer::s_alarms_{};

void Buzzer::init()
{
    bsp::PwmChannel::Config cfg{};
    cfg.htim = &htim4;
    cfg.channel = TIM_CHANNEL_3;
    cfg.period = 0.001f;
    cfg.duty_ratio = 0.0f;
    s_pwm_.init(cfg);
}

Buzzer::Alarm *Buzzer::registerAlarm(const AlarmConfig &config)
{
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

void Buzzer::task()
{
    bool any_on = false;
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
    if (!any_on)
    {
        s_pwm_.setDutyRatio(0.0f);
    }
}

} // namespace mod
