#pragma once

#include "bsp_pwm.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

class Buzzer {
public:
    static constexpr std::size_t kMaxDeviceCount = 5;

    static constexpr float kDoFreq = 523.0f;
    static constexpr float kReFreq = 587.0f;
    static constexpr float kMiFreq = 659.0f;
    static constexpr float kFaFreq = 698.0f;
    static constexpr float kSoFreq = 784.0f;
    static constexpr float kLaFreq = 880.0f;
    static constexpr float kSiFreq = 988.0f;

    enum class Octave : uint8_t {
        Octave1 = 0,
        Octave2,
        Octave3,
        Octave4,
        Octave5,
        Octave6,
        Octave7,
        Octave8,
    };

    enum class AlarmLevel : uint8_t {
        High = 0,
        AboveMedium,
        Medium,
        BelowMedium,
        Low,
    };

    enum class AlarmState : uint8_t {
        Off = 0,
        On,
    };

    struct AlarmConfig {
        AlarmLevel alarm_level = AlarmLevel::Low;
        Octave octave = Octave::Octave1;
        float loudness = 0.0f;
    };

    class Alarm {
    public:
        void setStatus(AlarmState state) noexcept { alarm_state_ = state; }
        AlarmState status() const noexcept { return alarm_state_; }
        AlarmLevel level() const noexcept { return alarm_level_; }
        Octave octave() const noexcept { return octave_; }
        float loudness() const noexcept { return loudness_; }

    private:
        friend class Buzzer;
        float loudness_ = 0.0f;
        Octave octave_ = Octave::Octave1;
        AlarmLevel alarm_level_ = AlarmLevel::Low;
        AlarmState alarm_state_ = AlarmState::Off;
        bool registered_ = false;
    };

    static void init();
    static void task();
    static Alarm *registerAlarm(const AlarmConfig &config);

private:
    static bsp::PwmChannel s_pwm_;
    static std::array<Alarm, kMaxDeviceCount> s_alarms_;
};

} // namespace mod
