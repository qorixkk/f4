#pragma once

namespace mod {

inline constexpr float kPi = 3.1415926535f;
inline constexpr float kTwoPi = kPi * 2.0f;

inline constexpr float kRad2Deg = 57.2957795f;     // 180 / pi
inline constexpr float kDeg2Rad = 0.01745329252f;  // pi / 180

inline constexpr float kRpm2DegPerSec = 6.0f;         // * 360 / 60
inline constexpr float kRpm2RadPerSec = 0.104719755f; // * 2pi / 60

} // namespace mod
