#pragma once

namespace mod {

class MotorTask {
public:
    /** @brief 所有电机的周期控制任务入口（1 kHz） */
    static void control();
};

} // namespace mod
