#include "motor_task.hpp"

#include "HT04.hpp"
#include "LK9025.hpp"
#include "dji_motor.hpp"
#include "dmmotor.hpp"
#include "power_control.hpp"
#include "servo_motor.hpp"
#include "step_motor.hpp"

namespace mod {

void MotorTask::control()
{
    DjiMotor::control();
    PowerMotor::control();
    // LkMotor::control();
    DmMotor::task();
    StepMotor::control();
    // HtMotor::control(); // 若使用独立任务，调用 HtMotor::controlInit()
}

} // namespace mod
