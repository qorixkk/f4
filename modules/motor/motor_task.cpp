/**
 * @file motor_task.cpp
 * @brief 电机统一控制任务调度实现
 *
 * 按固定周期依次驱动 DJI 电机、带功率控制的底盘电机、达妙电机与步进电机等
 * 各类型电机的闭环解算与总线发送流程。
 */

#include "motor_task.hpp"

#include "HT04.hpp"
#include "LK9025.hpp"
#include "dji_motor.hpp"
#include "dmmotor.hpp"
#include "power_control.hpp"
#include "servo_motor.hpp"
#include "step_motor.hpp"

namespace mod {

/**
 * @brief 电机周期控制入口，由 FreeRTOS 电机任务按固定频率调用
 */
void MotorTask::control()
{
    DjiMotor::control();   // DJI 常规电机（M3508 / M2006 / GM6020）串级 PID 与分组 CAN 发送
    PowerMotor::control(); // 带二次功率限制模型的底盘电机闭环与功率重分配
    // LkMotor::control(); // 瓴控电机控制入口（按需启用）
    DmMotor::task();       // 达妙电机分频调度（MIT / 普通闭环模式）
    StepMotor::control();  // Emm_V5 步进电机定时调度与串口/CAN 协议发送
    // HtMotor::control(); // 海泰电机控制入口；若使用独立任务，请调用 HtMotor::controlInit()
}

} // namespace mod
