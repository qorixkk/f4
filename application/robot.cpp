/**
 * @file robot.cpp
 * @brief 机器人顶层初始化与周期任务调度入口实现
 *
 * 按单板（ONE_BOARD）或双板（GIMBAL_BOARD / CHASSIS_BOARD）编译宏条件，
 * 依次完成 BSP 硬件初始化、各应用子系统初始化与 FreeRTOS 任务创建，并提供 C 语言桥接接口供 CubeMX 调用。
 */

#include "bsp_init.hpp"
#include "robot.h"
#include "robot_def.hpp"
#include "robot_task.hpp"

// 编译 warning，提醒开发者修改机器人参数
#ifndef ROBOT_DEF_PARAM_WARNING
#define ROBOT_DEF_PARAM_WARNING
#pragma message "check if you have configured the parameters in robot_def.hpp, IF NOT, please refer to the comments AND DO IT, otherwise the robot will have FATAL ERRORS!!!"
#endif // !ROBOT_DEF_PARAM_WARNING

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#include "chassis.hpp"
#endif

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
#include "gimbal.hpp"
#include "robot_cmd.hpp"
#include "shoot.hpp"
#endif

namespace app {

/**
 * @brief 机器人顶层初始化：关中断保护下依次初始化 BSP、应用子系统与后台任务
 */
void Robot::init()
{
    // 关闭中断，防止在初始化过程中发生中断
    // 请不要在初始化过程中使用中断和延时函数！
    // 若必须，则只允许使用 bsp::Dwt::delay()
    __disable_irq();

    bsp::init();

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    RobotCmd::instance().init();
    // Gimbal::instance().init();
    // Shoot::instance().init();
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    Chassis::instance().init();
#endif

    RobotTasks::init(); // 创建基础任务

    // 初始化完成，开启中断
    __enable_irq();
}

/**
 * @brief 机器人应用层周期调度入口，由 FreeRTOS 机器人主任务周期调用
 */
void Robot::task()
{
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    RobotCmd::instance().task();
    // Gimbal::instance().task();
    // Shoot::instance().task();
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    Chassis::instance().task();
#endif
}

} // namespace app

extern "C" {

/**
 * @brief C 接口桥接：供 CubeMX 生成的 C 代码在启动阶段调用机器人初始化
 */
void RobotInit(void)
{
    app::Robot::init();
}

/**
 * @brief C 接口桥接：供 FreeRTOS C 任务入口周期调用机器人主逻辑
 */
void RobotTask(void)
{
    app::Robot::task();
}

} // extern "C"
