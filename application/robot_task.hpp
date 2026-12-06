/* 注意该文件应只用于任务初始化，只能被 robot.cpp 包含 */
#pragma once

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "main.h"
#include "task.h"

#include "robot.h"

#include "HT04.hpp"
#include "buzzer.hpp"
#include "daemon.hpp"
#include "ins_task.hpp"
#include "master_process.hpp"
#include "motor_task.hpp"
#include "referee_task.hpp"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_usart.hpp"

#include <cstdint>

namespace app {

/**
 * @brief 机器人 FreeRTOS 任务统一初始化与入口管理类
 */
class RobotTasks {
public:
    RobotTasks() = delete;

    /**
     * @brief 初始化机器人任务，所有持续运行的任务都在这里创建
     */
    static void init()
    {
        static char ins_name[]    = "instask";
        static char motor_name[]  = "motortask";
        static char daemon_name[] = "daemontask";
        static char robot_name[]  = "robottask";
        static char ui_name[]     = "uitask";

        // 由于是阻塞读取传感器，为姿态解算设置较高优先级，确保以 1kHz 频率执行
        ins_task_handle_    = createThread(ins_name, &RobotTasks::insTask, osPriorityAboveNormal, 1024);
        motor_task_handle_  = createThread(motor_name, &RobotTasks::motorTask, osPriorityNormal, 256);
        daemon_task_handle_ = createThread(daemon_name, &RobotTasks::daemonTask, osPriorityNormal, 128);
        robot_task_handle_  = createThread(robot_name, &RobotTasks::robotTask, osPriorityNormal, 1024);
        ui_task_handle_     = createThread(ui_name, &RobotTasks::uiTask, osPriorityNormal, 512);

        mod::HtMotor::controlInit(); // 没有注册 HT 电机则不会执行
    }

    [[noreturn]] static void insTask(void const *argument)
    {
        (void)argument;
        mod::Ins::instance().init(); // 确保 BMI088 被正确初始化
        bsp::log::info("[freeRTOS] INS Task Start");
        for (;;) {
            // 1kHz
            const float ins_start = bsp::Dwt::getTimelineMs();
            mod::Ins::instance().task();
            const float ins_dt = bsp::Dwt::getTimelineMs() - ins_start;
            if (ins_dt > 1.0f) {
                char dt_str[16]{};
                bsp::log::floatToStr(dt_str, ins_dt);
                bsp::log::error("[freeRTOS] INS Task is being DELAY! dt = [%s]", dt_str);
            }
            mod::MasterProcess::instance().visionSend();
            osDelay(1);
        }
    }

    [[noreturn]] static void motorTask(void const *argument)
    {
        (void)argument;
        bsp::log::info("[freeRTOS] MOTOR Task Start");
        for (;;) {
            const float motor_start = bsp::Dwt::getTimelineMs();
            mod::MotorTask::control();
            const float motor_dt = bsp::Dwt::getTimelineMs() - motor_start;
            if (motor_dt > 1.0f) {
                char dt_str[16]{};
                bsp::log::floatToStr(dt_str, motor_dt);
                bsp::log::error("[freeRTOS] MOTOR Task is being DELAY! dt = [%s]", dt_str);
            }
            osDelay(1);
        }
    }

    [[noreturn]] static void daemonTask(void const *argument)
    {
        (void)argument;
        mod::Buzzer::init();
        bsp::log::info("[freeRTOS] Daemon Task Start");
        for (;;) {
            // 100Hz
            const float daemon_start = bsp::Dwt::getTimelineMs();
            mod::Daemon::task();
            bsp::UsartDevice::recoverTask();
            mod::Buzzer::task();
            const float daemon_dt = bsp::Dwt::getTimelineMs() - daemon_start;
            if (daemon_dt > 10.0f) {
                char dt_str[16]{};
                bsp::log::floatToStr(dt_str, daemon_dt);
                bsp::log::error("[freeRTOS] Daemon Task is being DELAY! dt = [%s]", dt_str);
            }
            osDelay(10);
        }
    }

    [[noreturn]] static void robotTask(void const *argument)
    {
        (void)argument;
        bsp::log::info("[freeRTOS] ROBOT core Task Start");
        // 200Hz-500Hz，若有额外的控制任务如平衡步兵可能需要提升至 1kHz
        for (;;) {
            const float robot_start = bsp::Dwt::getTimelineMs();
            Robot::task();
            const float robot_dt = bsp::Dwt::getTimelineMs() - robot_start;
            if (robot_dt > 5.0f) {
                char dt_str[16]{};
                bsp::log::floatToStr(dt_str, robot_dt);
                bsp::log::error("[freeRTOS] ROBOT core Task is being DELAY! dt = [%s]", dt_str);
            }
            osDelay(5);
        }
    }

    [[noreturn]] static void uiTask(void const *argument)
    {
        (void)argument;
        bsp::log::info("[freeRTOS] UI Task Start");
        mod::RefereeUiTask::instance().initUi();
        bsp::log::info("[freeRTOS] UI Init Done, communication with ref has established");
        for (;;) {
            // 每给裁判系统发送一包数据会挂起一次，详见 RefereeUiTask::task()
            mod::RefereeUiTask::instance().task();
            osDelay(1); // 即使没有任何 UI 需要刷新，也挂起一次，防止卡在 task() 中无法切换
        }
    }

    [[nodiscard]] static osThreadId insTaskHandle() noexcept { return ins_task_handle_; }
    [[nodiscard]] static osThreadId robotTaskHandle() noexcept { return robot_task_handle_; }
    [[nodiscard]] static osThreadId motorTaskHandle() noexcept { return motor_task_handle_; }
    [[nodiscard]] static osThreadId daemonTaskHandle() noexcept { return daemon_task_handle_; }
    [[nodiscard]] static osThreadId uiTaskHandle() noexcept { return ui_task_handle_; }

private:
    static osThreadId createThread(char *name, os_pthread entry, osPriority priority, uint32_t stack_size)
    {
        osThreadDef_t def{};
        def.name      = name;
        def.pthread   = entry;
        def.tpriority = priority;
        def.instances = 0;
        def.stacksize = stack_size;
        return osThreadCreate(&def, nullptr);
    }

    inline static osThreadId ins_task_handle_    = nullptr;
    inline static osThreadId robot_task_handle_  = nullptr;
    inline static osThreadId motor_task_handle_  = nullptr;
    inline static osThreadId daemon_task_handle_ = nullptr;
    inline static osThreadId ui_task_handle_     = nullptr;
};

} // namespace app
