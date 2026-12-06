/**
 * @file referee_task.cpp
 * @brief 裁判系统 UI 刷新调度任务实现，负责静态元素初始化绘制与动态状态增量更新
 */
#include "referee_task.hpp"
#include "cmsis_os.h"
#include "task.h"

namespace mod {

/**
 * @brief 获取全局唯一 RefereeUiTask 单例引用
 */
RefereeUiTask &RefereeUiTask::instance() noexcept {
    static RefereeUiTask s_instance;
    return s_instance;
}

/**
 * @brief 初始化裁判系统串口单例并绑定 UI 显示状态数据源
 */
RefereeInfo *RefereeUiTask::init(UART_HandleTypeDef *referee_usart_handle, DisplayState *ui_data) {
    auto &ref = Referee::instance();
    ref.init(referee_usart_handle);
    init(ref, ui_data);
    return &ref.info();
}

/**
 * @brief 绑定已有 Referee 实例与 UI 显示状态结构体
 */
bool RefereeUiTask::init(Referee &referee, DisplayState *ui_data) noexcept {
    referee_          = &referee;
    interactive_data_ = ui_data;
    ui_.bind(referee);
    return true;
}

/**
 * @brief 等待获取机器人 ID 后清屏并绘制所有静态准星、标签及动态元素的初始画面
 */
void RefereeUiTask::initUi() {
    if (referee_ == nullptr || !referee_->info().init_flag) {
        vTaskDelete(nullptr);
        return;
    }

    // 等待裁判系统上报有效机器人 ID，以便推算对应客户端 ID
    while (referee_->info().game_robot_state.robot_id == 0) {
        osDelay(100);
    }

    referee_->determineRobotId();
    const auto &id = referee_->info().referee_id;

    ui_.deleteLayer(id, UiDeleteOperate::All, 0);

    // 绘制发射基准线
    RefereeUi::drawLine(shoot_lines_[0], "sl0", UiGraphOperate::Add, 7, UiGraphColor::White, 3, 710, shoot_line_location_[0], 1210, shoot_line_location_[0]);
    RefereeUi::drawLine(shoot_lines_[1], "sl1", UiGraphOperate::Add, 7, UiGraphColor::White, 3, shoot_line_location_[1], 340, shoot_line_location_[1], 740);
    RefereeUi::drawLine(shoot_lines_[2], "sl2", UiGraphOperate::Add, 7, UiGraphColor::Yellow, 2, 810, shoot_line_location_[2], 1110, shoot_line_location_[2]);
    RefereeUi::drawLine(shoot_lines_[3], "sl3", UiGraphOperate::Add, 7, UiGraphColor::Yellow, 2, 810, shoot_line_location_[3], 1110, shoot_line_location_[3]);
    RefereeUi::drawLine(shoot_lines_[4], "sl4", UiGraphOperate::Add, 7, UiGraphColor::Yellow, 2, 810, shoot_line_location_[4], 1110, shoot_line_location_[4]);
    ui_.refreshGraphs(id, shoot_lines_[0], shoot_lines_[1], shoot_lines_[2], shoot_lines_[3], shoot_lines_[4]);

    // 绘制车辆状态标志指示（静态）
    RefereeUi::drawChar(state_static_[0], "ss0", UiGraphOperate::Add, 8, UiGraphColor::Main, 15, 2, 150, 750, "chassis:");
    ui_.refreshChar(id, state_static_[0]);
    RefereeUi::drawChar(state_static_[1], "ss1", UiGraphOperate::Add, 8, UiGraphColor::Yellow, 15, 2, 150, 700, "gimbal:");
    ui_.refreshChar(id, state_static_[1]);
    RefereeUi::drawChar(state_static_[2], "ss2", UiGraphOperate::Add, 8, UiGraphColor::Orange, 15, 2, 150, 650, "shoot:");
    ui_.refreshChar(id, state_static_[2]);
    RefereeUi::drawChar(state_static_[3], "ss3", UiGraphOperate::Add, 8, UiGraphColor::Pink, 15, 2, 150, 600, "frict:");
    ui_.refreshChar(id, state_static_[3]);
    RefereeUi::drawChar(state_static_[4], "ss4", UiGraphOperate::Add, 8, UiGraphColor::Pink, 15, 2, 150, 550, "lid:");
    ui_.refreshChar(id, state_static_[4]);

    // 绘制车辆状态标志（动态初始状态）
    RefereeUi::drawChar(state_dynamic_[0], "sd0", UiGraphOperate::Add, 8, UiGraphColor::Main, 15, 2, 270, 750, "zeroforce");
    ui_.refreshChar(id, state_dynamic_[0]);
    RefereeUi::drawChar(state_dynamic_[1], "sd1", UiGraphOperate::Add, 8, UiGraphColor::Yellow, 15, 2, 270, 700, "zeroforce");
    ui_.refreshChar(id, state_dynamic_[1]);
    RefereeUi::drawChar(state_dynamic_[2], "sd2", UiGraphOperate::Add, 8, UiGraphColor::Orange, 15, 2, 270, 650, "off");
    ui_.refreshChar(id, state_dynamic_[2]);
    RefereeUi::drawChar(state_dynamic_[3], "sd3", UiGraphOperate::Add, 8, UiGraphColor::Pink, 15, 2, 270, 600, "off");
    ui_.refreshChar(id, state_dynamic_[3]);
    RefereeUi::drawChar(state_dynamic_[4], "sd4", UiGraphOperate::Add, 8, UiGraphColor::Pink, 15, 2, 270, 550, "open ");
    ui_.refreshChar(id, state_dynamic_[4]);

    // 底盘功率显示（静态）
    RefereeUi::drawChar(state_static_[5], "ss5", UiGraphOperate::Add, 7, UiGraphColor::Green, 18, 2, 620, 230, "Power:");
    ui_.refreshChar(id, state_static_[5]);
    // 能量条框
    RefereeUi::drawRectangle(energy_[0], "ss6", UiGraphOperate::Add, 7, UiGraphColor::Green, 2, 720, 140, 1220, 180);
    ui_.refreshGraphs(id, energy_[0]);

    // 底盘功率显示（动态）
    RefereeUi::drawFloat(energy_[1], "sd5", UiGraphOperate::Add, 8, UiGraphColor::Green, 18, 2, 2, 750, 230, 24000);
    // 能量条初始状态
    RefereeUi::drawLine(energy_[2], "sd6", UiGraphOperate::Add, 8, UiGraphColor::Pink, 30, 720, 160, 1020, 160);
    ui_.refreshGraphs(id, energy_[1], energy_[2]);
}

/**
 * @brief UI 周期调度入口：运行模式演示测试并增量刷新客户端图形
 */
void RefereeUiTask::task() {
    runModeTest();
    refresh();
}

/**
 * @brief 周期轮换各子系统显示模式与功率值（用于 UI 显示联调测试）
 */
void RefereeUiTask::runModeTest() noexcept {
    if (interactive_data_ == nullptr) {
        return;
    }

    ++test_count_;
    if (test_count_ >= 50) {
        test_count_ = 0;
        ++test_count1_;
    }

    switch (test_count1_ % 4) {
    case 0:
        interactive_data_->chassis_mode  = ChassisMode::ZeroForce;
        interactive_data_->gimbal_mode   = GimbalMode::ZeroForce;
        interactive_data_->shoot_mode    = ShootMode::On;
        interactive_data_->friction_mode = FrictionMode::On;
        interactive_data_->lid_mode      = LidMode::Open;
        interactive_data_->chassis_power_mx += 3.5f;
        if (interactive_data_->chassis_power_mx >= 18.0f) {
            interactive_data_->chassis_power_mx = 0.0f;
        }
        break;
    case 1:
        interactive_data_->chassis_mode  = ChassisMode::Rotate;
        interactive_data_->gimbal_mode   = GimbalMode::FreeMode;
        interactive_data_->shoot_mode    = ShootMode::Off;
        interactive_data_->friction_mode = FrictionMode::Off;
        interactive_data_->lid_mode      = LidMode::Close;
        break;
    case 2:
        interactive_data_->chassis_mode  = ChassisMode::NoFollow;
        interactive_data_->gimbal_mode   = GimbalMode::GyroMode;
        interactive_data_->shoot_mode    = ShootMode::On;
        interactive_data_->friction_mode = FrictionMode::On;
        interactive_data_->lid_mode      = LidMode::Open;
        break;
    case 3:
        interactive_data_->chassis_mode  = ChassisMode::FollowGimbalYaw;
        interactive_data_->gimbal_mode   = GimbalMode::ZeroForce;
        interactive_data_->shoot_mode    = ShootMode::Off;
        interactive_data_->friction_mode = FrictionMode::Off;
        interactive_data_->lid_mode      = LidMode::Close;
        break;
    default:
        break;
    }
}

/**
 * @brief 对比当前状态与上一帧状态，置位发生变更项的重绘标志以减少串口带宽占用
 */
void RefereeUiTask::checkChanges() noexcept {
    if (interactive_data_ == nullptr) {
        return;
    }

    auto &d = *interactive_data_;
    if (d.chassis_mode != d.chassis_last_mode) {
        d.flags.chassis_flag = 1;
        d.chassis_last_mode  = d.chassis_mode;
    }
    if (d.gimbal_mode != d.gimbal_last_mode) {
        d.flags.gimbal_flag = 1;
        d.gimbal_last_mode  = d.gimbal_mode;
    }
    if (d.shoot_mode != d.shoot_last_mode) {
        d.flags.shoot_flag = 1;
        d.shoot_last_mode  = d.shoot_mode;
    }
    if (d.friction_mode != d.friction_last_mode) {
        d.flags.friction_flag = 1;
        d.friction_last_mode  = d.friction_mode;
    }
    if (d.lid_mode != d.lid_last_mode) {
        d.flags.lid_flag = 1;
        d.lid_last_mode  = d.lid_mode;
    }
    if (d.chassis_power_mx != d.chassis_last_power_mx) {
        d.flags.power_flag      = 1;
        d.chassis_last_power_mx = d.chassis_power_mx;
    }
}

/**
 * @brief 按脏标志增量发送各动态文本与功率条的 Change 修改帧
 */
void RefereeUiTask::refresh() {
    if (referee_ == nullptr || interactive_data_ == nullptr) {
        return;
    }

    checkChanges();
    const auto &id = referee_->info().referee_id;
    auto &d        = *interactive_data_;

    // 底盘模式文本刷新
    if (d.flags.chassis_flag == 1) {
        switch (d.chassis_mode) {
        case ChassisMode::ZeroForce:
            RefereeUi::drawChar(state_dynamic_[0], "sd0", UiGraphOperate::Change, 8, UiGraphColor::Main, 15, 2, 270, 750, "zeroforce");
            break;
        case ChassisMode::Rotate:
            RefereeUi::drawChar(state_dynamic_[0], "sd0", UiGraphOperate::Change, 8, UiGraphColor::Main, 15, 2, 270, 750, "rotate   ");
            break;
        case ChassisMode::NoFollow:
            RefereeUi::drawChar(state_dynamic_[0], "sd0", UiGraphOperate::Change, 8, UiGraphColor::Main, 15, 2, 270, 750, "nofollow ");
            break;
        case ChassisMode::FollowGimbalYaw:
            RefereeUi::drawChar(state_dynamic_[0], "sd0", UiGraphOperate::Change, 8, UiGraphColor::Main, 15, 2, 270, 750, "follow   ");
            break;
        }
        ui_.refreshChar(id, state_dynamic_[0]);
        d.flags.chassis_flag = 0;
    }

    // 云台模式文本刷新
    if (d.flags.gimbal_flag == 1) {
        switch (d.gimbal_mode) {
        case GimbalMode::ZeroForce:
            RefereeUi::drawChar(state_dynamic_[1], "sd1", UiGraphOperate::Change, 8, UiGraphColor::Yellow, 15, 2, 270, 700, "zeroforce");
            break;
        case GimbalMode::FreeMode:
            RefereeUi::drawChar(state_dynamic_[1], "sd1", UiGraphOperate::Change, 8, UiGraphColor::Yellow, 15, 2, 270, 700, "free     ");
            break;
        case GimbalMode::GyroMode:
            RefereeUi::drawChar(state_dynamic_[1], "sd1", UiGraphOperate::Change, 8, UiGraphColor::Yellow, 15, 2, 270, 700, "gyro     ");
            break;
        }
        ui_.refreshChar(id, state_dynamic_[1]);
        d.flags.gimbal_flag = 0;
    }

    // 发射机构状态文本刷新
    if (d.flags.shoot_flag == 1) {
        RefereeUi::drawChar(state_dynamic_[2], "sd2", UiGraphOperate::Change, 8, UiGraphColor::Pink, 15, 2, 270, 650,
                            d.shoot_mode == ShootMode::On ? "on " : "off");
        ui_.refreshChar(id, state_dynamic_[2]);
        d.flags.shoot_flag = 0;
    }

    // 摩擦轮状态文本刷新
    if (d.flags.friction_flag == 1) {
        RefereeUi::drawChar(state_dynamic_[3], "sd3", UiGraphOperate::Change, 8, UiGraphColor::Pink, 15, 2, 270, 600,
                            d.friction_mode == FrictionMode::On ? "on " : "off");
        ui_.refreshChar(id, state_dynamic_[3]);
        d.flags.friction_flag = 0;
    }

    // 弹舱盖状态文本刷新
    if (d.flags.lid_flag == 1) {
        RefereeUi::drawChar(state_dynamic_[4], "sd4", UiGraphOperate::Change, 8, UiGraphColor::Pink, 15, 2, 270, 550,
                            d.lid_mode == LidMode::Open ? "open " : "close");
        ui_.refreshChar(id, state_dynamic_[4]);
        d.flags.lid_flag = 0;
    }

    // 功率数值与能量条刷新
    if (d.flags.power_flag == 1) {
        RefereeUi::drawFloat(energy_[1], "sd5", UiGraphOperate::Change, 8, UiGraphColor::Green, 18, 2, 2, 750, 230,
                             static_cast<int32_t>(d.chassis_power_mx * 1000.0f));
        RefereeUi::drawLine(energy_[2], "sd6", UiGraphOperate::Change, 8, UiGraphColor::Pink, 30, 720, 160,
                            static_cast<uint32_t>(750.0f + d.chassis_power_mx * 30.0f), 160);
        ui_.refreshGraphs(id, energy_[1], energy_[2]);
        d.flags.power_flag = 0;
    }
}

} // namespace mod
