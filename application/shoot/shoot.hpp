/**
 * @file shoot.hpp
 * @brief 发射机构应用
 */

#pragma once

#include "dji_motor.hpp"
#include "message_center.hpp"
#include "robot_def.hpp"

namespace app {

/* 对于双发射机构的机器人，可实例化两份 Shoot 对象 */
class Shoot {
public:
    static Shoot &instance() noexcept;

    Shoot(const Shoot &)            = delete;
    Shoot &operator=(const Shoot &) = delete;
    Shoot(Shoot &&)                 = delete;
    Shoot &operator=(Shoot &&)      = delete;

    /**
     * @brief 发射初始化，会被 Robot::init() 调用
     */
    void init();

    /**
     * @brief 发射任务
     */
    void task();

private:
    Shoot() = default;

    mod::DjiMotor friction_l_{}; // 左摩擦轮
    mod::DjiMotor friction_r_{}; // 右摩擦轮
    mod::DjiMotor loader_{};     // 拨盘电机
    // mod::ServoMotor lid_{};   // 需要增加弹舱盖

    mod::Topic<ShootUploadData>::Publisher shoot_pub_{};        // 发射反馈发布者
    mod::Topic<ShootCtrlCmd>::Subscriber *shoot_sub_ = nullptr; // 来自 cmd 的发射控制订阅者
    ShootCtrlCmd shoot_cmd_recv_{};                             // 来自 cmd 的发射控制信息
    ShootUploadData shoot_feedback_data_{};                     // 回传给 cmd 的发射状态信息

    // dwt 定时，计算冷却用
    float hibernate_time_ = 0.0f;
    float dead_time_ = 0.0f;
};

} // namespace app
