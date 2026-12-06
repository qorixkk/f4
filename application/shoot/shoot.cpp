/**
 * @file shoot.cpp
 * @brief 发射机构应用实现（双摩擦轮速度/电流串级闭环与多模式拨弹状态机）
 *
 * 负责初始化左右 M3508 摩擦轮与 M2006 拨盘电机，周期任务中处理急停、
 * 拨盘工作模式（停转/单发/三连发/连发/反转退弹）、摩擦轮按弹速分级调速及弹舱控制。
 */

#include "shoot.hpp"

#include "bsp_dwt.h"
#include "general_def.hpp"

namespace app {

/**
 * @brief 获取发射机构应用全局单例引用
 */
Shoot &Shoot::instance() noexcept
{
    static Shoot inst;
    return inst;
}

/**
 * @brief 初始化左右摩擦轮电机、拨盘电机及发射机构 Topic 发布订阅句柄
 */
void Shoot::init()
{
    // 左摩擦轮
    mod::MotorInitConfig friction_config{};
    friction_config.can_init_config.can_handle = &hcan2;
    friction_config.controller_param_init_config = {
        .current_pid = {
            .k_p = 0.0f, // 0.7
            .k_i = 0.0f, // 0.1
            .k_d = 0.0f,
            .i_out_max = 10000.0f,
            .out_max = 15000.0f,
            .d_t = 0.001f,
        },
        .speed_pid = {
            .k_p = 0.0f, // 20
            .k_i = 0.0f, // 1
            .k_d = 0.0f,
            .i_out_max = 10000.0f,
            .out_max = 15000.0f,
            .d_t = 0.001f,
        },
    };
    friction_config.controller_setting_init_config = {
        .outer_loop_type = mod::CloseLoopType::SpeedLoop,
        .close_loop_type = mod::CloseLoopType::SpeedLoop | mod::CloseLoopType::CurrentLoop,
        .motor_reverse_flag = mod::MotorDirection::Normal,
        .angle_feedback_source = mod::FeedbackSource::MotorFeed,
        .speed_feedback_source = mod::FeedbackSource::MotorFeed,
    };
    friction_config.motor_type = mod::MotorType::M3508;

    friction_config.can_init_config.tx_id = 1;
    friction_l_.init(friction_config);

    friction_config.can_init_config.tx_id = 2; // 右摩擦轮，改 tx_id 和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = mod::MotorDirection::Reverse;
    friction_r_.init(friction_config);

    // 拨盘电机
    mod::MotorInitConfig loader_config{};
    loader_config.can_init_config.can_handle = &hcan2;
    loader_config.can_init_config.tx_id = 3;
    loader_config.controller_param_init_config = {
        .current_pid = {
            .k_p = 0.0f, // 0.7
            .k_i = 0.0f, // 0.1
            .k_d = 0.0f,
            .i_out_max = 5000.0f,
            .out_max = 5000.0f,
            .d_t = 0.001f,
        },
        .speed_pid = {
            .k_p = 0.0f, // 10
            .k_i = 0.0f, // 1
            .k_d = 0.0f,
            .i_out_max = 5000.0f,
            .out_max = 5000.0f,
            .d_t = 0.001f,
        },
        .angle_pid = {
            // 如果启用位置环来控制发弹，需要较大的 I 值保证输出力矩的线性度，否则出现接近拨出的力矩大幅下降
            .k_p = 0.0f, // 10
            .k_i = 0.0f,
            .k_d = 0.0f,
            .out_max = 200.0f,
            .d_t = 0.001f,
        },
    };
    loader_config.controller_setting_init_config = {
        .outer_loop_type = mod::CloseLoopType::SpeedLoop, // 初始化成 SpeedLoop，让拨盘停在原地，防止拨盘上电时乱转
        .close_loop_type = mod::CloseLoopType::CurrentLoop | mod::CloseLoopType::SpeedLoop,
        .motor_reverse_flag = mod::MotorDirection::Normal, // 注意方向设置为拨盘的拨出的击发方向
        .angle_feedback_source = mod::FeedbackSource::MotorFeed,
        .speed_feedback_source = mod::FeedbackSource::MotorFeed,
    };
    loader_config.motor_type = mod::MotorType::M2006; // 英雄使用 M3508
    loader_.init(loader_config);

    shoot_pub_ = mod::Topic<ShootUploadData>::instance().createPublisher();
    shoot_sub_ = mod::Topic<ShootCtrlCmd>::instance().createSubscriber();
}

/**
 * @brief 发射机构周期控制任务：处理急停、拨盘发弹模式状态机、摩擦轮弹速映射与弹舱控制
 */
void Shoot::task()
{
    // 从 cmd 获取控制数据
    if (shoot_sub_ != nullptr) {
        shoot_sub_->pop(shoot_cmd_recv_);
    }

    // 对 shoot_mode 等于 ShootMode::Off 的情况特殊处理，直接停止所有电机（紧急停止）
    if (shoot_cmd_recv_.shoot_mode == ShootMode::Off) {
        friction_l_.stop();
        friction_r_.stop();
        loader_.stop();
    } else { // 恢复运行
        friction_l_.enable();
        friction_r_.enable();
        loader_.enable();
    }

    // 如果上一次触发单发或 3 发指令的时间加上不应期仍然大于当前时间（尚未休眠完毕），直接返回即可
    // 单发模式主要提供给能量机关激活使用（以及英雄的射击大部分处于单发）
    // if (hibernate_time_ + dead_time_ > bsp::Dwt::getTimelineMs()) {
    //     return;
    // }

    // 若不在休眠状态，根据 robotCMD 传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (shoot_cmd_recv_.load_mode) {
    // 停止拨盘
    case LoaderMode::Stop:
        loader_.outerLoop(mod::CloseLoopType::SpeedLoop); // 切换到速度环
        loader_.setRef(0.0f);                             // 同时设定参考值为 0，这样停止的速度最快
        break;
    // 单发模式，根据鼠标按下的时间，触发一次之后需要进入不响应输入的状态（否则按下的时间内可能多次进入，导致多次发射）
    case LoaderMode::SingleBullet: // 激活能量机关 / 干扰对方用，英雄用
        loader_.outerLoop(mod::CloseLoopType::AngleLoop);
        loader_.setRef(loader_.measure().total_angle + kOneBulletDeltaAngle); // 控制量增加一发弹丸的角度
        hibernate_time_ = bsp::Dwt::getTimelineMs();                          // 记录触发指令的时间
        dead_time_ = 150.0f;                                                  // 完成 1 发弹丸发射的时间
        break;
    // 三连发，如果不需要后续可能删除
    case LoaderMode::TripleBullet:
        loader_.outerLoop(mod::CloseLoopType::AngleLoop);
        loader_.setRef(loader_.measure().total_angle + 3.0f * kOneBulletDeltaAngle); // 增加 3 发
        hibernate_time_ = bsp::Dwt::getTimelineMs();                                 // 记录触发指令的时间
        dead_time_ = 300.0f;                                                         // 完成 3 发弹丸发射的时间
        break;
    // 连发模式，对速度闭环，射频后续修改为可变，目前固定为 1Hz
    case LoaderMode::BurstFire:
        loader_.outerLoop(mod::CloseLoopType::SpeedLoop);
        loader_.setRef(shoot_cmd_recv_.shoot_rate * 360.0f * kReductionRatioLoader / 8.0f);
        // x 颗/秒换算成速度：已知一圈的载弹量，由此计算出 1s 需要转的角度，注意换算角速度（DjiMotor 的速度单位是 deg/s）
        break;
    // 拨盘反转，对速度闭环，后续增加卡弹检测（通过裁判系统剩余热量反馈和电机电流）
    // 也有可能需要从 switch-case 中独立出来
    case LoaderMode::Reverse:
        loader_.outerLoop(mod::CloseLoopType::SpeedLoop);
        // ...
        break;
    default:
        while (true) {
            // 未知模式，停止运行，检查指针越界、内存溢出等问题
        }
    }

    // 确定是否开启摩擦轮，后续可能修改为键鼠模式下始终开启摩擦轮（上场时建议一直开启）
    if (shoot_cmd_recv_.friction_mode == FrictionMode::On) {
        // 根据收到的弹速设置设定摩擦轮电机参考值，需实测后填入
        switch (shoot_cmd_recv_.bullet_speed) {
        case mod::BulletSpeed::SmallAmu15:
            friction_l_.setRef(0.0f);
            friction_r_.setRef(0.0f);
            break;
        case mod::BulletSpeed::SmallAmu18:
            friction_l_.setRef(0.0f);
            friction_r_.setRef(0.0f);
            break;
        case mod::BulletSpeed::SmallAmu30:
            friction_l_.setRef(0.0f);
            friction_r_.setRef(0.0f);
            break;
        default: // 当前为了调试设定的默认值 30000，因为还没有加入裁判系统无法读取弹速
            friction_l_.setRef(30000.0f);
            friction_r_.setRef(30000.0f);
            break;
        }
    } else { // 关闭摩擦轮
        friction_l_.setRef(0.0f);
        friction_r_.setRef(0.0f);
    }

    // 开关弹舱盖
    if (shoot_cmd_recv_.lid_mode == LidMode::Close) {
        // ...
    } else if (shoot_cmd_recv_.lid_mode == LidMode::Open) {
        // ...
    }

    // 反馈数据，目前暂时没有要设定的反馈数据，后续可能增加应用离线监测以及卡弹反馈
    shoot_pub_.publish(shoot_feedback_data_);
}

} // namespace app
