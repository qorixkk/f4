#pragma once

#include "bsp_can.hpp"
#include "daemon.hpp"
#include "dji_motor.hpp"
#include "motor_def.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief 带底盘二次功率限制模型的 DJI 电机驱动类
 *
 * 功率模型：P_i = k1 * tau^2 + k2 * w^2 + kPowerCoef * kTorqueCoef * w * tau + constant
 * 当总预测功率超过 powerLimit() 时，按比例缩放各电机允许功率并求解一元二次方程限幅电流输出。
 * 零动态内存分配（支持成员/栈对象 init() 或静态池 registerInstance()）。
 */
class PowerMotor : public MotorBase {
public:
    static constexpr std::size_t kMaxCount = 4;
    static constexpr std::size_t kSenderGroupCount = 6;

    static constexpr float kTorqueCoef = 0.0003662109375f;        // (20 / 16384) * 0.3, 电流-转矩系数
    static constexpr float kPowerCoef = 187.0f / 3591.0f / 9.55f; // 机械功率系数
    static constexpr float kMaxCurrentOutput = 15000.0f;          // 功率限幅后单电机电流指令上限

    static constexpr float kSpeedSmoothCoef = DjiMotor::kSpeedSmoothCoef;
    static constexpr float kCurrentSmoothCoef = DjiMotor::kCurrentSmoothCoef;
    static constexpr float kEcdAngleCoef = DjiMotor::kEcdAngleCoef;

    using Measure = DjiMotor::Measure;

    PowerMotor() = default;
    ~PowerMotor() override = default;

    PowerMotor(const PowerMotor &) = delete;
    PowerMotor &operator=(const PowerMotor &) = delete;
    PowerMotor(PowerMotor &&) = delete;
    PowerMotor &operator=(PowerMotor &&) = delete;

    /** @brief 初始化当前功率受控电机实例并注册到 CAN 总线、守护任务与静态控制表 */
    bool init(const MotorInitConfig &config);

    /** @brief 从静态池分配并初始化一个 PowerMotor 实例（无 malloc） */
    static PowerMotor *registerInstance(const MotorInitConfig &config);

    /** @brief 设置底盘总功率上限（单位：W） */
    static void setPowerLimit(float power_limit) noexcept { s_chassis_max_power_ = power_limit; }

    /** @brief 获取当前底盘总功率上限（单位：W） */
    [[nodiscard]] static float powerLimit() noexcept { return s_chassis_max_power_; }

    /** @brief 获取最近一拍的初始预测总功率（单位：W） */
    [[nodiscard]] static float initialTotalPower() noexcept { return s_initial_total_power_; }

    /** @brief 可选：修改指定下标电机的二次功率模型系数 */
    static void setModelParams(std::size_t index, float k1, float k2, float constant) noexcept;

    /** @brief RTOS 控制任务周期调用：执行速度环 + 二次功率限制模型并分组发送 CAN 报文 */
    static void control();

    void enable() noexcept override { stop_flag_ = MotorWorkingState::Enabled; }
    void stop() noexcept override { stop_flag_ = MotorWorkingState::Stop; }
    void setRef(float ref) noexcept override { controller_.pid_ref = ref; }
    bool isOnline() const noexcept override { return daemon_.isOnline(); }

    /** @brief 修改电机的外层闭环类型 */
    void outerLoop(CloseLoopType outer_loop) noexcept { settings_.outer_loop_type = outer_loop; }

    /** @brief 切换指定闭环（AngleLoop / SpeedLoop）的反馈数据来源 */
    void changeFeed(CloseLoopType loop, FeedbackSource source) noexcept;

    [[nodiscard]] const Measure &measure() const noexcept { return measure_; }
    [[nodiscard]] MotorType motorType() const noexcept { return motor_type_; }
    [[nodiscard]] float dt() const noexcept { return dt_; }
    [[nodiscard]] uint32_t motorId() const noexcept { return motor_id_; }
    [[nodiscard]] MotorController &controller() noexcept { return controller_; }
    [[nodiscard]] const MotorController &controller() const noexcept { return controller_; }
    [[nodiscard]] MotorControlSetting &settings() noexcept { return settings_; }
    [[nodiscard]] const MotorControlSetting &settings() const noexcept { return settings_; }

private:
    bool assignSenderGroup(bsp::CanDevice::Config &can_cfg);
    void decodeFeedback(const uint8_t *rxbuff);

    static void canRxCallback(bsp::CanDevice *dev);
    static void lostCallback(void *owner);

    Measure measure_{};
    MotorControlSetting settings_{};
    MotorController controller_{};

    bsp::CanDevice can_dev_{};
    Daemon daemon_{};

    uint8_t sender_group_ = 0;
    uint8_t message_num_ = 0;
    uint32_t motor_id_ = 0;
    MotorType motor_type_ = MotorType::None;
    uint32_t feed_cnt_ = 0;
    float dt_ = 0.0f;
    bool initialized_ = false;

    static constexpr std::array<uint32_t, kSenderGroupCount> kSenderTxIds{
        0x1FFU, 0x200U, 0x2FFU,
        0x1FFU, 0x200U, 0x2FFU,
    };

    static std::array<PowerMotor *, kMaxCount> s_instances_;
    static std::size_t s_count_;
    static std::array<PowerMotor, kMaxCount> s_pool_;
    static std::size_t s_pool_used_;

    static std::array<bsp::CanDevice *, kSenderGroupCount> s_sender_devs_;
    static std::array<std::array<uint8_t, bsp::CanDevice::kMaxDataLen>, kSenderGroupCount> s_sender_tx_buff_;
    static std::array<bool, kSenderGroupCount> s_sender_enable_flag_;

    /* 功率模型参数与运行态 */
    static std::array<float, kMaxCount> s_k1_;
    static std::array<float, kMaxCount> s_k2_;
    static std::array<float, kMaxCount> s_constant_;
    static std::array<float, kMaxCount> s_initial_torque_;
    static std::array<float, kMaxCount> s_power_control_out_;
    static std::array<float, kMaxCount> s_initial_give_power_;
    static float s_chassis_max_power_;
    static float s_initial_total_power_;
};

} // namespace mod
