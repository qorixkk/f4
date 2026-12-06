#pragma once

#include "bsp_can.hpp"
#include "daemon.hpp"
#include "motor_def.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief DJI 智能电机（M3508 / M2006 / GM6020）C++20 驱动类
 *
 * 支持 6 组 CAN 分组发送（CAN1/CAN2 × 0x1FF/0x200/0x2FF）、多圈编码器解算、
 * 速度/电流一阶低通滤波、三环串级 PID、前馈、方向翻转及 Daemon 掉线检测。
 * 零动态内存分配（支持成员/栈对象 init() 或静态池 registerInstance()）。
 */
class DjiMotor : public MotorBase {
public:
    static constexpr std::size_t kMaxCount = 12;
    static constexpr std::size_t kSenderGroupCount = 6;

    /* 滤波系数设置为 1.0f 时即关闭滤波 */
    static constexpr float kSpeedSmoothCoef = 0.85f;   // 建议 >= 0.85
    static constexpr float kCurrentSmoothCoef = 0.9f;  // 建议 >= 0.9
    static constexpr float kEcdAngleCoef = 0.043945f;  // 360.0f / 8192.0f

    /** @brief DJI 电机 CAN 反馈测量值 */
    struct Measure {
        uint16_t last_ecd = 0;           // 上一次读取的编码器值
        uint16_t ecd = 0;                // 当前编码器值 (0 ~ 8191)
        float angle_single_round = 0.0f; // 单圈角度 (deg)
        float speed_aps = 0.0f;          // 角速度 (deg/s)
        int16_t real_current = 0;        // 实际电流
        uint8_t temperature = 0;         // 温度 (Celsius)
        float total_angle = 0.0f;        // 多圈累计总角度 (deg)
        int32_t total_round = 0;         // 多圈累计总圈数
    };

    DjiMotor() = default;
    ~DjiMotor() override = default;

    DjiMotor(const DjiMotor &) = delete;
    DjiMotor &operator=(const DjiMotor &) = delete;
    DjiMotor(DjiMotor &&) = delete;
    DjiMotor &operator=(DjiMotor &&) = delete;

    /**
     * @brief 初始化当前电机实例并注册到 CAN 总线、守护任务与静态控制表
     * @attention M3508/M2006 反馈 ID 为 0x200+id，GM6020 反馈 ID 为 0x204+id，注意避免同总线 ID 冲突
     */
    bool init(const MotorInitConfig &config);

    /** @brief 从静态池分配并初始化一个 DjiMotor 实例（无 malloc） */
    static DjiMotor *registerInstance(const MotorInitConfig &config);

    /** @brief RTOS 电机控制任务周期调用：计算所有已注册电机的三环 PID 并分组发送 CAN 报文 */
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

    /* 分组发送表：
     * CAN1: [0]:0x1FF, [1]:0x200, [2]:0x2FF
     * CAN2: [3]:0x1FF, [4]:0x200, [5]:0x2FF
     */
    static constexpr std::array<uint32_t, kSenderGroupCount> kSenderTxIds{
        0x1FFU, 0x200U, 0x2FFU,
        0x1FFU, 0x200U, 0x2FFU,
    };

    static std::array<DjiMotor *, kMaxCount> s_instances_;
    static std::size_t s_count_;
    static std::array<DjiMotor, kMaxCount> s_pool_;
    static std::size_t s_pool_used_;

    static std::array<bsp::CanDevice *, kSenderGroupCount> s_sender_devs_;
    static std::array<std::array<uint8_t, bsp::CanDevice::kMaxDataLen>, kSenderGroupCount> s_sender_tx_buff_;
    static std::array<bool, kSenderGroupCount> s_sender_enable_flag_;
};

} // namespace mod
