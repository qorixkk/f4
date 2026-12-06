#pragma once

#include "alg_pid.hpp"
#include "bsp_can.hpp"
#include "daemon.hpp"
#include "motor_def.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief 瓴控 LK9025 电机 C++20 驱动类
 *
 * 支持最多 4 个电机挂载在同一条 CAN 总线上使用多电机指令（0x280）同步控制。
 * 零动态内存分配：支持成员/栈对象 init() 初始化，也支持静态池 registerInstance() 注册。
 */
class LkMotor : public MotorBase {
public:
    static constexpr std::size_t kMaxCount = 4;            /**< 单总线多电机指令最大数量 */
    static constexpr int16_t kCurrentMin = -2000;          /**< 电流设定下限 */
    static constexpr int16_t kCurrentMax = 2000;           /**< 电流设定上限 */
    static constexpr float kCurrentSmoothCoef = 0.9f;      /**< 电流低通滤波系数 */
    static constexpr float kSpeedSmoothCoef = 0.85f;       /**< 速度低通滤波系数 */
    static constexpr int kReductionRatioDriven = 1;        /**< 减速比 */
    static constexpr float kEcdAngleCoef = 360.0f / 65536.0f; /**< 编码器值转角度系数（deg/cnt） */
    static constexpr float kCurrentTorqueCoef = 0.00512f;  /**< 电流设定值转扭矩系数（16T） */
    static constexpr uint32_t kMultiMotorTxId = 0x280U;    /**< 多电机控制帧标准 ID */
    static constexpr uint32_t kRxBaseId = 0x140U;          /**< 电机反馈帧基址 ID */

    /** @brief LK9025 反馈测量量 */
    struct Measure {
        uint16_t last_ecd = 0;          /**< 上一次编码器值 */
        uint16_t ecd = 0;               /**< 当前编码器值 */
        float angle_single_round = 0.0f; /**< 单圈角度（deg） */
        float speed_rads = 0.0f;        /**< 转速（rad/s） */
        int16_t real_current = 0;       /**< 实际电流 */
        uint8_t temperature = 0;        /**< 电机温度（°C） */

        float total_angle = 0.0f;       /**< 多圈累计角度（deg） */
        int32_t total_round = 0;        /**< 累计圈数 */

        float feed_dt = 0.0f;
        uint32_t feed_dwt_cnt = 0;
    };

    LkMotor() = default;
    ~LkMotor() override = default;

    LkMotor(const LkMotor &) = delete;
    LkMotor &operator=(const LkMotor &) = delete;
    LkMotor(LkMotor &&) = delete;
    LkMotor &operator=(LkMotor &&) = delete;

    /** @brief 初始化并注册当前 LK9025 电机对象 */
    bool init(const MotorInitConfig &config);

    /** @brief 从静态池分配并初始化一个 LK9025 电机实例 */
    static LkMotor *registerInstance(const MotorInitConfig &config);

    /** @brief 启动电机 */
    void enable() noexcept override;

    /** @brief 停止电机，对应通道发送电流清零 */
    void stop() noexcept override;

    /** @brief 设定最外环控制参考值 */
    void setRef(float ref) noexcept override;

    /** @brief 查询电机是否在线 */
    [[nodiscard]] bool isOnline() const noexcept override;

    /** @brief 修改最外层闭环类型 */
    void setOuterLoop(CloseLoopType type) noexcept;

    /** @brief 获取最新反馈测量值 */
    [[nodiscard]] const Measure &measure() const noexcept { return measure_; }

    /** @brief 为所有已注册 LK 电机计算三环 PID 并通过 0x280 多电机帧发送电流 */
    static void control();

private:
    static void decodeCallback(bsp::CanDevice *motor_can);
    static void lostCallback(void *motor_ptr);

    void decode(const uint8_t *rx_buff);
    void onLost();

    Measure measure_{};
    MotorControlSetting motor_settings_{};
    MotorController controller_{};

    uint8_t motor_id_ = 0; /**< 电机 ID（1..4） */
    bsp::CanDevice can_device_{};
    Daemon daemon_{};
    bool registered_ = false;

    static std::array<LkMotor *, kMaxCount> s_instances_;
    static std::size_t s_count_;
    static std::array<LkMotor, kMaxCount> s_pool_;
    static std::size_t s_pool_used_;
    static bsp::CanDevice *s_sender_device_;
};

} // namespace mod
