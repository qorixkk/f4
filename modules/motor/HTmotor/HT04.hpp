#pragma once

#include "alg_pid.hpp"
#include "bsp_can.hpp"
#include "cmsis_os.h"
#include "daemon.hpp"
#include "motor_def.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

/**
 * @brief 海泰 HT04 电机 C++20 驱动类
 *
 * 零动态内存分配：支持成员/栈对象 init() 初始化，也支持静态池 registerInstance() 注册。
 */
class HtMotor : public MotorBase {
public:
    static constexpr std::size_t kMaxCount = 4;
    static constexpr float kCurrentSmoothCoef = 0.9f;
    static constexpr std::size_t kSpeedBufferSize = 5;
    static constexpr float kSpeedBias = -0.0109901428f; /**< 电机速度偏差（rad/s） */
    static constexpr float kTorqueCoef = 3.5f;          /**< 扭矩系数（N·m/A） */

    static constexpr float kPosMin = -95.5f;   /**< 位置下限（rad） */
    static constexpr float kPosMax = 95.5f;    /**< 位置上限（rad） */
    static constexpr float kVelMin = -45.0f;   /**< 速度下限（rad/s） */
    static constexpr float kVelMax = 45.0f;    /**< 速度上限（rad/s） */
    static constexpr float kTorqueMin = -18.0f; /**< 力矩下限（N·m） */
    static constexpr float kTorqueMax = 18.0f;  /**< 力矩上限（N·m） */
    static constexpr float kKpMin = 0.0f;
    static constexpr float kKpMax = 500.0f;
    static constexpr float kKdMin = 0.0f;
    static constexpr float kKdMax = 5.0f;

    /** @brief HT 电机模式指令（初始化时自动进入 MotorMode） */
    enum class Mode : uint8_t {
        MotorMode    = 0xFC, /**< 使能，响应控制指令 */
        ResetMode    = 0xFD, /**< 停止/复位 */
        ZeroPosition = 0xFE, /**< 将当前位置设为编码器零位 */
    };

    /** @brief HT04 反馈测量量 */
    struct Measure {
        float total_angle = 0.0f; /**< 多圈角度，范围 [-95.5, 95.5] rad */
        float last_angle = 0.0f;

        float speed_rads = 0.0f;
        float speed_buff[kSpeedBufferSize]{};

        float real_current = 0.0f;

        float feed_dt = 0.0f;
        uint32_t feed_cnt = 0;
    };

    HtMotor() = default;
    ~HtMotor() override = default;

    HtMotor(const HtMotor &) = delete;
    HtMotor &operator=(const HtMotor &) = delete;
    HtMotor(HtMotor &&) = delete;
    HtMotor &operator=(HtMotor &&) = delete;

    /** @brief 初始化并注册当前 HT04 电机对象 */
    bool init(const MotorInitConfig &config);

    /** @brief 从静态池分配并初始化一个 HT04 电机实例 */
    static HtMotor *registerInstance(const MotorInitConfig &config);

    /** @brief 启动电机 */
    void enable() noexcept override;

    /** @brief 停止电机，输出力矩清零 */
    void stop() noexcept override;

    /** @brief 设定最外环控制参考值 */
    void setRef(float ref) noexcept override;

    /** @brief 查询电机是否在线 */
    [[nodiscard]] bool isOnline() const noexcept override;

    /** @brief 修改最外层闭环类型 */
    void setOuterLoop(CloseLoopType type) noexcept;

    /** @brief 发送模式指令帧 [0xFF x 7, cmd] 并恢复零控制帧头 */
    void setMode(Mode cmd);

    /** @brief 将当前编码器位置标定为零位 */
    void calibEncoder();

    /** @brief 获取最新反馈测量值 */
    [[nodiscard]] const Measure &measure() const noexcept { return measure_; }

    /** @brief 为每个已注册 HT 电机创建独立 FreeRTOS 控制任务（在 motortask 死循环前调用） */
    static void controlInit();

    /** @brief 同步遍历所有已注册 HT 电机执行一次控制计算与 CAN 发送 */
    static void control();

private:
    static uint16_t floatToUint(float x, float x_min, float x_max, uint8_t bits) noexcept;
    static float uintToFloat(int x_int, float x_min, float x_max, int bits) noexcept;
    static void decodeCallback(bsp::CanDevice *motor_can);
    static void lostCallback(void *motor_ptr);
    [[noreturn]] static void taskEntry(void const *argument);

    void decode(const uint8_t *rx_buff);
    void onLost();
    void controlStep();

    Measure measure_{};
    MotorControlSetting motor_settings_{};
    MotorController controller_{};

    bsp::CanDevice can_device_{};
    Daemon daemon_{};
    uint32_t lost_cnt_ = 0;
    bool registered_ = false;

    static std::array<HtMotor *, kMaxCount> s_instances_;
    static std::size_t s_count_;
    static std::array<HtMotor, kMaxCount> s_pool_;
    static std::size_t s_pool_used_;
    static std::array<osThreadId, kMaxCount> s_task_handles_;
    static std::array<uint8_t, 6> s_zero_buff_;
};

} // namespace mod
