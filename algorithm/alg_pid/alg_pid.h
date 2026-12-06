/**
 * @file alg_pid.h
 * @brief 带一阶 IIR 微分滤波的增强版 PID (纯 C 移植自 H7_BSP)
 */

#ifndef ALG_PID_H
#define ALG_PID_H

#include "alg_common.h"
#include "alg_filter_iir.h"

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief 选择微分项的差分来源。 */
typedef enum
{
    ALG_PID_D_FIRST_DISABLE = 0, /**< 常规微分，取本次误差减上次误差，两者均已做死区处理。 */
    ALG_PID_D_FIRST_ENABLE = 1,  /**< 微分先行，取上次测量值减本次测量值，目标跳变不会直接引起微分冲击。 */
} ALG_PID_D_First_e;

/** @brief 传给 ALG_PID_Init 的配置。函数将这些参数复制到 PID 实例。 */
typedef struct
{
    float k_p;                  /**< 比例增益，乘以死区处理后的当前误差，得到比例输出。 */
    float k_i;                  /**< 积分增益，乘以累计误差，得到积分输出。设为 0 后，下次有效计算会清空积分。 */
    float k_d;                  /**< 微分增益，乘以变化率，得到微分输出。启用滤波时使用滤波后的变化率。 */
    float k_f;                  /**< 前馈增益，乘以本次与上次目标值之差，按每周期增量计算。 */
    float i_out_max;            /**< 积分项输出的幅值上限，与输出同单位。设为 0 关闭积分限幅。 */
    float out_max;              /**< 各项相加后的总输出幅值上限。设为 0 关闭总输出限幅。 */
    float d_t;                  /**< 两次计算之间的固定时间间隔，单位为秒，必须大于 0。例如 1 ms 填 0.001f。 */
    float dead_zone;            /**< 非负的误差死区半宽，与测量值同单位。区内误差取 0，区外从误差幅值中扣除此值。 */
    float i_variable_speed_a;   /**< 变速积分内阈值 A。误差幅值不超过 A 时全速积分，A 与 B 同为 0 时关闭变速。 */
    float i_variable_speed_b;   /**< 变速积分外阈值 B。启用时 0 ≤ A < B，从 A 到 B 逐渐减小积分增量，达到 B 后停止累加。 */
    float i_separate_threshold; /**< 积分分离阈值。误差幅值达到该值时清空已累积的积分，设为 0 关闭此功能。 */
    ALG_PID_D_First_e d_first;  /**< 微分模式，选择使用误差变化率或测量值变化率的相反数。 */
    float d_filter_cutoff;      /**< 微分支路一阶低通滤波的截止频率，单位 Hz。设为 0 时直接使用原始变化率。 */
} ALG_PID_Config_t;

/** @brief 一个 PID 实例，保存当前生效的配置和跨周期使用的状态。 */
typedef struct
{
    /* 当前生效的配置参数 */
    float k_p;                  /**< 比例增益，决定当前误差对输出的贡献。 */
    float k_i;                  /**< 积分增益，决定累计误差对输出的贡献。 */
    float k_d;                  /**< 微分增益，决定变化率对输出的贡献。 */
    float k_f;                  /**< 前馈增益，决定每周期目标增量对输出的贡献。 */
    float i_out_max;            /**< 积分项的输出幅值上限，0 表示关闭限幅。 */
    float out_max;              /**< 总输出的幅值上限，0 表示关闭限幅。 */
    float d_t;                  /**< 固定控制周期，单位为秒，用于误差积分和微分。 */
    float dead_zone;            /**< 误差死区半宽，与测量值同单位。 */
    float i_variable_speed_a;   /**< 变速积分内阈值，误差幅值超过它时开始减小积分增量。 */
    float i_variable_speed_b;   /**< 变速积分外阈值，启用变速时误差幅值达到它便停止累加。 */
    float i_separate_threshold; /**< 积分分离阈值，启用时达到它便清空累计积分。 */
    ALG_PID_D_First_e d_first;  /**< 当前微分模式，决定使用误差差分还是测量值的反向差分。 */
    float d_filter_cutoff;      /**< 微分低通截止频率，单位 Hz。大于 0 时启用滤波。 */

    /* 内部状态 */
    float target;                 /**< 本次传入的目标值，通过输入检查后记录。 */
    float now;                    /**< 本次传入的实际测量值，与 target 同单位。 */
    float pre_now;                /**< 上一次成功计算的测量值，用于微分先行。 */
    float pre_target;             /**< 上一次成功计算的目标值，用于求本周期的前馈增量。 */
    float pre_out;                /**< 最近一次成功计算的输出副本，每次成功返回时都与 out 相等。 */
    float pre_error;              /**< 上一次成功计算时经死区处理的误差，用于常规微分。 */
    float integral_error;         /**< 随时间累计的误差，已计入变速积分和积分限幅。乘以 k_i 得到积分输出。 */
    float out;                    /**< 最近一次成功计算的最终输出，也是 ALG_PID_Calculate 的返回值。 */
    ALG_IIR_FirstOrder_t d_filter; /**< 微分低通滤波器，其 out 保存滤波后的变化率，随后才乘以 k_d。 */
} ALG_PID_t;

/**
 * @brief 初始化或更新 PID 参数（保留目标、输出与积分/微分历史）
 */
void ALG_PID_Init(ALG_PID_t *pid, const ALG_PID_Config_t *cfg);

/**
 * @brief 清空内部历史状态（用于停机恢复等场景）
 */
void ALG_PID_Reset(ALG_PID_t *pid);

/**
 * @brief 执行一次 PID 计算并返回输出
 */
float ALG_PID_Calculate(ALG_PID_t *pid, float target, float now);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

namespace alg {

/**
 * @brief 带一阶 IIR 微分滤波的增强版 PID 控制器（C++ 接口）
 * @note  过渡期内部复用 ALG_PID_t，与 C 接口共享同一套核心算法且零额外内存开销。
 */
class Pid {
public:
    using DFirst = ALG_PID_D_First_e;

    struct Config {
        float k_p = 0.0f;
        float k_i = 0.0f;
        float k_d = 0.0f;
        float k_f = 0.0f;
        float i_out_max = 0.0f;
        float out_max = 0.0f;
        float d_t = 0.001f;
        float dead_zone = 0.0f;
        float i_variable_speed_a = 0.0f;
        float i_variable_speed_b = 0.0f;
        float i_separate_threshold = 0.0f;
        DFirst d_first = ALG_PID_D_FIRST_DISABLE;
        float d_filter_cutoff = 0.0f;
    };

    Pid() = default;
    explicit Pid(const Config &cfg) { init(cfg); }

    /** @brief 初始化或在线更新参数（保留积分与历史状态） */
    void init(const Config &cfg);

    /** @brief 清空内部历史状态（不改变配置参数） */
    void reset();

    /** @brief 执行一次定周期 PID 计算并返回限幅后的输出 */
    float calculate(float target, float now);

    float out() const { return state_.out; }
    float target() const { return state_.target; }
    float now() const { return state_.now; }
    float integralError() const { return state_.integral_error; }

private:
    ALG_PID_t state_{};
};

} // namespace alg

#endif /* __cplusplus */

#endif /* ALG_PID_H */

