/**
 * @file kalman_filter.hpp
 * @brief 基于 ARM CMSIS-DSP 的通用多维卡尔曼滤波器框架（纯 C++20）
 *
 * 支持特性：
 *   1. 标准线性卡尔曼滤波器完整五步迭代；
 *   2. 多传感器异频采样下的 H/K/R 矩阵维度动态自适应调整（useAutoAdjustment）；
 *   3. 状态协方差最小方差钳位（stateMinVariance），防止滤波器过度收敛失去跟踪能力；
 *   4. 7 个阶段用户扩展钩子回调（userFunc0 ~ userFunc6）与 skipEq1~5 标志，
 *      支持无额外堆开销地扩展为 EKF（如 QuaternionEkf）、UKF、ESKF 等非线性滤波器。
 */

#pragma once

#include "user_lib.hpp"

#include <cstdint>

namespace alg {

class KalmanFilter {
public:
    /** @brief 用户扩展钩子函数指针类型（带用户上下文指针，支持多实例） */
    using UserFunc = void (*)(KalmanFilter &kf, void *ctx);

    KalmanFilter() = default;

    /**
     * @brief 初始化卡尔曼滤波器并按指定维度动态分配所有矩阵与缓存空间
     * @param xhat_size 状态向量维度
     * @param u_size    控制向量维度（无控制输入时填 0）
     * @param z_size    观测量维度
     */
    void init(uint8_t xhat_size, uint8_t u_size, uint8_t z_size);

    /** @brief 阶段 0：搬运量测与控制向量；开启自动调整时动态压缩 H/K/R 矩阵 */
    void measure();

    /** @brief 阶段 1（方程 1）：先验状态预测 xhat'(k) = F * xhat(k-1) + B * u(k) */
    void xhatMinusUpdate();

    /** @brief 阶段 2（方程 2）：先验误差协方差 P'(k) = F * P(k-1) * F^T + Q */
    void pminusUpdate();

    /** @brief 阶段 3（方程 3）：卡尔曼增益 K(k) = P'(k) * H^T * inv(H * P'(k) * H^T + R) */
    void setK();

    /** @brief 阶段 4（方程 4）：后验状态更新 xhat(k) = xhat'(k) + K(k) * (z(k) - H * xhat'(k)) */
    void xhatUpdate();

    /** @brief 阶段 5（方程 5）：后验误差协方差 P(k) = P'(k) - K(k) * H * P'(k) */
    void pUpdate();

    /**
     * @brief 执行一次完整的卡尔曼滤波周期更新（五步迭代 + 钩子回调 + 最小方差钳位）
     * @return 指向后验状态估计数组（长度 xhatSize()）的指针
     */
    float *update();

    /* ======================= 配置与钩子接口 ======================= */

    void setUseAutoAdjustment(bool enable) { use_auto_adjustment_ = enable; }
    bool useAutoAdjustment() const { return use_auto_adjustment_; }

    void setSkipEq1(bool skip) { skip_eq1_ = skip; }
    void setSkipEq2(bool skip) { skip_eq2_ = skip; }
    void setSkipEq3(bool skip) { skip_eq3_ = skip; }
    void setSkipEq4(bool skip) { skip_eq4_ = skip; }
    void setSkipEq5(bool skip) { skip_eq5_ = skip; }

    void setUserContext(void *ctx) { user_ctx_ = ctx; }
    void setUserFunc0(UserFunc fn) { user_func0_ = fn; }
    void setUserFunc1(UserFunc fn) { user_func1_ = fn; }
    void setUserFunc2(UserFunc fn) { user_func2_ = fn; }
    void setUserFunc3(UserFunc fn) { user_func3_ = fn; }
    void setUserFunc4(UserFunc fn) { user_func4_ = fn; }
    void setUserFunc5(UserFunc fn) { user_func5_ = fn; }
    void setUserFunc6(UserFunc fn) { user_func6_ = fn; }

    /* ======================= 维度与状态查询 ======================= */

    uint8_t xhatSize() const { return xhat_size_; }
    uint8_t uSize() const { return u_size_; }
    uint8_t zSize() const { return z_size_; }
    uint8_t measurementValidNum() const { return measurement_valid_num_; }

    int8_t matStatus() const { return mat_status_; }
    void setMatStatus(int8_t status) { mat_status_ = status; }

    /* ======================= 数据缓冲区访问 ======================= */

    float *filteredValue() { return filtered_value_; }
    const float *filteredValue() const { return filtered_value_; }
    float *measuredVector() { return measured_vector_; }
    float *controlVector() { return control_vector_; }

    uint8_t *measurementMap() { return measurement_map_; }
    float *measurementDegree() { return measurement_degree_; }
    float *matRDiagonalElements() { return mat_r_diagonal_elements_; }
    float *stateMinVariance() { return state_min_variance_; }

    float *xhatData() { return xhat_data_; }
    float *xhatMinusData() { return xhatminus_data_; }
    float *uData() { return u_data_; }
    float *zData() { return z_data_; }
    float *pData() { return p_data_; }
    float *pMinusData() { return pminus_data_; }
    float *fData() { return f_data_; }
    float *fTData() { return ft_data_; }
    float *bData() { return b_data_; }
    float *hData() { return h_data_; }
    float *hTData() { return ht_data_; }
    float *qData() { return q_data_; }
    float *rData() { return r_data_; }
    float *kData() { return k_data_; }
    float *sData() { return s_data_; }
    float *tempMatrixData() { return temp_matrix_data_; }
    float *tempMatrix1Data() { return temp_matrix1_data_; }
    float *tempVectorData() { return temp_vector_data_; }
    float *tempVector1Data() { return temp_vector1_data_; }

    /* ======================= CMSIS-DSP 矩阵句柄访问 ======================= */

    Mat &xhat() { return xhat_; }
    Mat &xhatMinus() { return xhatminus_; }
    Mat &u() { return u_; }
    Mat &z() { return z_; }
    Mat &P() { return p_; }
    Mat &Pminus() { return pminus_; }
    Mat &F() { return f_; }
    Mat &FT() { return ft_; }
    Mat &B() { return b_; }
    Mat &H() { return h_; }
    Mat &HT() { return ht_; }
    Mat &Q() { return q_; }
    Mat &R() { return r_; }
    Mat &K() { return k_; }
    Mat &S() { return s_; }
    Mat &tempMatrix() { return temp_matrix_; }
    Mat &tempMatrix1() { return temp_matrix1_; }
    Mat &tempVector() { return temp_vector_; }
    Mat &tempVector1() { return temp_vector1_; }

private:
    /** @brief 自动调整模式下根据有效量测动态压缩 z、H、R、K 矩阵及其维数 */
    void adjustHKR();

    float *filtered_value_ = nullptr;
    float *measured_vector_ = nullptr;
    float *control_vector_ = nullptr;

    uint8_t xhat_size_ = 0;
    uint8_t u_size_ = 0;
    uint8_t z_size_ = 0;

    bool use_auto_adjustment_ = false;
    uint8_t measurement_valid_num_ = 0;

    uint8_t *measurement_map_ = nullptr;
    float *measurement_degree_ = nullptr;
    float *mat_r_diagonal_elements_ = nullptr;
    float *state_min_variance_ = nullptr;
    uint8_t *temp_ = nullptr;

    bool skip_eq1_ = false;
    bool skip_eq2_ = false;
    bool skip_eq3_ = false;
    bool skip_eq4_ = false;
    bool skip_eq5_ = false;

    Mat xhat_{};
    Mat xhatminus_{};
    Mat u_{};
    Mat z_{};
    Mat p_{};
    Mat pminus_{};
    Mat f_{};
    Mat ft_{};
    Mat b_{};
    Mat h_{};
    Mat ht_{};
    Mat q_{};
    Mat r_{};
    Mat k_{};
    Mat s_{};
    Mat temp_matrix_{};
    Mat temp_matrix1_{};
    Mat temp_vector_{};
    Mat temp_vector1_{};

    int8_t mat_status_ = 0;

    void *user_ctx_ = nullptr;
    UserFunc user_func0_ = nullptr;
    UserFunc user_func1_ = nullptr;
    UserFunc user_func2_ = nullptr;
    UserFunc user_func3_ = nullptr;
    UserFunc user_func4_ = nullptr;
    UserFunc user_func5_ = nullptr;
    UserFunc user_func6_ = nullptr;

    float *xhat_data_ = nullptr;
    float *xhatminus_data_ = nullptr;
    float *u_data_ = nullptr;
    float *z_data_ = nullptr;
    float *p_data_ = nullptr;
    float *pminus_data_ = nullptr;
    float *f_data_ = nullptr;
    float *ft_data_ = nullptr;
    float *b_data_ = nullptr;
    float *h_data_ = nullptr;
    float *ht_data_ = nullptr;
    float *q_data_ = nullptr;
    float *r_data_ = nullptr;
    float *k_data_ = nullptr;
    float *s_data_ = nullptr;
    float *temp_matrix_data_ = nullptr;
    float *temp_matrix1_data_ = nullptr;
    float *temp_vector_data_ = nullptr;
    float *temp_vector1_data_ = nullptr;
};

} // namespace alg
