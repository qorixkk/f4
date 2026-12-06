/**
 * @file kalman_filter.cpp
 * @brief 基于 ARM CMSIS-DSP 的通用多维卡尔曼滤波器框架实现（纯 C++20）
 */

#include "kalman_filter.hpp"

#include <cstring>

namespace alg {

namespace {

/**
 * @brief 分配并清零 count 个 T 类型元素的连续内存
 */
template <typename T>
T *allocZeroed(size_t count)
{
    if (count == 0)
    {
        return nullptr;
    }
    const size_t bytes = count * sizeof(T);
    auto *ptr = static_cast<T *>(userMalloc(bytes));
    if (ptr != nullptr)
    {
        std::memset(ptr, 0, bytes);
    }
    return ptr;
}

} // namespace

/**
 * @brief 初始化通用多维卡尔曼滤波器矩阵维度并分配全部状态/协方差/临时工作缓冲
 * @param xhat_size 状态向量维度 n
 * @param u_size    控制输入向量维度 m（无控制输入时为 0）
 * @param z_size    量测向量维度 p
 */
void KalmanFilter::init(uint8_t xhat_size, uint8_t u_size, uint8_t z_size)
{
    xhat_size_ = xhat_size;
    u_size_ = u_size;
    z_size_ = z_size;

    measurement_valid_num_ = 0;

    /* 量测配置与映射缓冲区 */
    measurement_map_ = allocZeroed<uint8_t>(z_size);
    measurement_degree_ = allocZeroed<float>(z_size);
    mat_r_diagonal_elements_ = allocZeroed<float>(z_size);
    state_min_variance_ = allocZeroed<float>(xhat_size);
    temp_ = allocZeroed<uint8_t>(z_size);

    /* 滤波输入/输出向量 */
    filtered_value_ = allocZeroed<float>(xhat_size);
    measured_vector_ = allocZeroed<float>(z_size);
    control_vector_ = allocZeroed<float>(u_size);

    /* xhat x(k|k) & xhatminus x(k|k-1) */
    xhat_data_ = allocZeroed<float>(xhat_size);
    matInit(&xhat_, xhat_size_, 1, xhat_data_);

    xhatminus_data_ = allocZeroed<float>(xhat_size);
    matInit(&xhatminus_, xhat_size_, 1, xhatminus_data_);

    if (u_size != 0)
    {
        u_data_ = allocZeroed<float>(u_size);
        matInit(&u_, u_size_, 1, u_data_);
    }

    /* 量测向量 z */
    z_data_ = allocZeroed<float>(z_size);
    matInit(&z_, z_size_, 1, z_data_);

    const size_t xx_size = static_cast<size_t>(xhat_size) * xhat_size;
    const size_t xz_size = static_cast<size_t>(xhat_size) * z_size;
    const size_t zz_size = static_cast<size_t>(z_size) * z_size;

    /* 协方差矩阵 P(k|k) & P(k|k-1) */
    p_data_ = allocZeroed<float>(xx_size);
    matInit(&p_, xhat_size_, xhat_size_, p_data_);

    pminus_data_ = allocZeroed<float>(xx_size);
    matInit(&pminus_, xhat_size_, xhat_size_, pminus_data_);

    /* 状态转移矩阵 F & FT */
    f_data_ = allocZeroed<float>(xx_size);
    ft_data_ = allocZeroed<float>(xx_size);
    matInit(&f_, xhat_size_, xhat_size_, f_data_);
    matInit(&ft_, xhat_size_, xhat_size_, ft_data_);

    if (u_size != 0)
    {
        b_data_ = allocZeroed<float>(static_cast<size_t>(xhat_size) * u_size);
        matInit(&b_, xhat_size_, u_size_, b_data_);
    }

    /* 观测矩阵 H & HT */
    h_data_ = allocZeroed<float>(xz_size);
    ht_data_ = allocZeroed<float>(xz_size);
    matInit(&h_, z_size_, xhat_size_, h_data_);
    matInit(&ht_, xhat_size_, z_size_, ht_data_);

    /* 过程噪声 Q & 观测噪声 R & 卡尔曼增益 K */
    q_data_ = allocZeroed<float>(xx_size);
    matInit(&q_, xhat_size_, xhat_size_, q_data_);

    r_data_ = allocZeroed<float>(zz_size);
    matInit(&r_, z_size_, z_size_, r_data_);

    k_data_ = allocZeroed<float>(xz_size);
    matInit(&k_, xhat_size_, z_size_, k_data_);

    /* 新息协方差 S 与中间临时矩阵/向量缓冲 */
    s_data_ = allocZeroed<float>(xx_size);
    temp_matrix_data_ = allocZeroed<float>(xx_size);
    temp_matrix1_data_ = allocZeroed<float>(xx_size);
    temp_vector_data_ = allocZeroed<float>(xhat_size);
    temp_vector1_data_ = allocZeroed<float>(xhat_size);
    matInit(&s_, xhat_size_, xhat_size_, s_data_);
    matInit(&temp_matrix_, xhat_size_, xhat_size_, temp_matrix_data_);
    matInit(&temp_matrix1_, xhat_size_, xhat_size_, temp_matrix1_data_);
    matInit(&temp_vector_, xhat_size_, 1, temp_vector_data_);
    matInit(&temp_vector1_, xhat_size_, 1, temp_vector1_data_);

    skip_eq1_ = false;
    skip_eq2_ = false;
    skip_eq3_ = false;
    skip_eq4_ = false;
    skip_eq5_ = false;
}

/**
 * @brief 采集本拍量测向量 z 与控制输入向量 u（若启用自动维数调整则同步裁剪 H/K/R）
 */
void KalmanFilter::measure()
{
    if (use_auto_adjustment_)
    {
        adjustHKR();
    }
    else
    {
        std::memcpy(z_data_, measured_vector_, sizeof(float) * z_size_);
        std::memset(measured_vector_, 0, sizeof(float) * z_size_);
    }

    if (u_size_ > 0 && u_data_ != nullptr && control_vector_ != nullptr)
    {
        std::memcpy(u_data_, control_vector_, sizeof(float) * u_size_);
    }
}

/**
 * @brief 方程 1：先验状态预测 xhat(k|k-1) = F * xhat(k-1|k-1) (+ B * u)
 */
void KalmanFilter::xhatMinusUpdate()
{
    if (skip_eq1_)
    {
        return;
    }

    if (u_size_ > 0)
    {
        temp_vector_.numRows = xhat_size_;
        temp_vector_.numCols = 1;
        mat_status_ = static_cast<int8_t>(matMultiply(&f_, &xhat_, &temp_vector_));
        temp_vector1_.numRows = xhat_size_;
        temp_vector1_.numCols = 1;
        mat_status_ = static_cast<int8_t>(matMultiply(&b_, &u_, &temp_vector1_));
        mat_status_ = static_cast<int8_t>(matAdd(&temp_vector_, &temp_vector1_, &xhatminus_));
    }
    else
    {
        mat_status_ = static_cast<int8_t>(matMultiply(&f_, &xhat_, &xhatminus_));
    }
}

/**
 * @brief 方程 2：先验协方差预测 P(k|k-1) = F * P(k-1|k-1) * F^T + Q
 */
void KalmanFilter::pminusUpdate()
{
    if (skip_eq2_)
    {
        return;
    }

    mat_status_ = static_cast<int8_t>(matTranspose(&f_, &ft_));
    mat_status_ = static_cast<int8_t>(matMultiply(&f_, &p_, &pminus_));
    temp_matrix_.numRows = pminus_.numRows;
    temp_matrix_.numCols = ft_.numCols;
    mat_status_ = static_cast<int8_t>(matMultiply(&pminus_, &ft_, &temp_matrix_));
    mat_status_ = static_cast<int8_t>(matAdd(&temp_matrix_, &q_, &pminus_));
}

/**
 * @brief 方程 3：计算最优卡尔曼增益 K = P(k|k-1) * H^T * (H * P(k|k-1) * H^T + R)^{-1}
 */
void KalmanFilter::setK()
{
    if (skip_eq3_)
    {
        return;
    }

    mat_status_ = static_cast<int8_t>(matTranspose(&h_, &ht_));
    temp_matrix_.numRows = h_.numRows;
    temp_matrix_.numCols = pminus_.numCols;
    mat_status_ = static_cast<int8_t>(matMultiply(&h_, &pminus_, &temp_matrix_));
    temp_matrix1_.numRows = temp_matrix_.numRows;
    temp_matrix1_.numCols = ht_.numCols;
    mat_status_ = static_cast<int8_t>(matMultiply(&temp_matrix_, &ht_, &temp_matrix1_));
    s_.numRows = r_.numRows;
    s_.numCols = r_.numCols;
    mat_status_ = static_cast<int8_t>(matAdd(&temp_matrix1_, &r_, &s_));
    mat_status_ = static_cast<int8_t>(matInverse(&s_, &temp_matrix1_));
    temp_matrix_.numRows = pminus_.numRows;
    temp_matrix_.numCols = ht_.numCols;
    mat_status_ = static_cast<int8_t>(matMultiply(&pminus_, &ht_, &temp_matrix_));
    mat_status_ = static_cast<int8_t>(matMultiply(&temp_matrix_, &temp_matrix1_, &k_));
}

/**
 * @brief 方程 4：后验状态融合 xhat(k|k) = xhat(k|k-1) + K * (z - H * xhat(k|k-1))
 */
void KalmanFilter::xhatUpdate()
{
    if (skip_eq4_)
    {
        return;
    }

    temp_vector_.numRows = h_.numRows;
    temp_vector_.numCols = 1;
    mat_status_ = static_cast<int8_t>(matMultiply(&h_, &xhatminus_, &temp_vector_));
    temp_vector1_.numRows = z_.numRows;
    temp_vector1_.numCols = 1;
    mat_status_ = static_cast<int8_t>(matSubtract(&z_, &temp_vector_, &temp_vector1_));
    temp_vector_.numRows = k_.numRows;
    temp_vector_.numCols = 1;
    mat_status_ = static_cast<int8_t>(matMultiply(&k_, &temp_vector1_, &temp_vector_));
    mat_status_ = static_cast<int8_t>(matAdd(&xhatminus_, &temp_vector_, &xhat_));
}

/**
 * @brief 方程 5：后验协方差更新 P(k|k) = (I - K * H) * P(k|k-1)
 */
void KalmanFilter::pUpdate()
{
    if (skip_eq5_)
    {
        return;
    }

    temp_matrix_.numRows = k_.numRows;
    temp_matrix_.numCols = h_.numCols;
    temp_matrix1_.numRows = temp_matrix_.numRows;
    temp_matrix1_.numCols = pminus_.numCols;
    mat_status_ = static_cast<int8_t>(matMultiply(&k_, &h_, &temp_matrix_));
    mat_status_ = static_cast<int8_t>(matMultiply(&temp_matrix_, &pminus_, &temp_matrix1_));
    mat_status_ = static_cast<int8_t>(matSubtract(&pminus_, &temp_matrix1_, &p_));
}

/**
 * @brief 执行完整一拍标准卡尔曼滤波流程（含 7 处用户钩子回调与对角最小方差钳位）
 * @return 指向本拍后验状态数组 filtered_value_ 的指针
 */
float *KalmanFilter::update()
{
    /* 0. 获取量测信息 */
    measure();
    if (user_func0_ != nullptr)
    {
        user_func0_(*this, user_ctx_);
    }

    /* 1. 先验状态预测 */
    xhatMinusUpdate();
    if (user_func1_ != nullptr)
    {
        user_func1_(*this, user_ctx_);
    }

    /* 2. 先验协方差预测 */
    pminusUpdate();
    if (user_func2_ != nullptr)
    {
        user_func2_(*this, user_ctx_);
    }

    if (measurement_valid_num_ != 0 || !use_auto_adjustment_)
    {
        /* 3. 卡尔曼增益 */
        setK();
        if (user_func3_ != nullptr)
        {
            user_func3_(*this, user_ctx_);
        }

        /* 4. 后验状态融合 */
        xhatUpdate();
        if (user_func4_ != nullptr)
        {
            user_func4_(*this, user_ctx_);
        }

        /* 5. 后验协方差更新 */
        pUpdate();
    }
    else
    {
        /* 无有效量测，仅预测 */
        std::memcpy(xhat_data_, xhatminus_data_, sizeof(float) * xhat_size_);
        std::memcpy(p_data_, pminus_data_, sizeof(float) * xhat_size_ * xhat_size_);
    }

    if (user_func5_ != nullptr)
    {
        user_func5_(*this, user_ctx_);
    }

    /* 最小方差钳位，防止滤波器过度收敛 */
    for (uint8_t i = 0; i < xhat_size_; ++i)
    {
        if (p_data_[i * xhat_size_ + i] < state_min_variance_[i])
        {
            p_data_[i * xhat_size_ + i] = state_min_variance_[i];
        }
    }

    std::memcpy(filtered_value_, xhat_data_, sizeof(float) * xhat_size_);

    if (user_func6_ != nullptr)
    {
        user_func6_(*this, user_ctx_);
    }

    return filtered_value_;
}

/**
 * @brief 动态筛选非零有效量测分量，并按有效量测数压缩重建 z、H、HT、R、K 的运行维度
 */
void KalmanFilter::adjustHKR()
{
    measurement_valid_num_ = 0;

    std::memcpy(z_data_, measured_vector_, sizeof(float) * z_size_);
    std::memset(measured_vector_, 0, sizeof(float) * z_size_);

    std::memset(r_data_, 0, sizeof(float) * z_size_ * z_size_);
    std::memset(h_data_, 0, sizeof(float) * xhat_size_ * z_size_);

    for (uint8_t i = 0; i < z_size_; ++i)
    {
        if (z_data_[i] != 0.0f)
        {
            z_data_[measurement_valid_num_] = z_data_[i];
            temp_[measurement_valid_num_] = i;
            h_data_[xhat_size_ * measurement_valid_num_ + measurement_map_[i] - 1] =
                measurement_degree_[i];
            ++measurement_valid_num_;
        }
    }

    for (uint8_t i = 0; i < measurement_valid_num_; ++i)
    {
        r_data_[i * measurement_valid_num_ + i] = mat_r_diagonal_elements_[temp_[i]];
    }

    h_.numRows = measurement_valid_num_;
    h_.numCols = xhat_size_;
    ht_.numRows = xhat_size_;
    ht_.numCols = measurement_valid_num_;
    r_.numRows = measurement_valid_num_;
    r_.numCols = measurement_valid_num_;
    k_.numRows = xhat_size_;
    k_.numCols = measurement_valid_num_;
    z_.numRows = measurement_valid_num_;
}

} // namespace alg
