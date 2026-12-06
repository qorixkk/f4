/**
 * @file BMI088driver.cpp
 * @brief BMI088 六轴 IMU 驱动实现，涵盖加速度计/陀螺仪寄存器初始化、零偏标定与数据读取
 */
#include "BMI088driver.hpp"
#include "BMI088reg.hpp"
#include "bsp_dwt.h"
#include "bsp_log.h"

#include <array>
#include <cmath>

namespace mod {

namespace {

/// 寄存器初始化表项（地址、写入值、回读失败错误码）
struct RegInitEntry {
    uint8_t reg;
    uint8_t value;
    Bmi088Error error;
};

/// 加速度计初始化寄存器表：上电、进入活动模式、800Hz 正常采样、±6g 量程、INT1 数据就绪中断
constexpr std::array<RegInitEntry, Bmi088::kWriteAccelRegNum> kAccelInitTable = {{
    {bmi088_reg::kAccPwrCtrl,
     bmi088_reg::kAccEnableAccOn,
     Bmi088Error::AccPwrCtrlError},
    {bmi088_reg::kAccPwrConf,
     bmi088_reg::kAccPwrActiveMode,
     Bmi088Error::AccPwrConfError},
    {bmi088_reg::kAccConf,
     static_cast<uint8_t>(bmi088_reg::kAccNormal | bmi088_reg::kAcc800Hz | bmi088_reg::kAccConfMustSet),
     Bmi088Error::AccConfError},
    {bmi088_reg::kAccRange,
     bmi088_reg::kAccRange6g,
     Bmi088Error::AccRangeError},
    {bmi088_reg::kInt1IoCtrl,
     static_cast<uint8_t>(bmi088_reg::kAccInt1IoEnable | bmi088_reg::kAccInt1GpioPp | bmi088_reg::kAccInt1GpioLow),
     Bmi088Error::Int1IoCtrlError},
    {bmi088_reg::kIntMapData,
     bmi088_reg::kAccInt1DrdyInterrupt,
     Bmi088Error::IntMapDataError},
}};

/// 陀螺仪初始化寄存器表：±2000dps 量程、2000Hz ODR / 230Hz 带宽、正常模式、INT3 数据就绪中断
constexpr std::array<RegInitEntry, Bmi088::kWriteGyroRegNum> kGyroInitTable = {{
    {bmi088_reg::kGyroRange,
     bmi088_reg::kGyro2000,
     Bmi088Error::GyroRangeError},
    {bmi088_reg::kGyroBandwidth,
     static_cast<uint8_t>(bmi088_reg::kGyro2000_230Hz | bmi088_reg::kGyroBandwidthMustSet),
     Bmi088Error::GyroBandwidthError},
    {bmi088_reg::kGyroLpm1,
     bmi088_reg::kGyroNormalMode,
     Bmi088Error::GyroLpm1Error},
    {bmi088_reg::kGyroCtrl,
     bmi088_reg::kDrdyOn,
     Bmi088Error::GyroCtrlError},
    {bmi088_reg::kGyroInt3Int4IoConf,
     static_cast<uint8_t>(bmi088_reg::kGyroInt3GpioPp | bmi088_reg::kGyroInt3GpioLow),
     Bmi088Error::GyroInt3Int4IoConfError},
    {bmi088_reg::kGyroInt3Int4IoMap,
     bmi088_reg::kGyroDrdyIoInt3,
     Bmi088Error::GyroInt3Int4IoMapError},
}};

/**
 * @brief 将高/低字节拼接为 16 位有符号整数
 */
inline int16_t combineInt16(uint8_t high, uint8_t low) noexcept
{
    return static_cast<int16_t>((static_cast<uint16_t>(high) << 8U) | low);
}

/**
 * @brief 按 BMI088 11 位补码格式解码片上温度（分辨率 0.125 °C，零点偏移 23 °C）
 */
inline float decodeTemp(uint8_t temp_msb, uint8_t temp_lsb) noexcept
{
    int16_t raw = static_cast<int16_t>((static_cast<uint16_t>(temp_msb) << 3U) | (temp_lsb >> 5U));
    // 11 位有符号数符号扩展：大于 1023 表示负数
    if (raw > 1023)
    {
        raw -= 2048;
    }
    return static_cast<float>(raw) * Bmi088::kTempFactor + Bmi088::kTempOffset;
}

} // namespace

/**
 * @brief 使用默认片选引脚配置通过 SPI 句柄初始化 BMI088
 */
Bmi088Error Bmi088::init(SPI_HandleTypeDef *spi_handle, bool calibrate)
{
    Bmi088Bus::Config cfg{};
    cfg.spi_handle = spi_handle;
    return init(cfg, calibrate);
}

/**
 * @brief 初始化 BMI088 总线、加速度计与陀螺仪寄存器，并按需执行静止零偏标定
 */
Bmi088Error Bmi088::init(const Bmi088Bus::Config &bus_config, bool calibrate)
{
    bus_.init(bus_config);

    Bmi088Error error = Bmi088Error::NoError;
    error |= accelInit();
    error |= gyroInit();

    if (calibrate)
    {
        calibrateOffset();
    }
    else
    {
        applyOfflineCalibration();
        data_.accel_scale = 9.81f / data_.g_norm;
    }

    return error;
}

/**
 * @brief 应用预置的离线标定参数（当跳过上电标定或标定超时时使用）
 */
void Bmi088::applyOfflineCalibration() noexcept
{
    data_.gyro_offset[0] = kDefaultGxOffset;
    data_.gyro_offset[1] = kDefaultGyOffset;
    data_.gyro_offset[2] = kDefaultGzOffset;
    data_.g_norm = kDefaultGNorm;
    data_.temp_when_cali = 40.0f;
}

/**
 * @brief 上电静止零偏与重力模长标定，支持晃动中断重试及 12s 超时回退离线参数
 */
void Bmi088::calibrateOffset()
{
    constexpr uint16_t kCaliTimes = 6000;
    uint8_t buf[8] = {};
    float gyro_max[3] = {};
    float gyro_min[3] = {};
    float g_norm_temp = 0.0f;
    float g_norm_max = 0.0f;
    float g_norm_min = 0.0f;

    const float start_time = bsp::Dwt::getTimelineS();
    do
    {
        // 超过 12s 仍未完成静止标定则放弃并回退默认离线参数，避免系统无限阻塞
        if (bsp::Dwt::getTimelineS() - start_time > 12.0f)
        {
            applyOfflineCalibration();
            bsp::log::error("[BMI088] Calibrate Failed! Use offline params");
            break;
        }

        bsp::Dwt::delay(0.005f);
        data_.g_norm = 0.0f;
        data_.gyro_offset[0] = 0.0f;
        data_.gyro_offset[1] = 0.0f;
        data_.gyro_offset[2] = 0.0f;

        // 连续采集 6000 组样本，累计重力模长与三轴陀螺零偏并监测峰峰值波动
        for (uint16_t i = 0; i < kCaliTimes; ++i)
        {
            bus_.accelReadMultiReg(bmi088_reg::kAccelXoutL, buf, 6);
            data_.accel[0] = static_cast<float>(combineInt16(buf[1], buf[0])) * accel_sen_;
            data_.accel[1] = static_cast<float>(combineInt16(buf[3], buf[2])) * accel_sen_;
            data_.accel[2] = static_cast<float>(combineInt16(buf[5], buf[4])) * accel_sen_;
            g_norm_temp = std::sqrt(data_.accel[0] * data_.accel[0] +
                                    data_.accel[1] * data_.accel[1] +
                                    data_.accel[2] * data_.accel[2]);
            data_.g_norm += g_norm_temp;

            bus_.gyroReadMultiReg(bmi088_reg::kGyroChipId, buf, 8);
            if (buf[0] == bmi088_reg::kGyroChipIdValue)
            {
                data_.gyro[0] = static_cast<float>(combineInt16(buf[3], buf[2])) * gyro_sen_;
                data_.gyro_offset[0] += data_.gyro[0];
                data_.gyro[1] = static_cast<float>(combineInt16(buf[5], buf[4])) * gyro_sen_;
                data_.gyro_offset[1] += data_.gyro[1];
                data_.gyro[2] = static_cast<float>(combineInt16(buf[7], buf[6])) * gyro_sen_;
                data_.gyro_offset[2] += data_.gyro[2];
            }

            if (i == 0)
            {
                g_norm_max = g_norm_temp;
                g_norm_min = g_norm_temp;
                for (uint8_t j = 0; j < 3; ++j)
                {
                    gyro_max[j] = data_.gyro[j];
                    gyro_min[j] = data_.gyro[j];
                }
            }
            else
            {
                if (g_norm_temp > g_norm_max)
                {
                    g_norm_max = g_norm_temp;
                }
                if (g_norm_temp < g_norm_min)
                {
                    g_norm_min = g_norm_temp;
                }
                for (uint8_t j = 0; j < 3; ++j)
                {
                    if (data_.gyro[j] > gyro_max[j])
                    {
                        gyro_max[j] = data_.gyro[j];
                    }
                    if (data_.gyro[j] < gyro_min[j])
                    {
                        gyro_min[j] = data_.gyro[j];
                    }
                }
            }

            // 若标定期间检测到明显晃动（重力模长或角速度极差超限），立即打断本轮重来
            g_norm_diff_ = g_norm_max - g_norm_min;
            for (uint8_t j = 0; j < 3; ++j)
            {
                gyro_diff_[j] = gyro_max[j] - gyro_min[j];
            }
            if (g_norm_diff_ > 0.5f ||
                gyro_diff_[0] > 0.15f ||
                gyro_diff_[1] > 0.15f ||
                gyro_diff_[2] > 0.15f)
            {
                bsp::log::warning("[bmi088] calibration was interrupted\n");
                break;
            }

            bsp::Dwt::delay(0.0005f);
        }

        data_.g_norm /= static_cast<float>(kCaliTimes);
        for (uint8_t i = 0; i < 3; ++i)
        {
            data_.gyro_offset[i] /= static_cast<float>(kCaliTimes);
        }

        bus_.accelReadMultiReg(bmi088_reg::kTempM, buf, 2);
        data_.temp_when_cali = decodeTemp(buf[0], buf[1]);

        ++cali_count_;
    } while (g_norm_diff_ > 0.5f ||
             std::fabs(data_.g_norm - 9.8f) > 0.5f ||
             gyro_diff_[0] > 0.15f ||
             gyro_diff_[1] > 0.15f ||
             gyro_diff_[2] > 0.15f ||
             std::fabs(data_.gyro_offset[0]) > 0.01f ||
             std::fabs(data_.gyro_offset[1]) > 0.01f ||
             std::fabs(data_.gyro_offset[2]) > 0.01f);

    // 将实测重力模长归一化至标准重力加速度 9.81 m/s^2
    data_.accel_scale = 9.81f / data_.g_norm;
}

/**
 * @brief 复位并初始化 BMI088 加速度计，逐项写入寄存器并回读校验
 */
Bmi088Error Bmi088::accelInit()
{
    // 连续读取两次 CHIP_ID 以切换加速度计至 SPI 模式并建立通信
    uint8_t res = bus_.accelReadReg(bmi088_reg::kAccChipId);
    bsp::Dwt::delay(0.001f);
    res = bus_.accelReadReg(bmi088_reg::kAccChipId);
    bsp::Dwt::delay(0.001f);

    // 发送软件复位命令并等待芯片重启稳定（80ms）
    bus_.accelWriteReg(bmi088_reg::kAccSoftReset, bmi088_reg::kAccSoftResetValue);
    bsp::Dwt::delay(0.08f);

    // 复位后再次读取两次 CHIP_ID 确认通信正常
    res = bus_.accelReadReg(bmi088_reg::kAccChipId);
    bsp::Dwt::delay(0.001f);
    res = bus_.accelReadReg(bmi088_reg::kAccChipId);
    bsp::Dwt::delay(0.001f);

    if (res != bmi088_reg::kAccChipIdValue)
    {
        bsp::log::error("[bmi088] Can not read bmi088 acc chip id");
        return Bmi088Error::NoSensor;
    }

    // 查表写入各配置寄存器并回读校验，汇总错误位掩码
    Bmi088Error error = Bmi088Error::NoError;
    for (const auto &entry : kAccelInitTable)
    {
        bus_.accelWriteReg(entry.reg, entry.value);
        bsp::Dwt::delay(0.001f);

        res = bus_.accelReadReg(entry.reg);
        bsp::Dwt::delay(0.001f);

        if (res != entry.value)
        {
            error |= entry.error;
        }
    }

    return error;
}

/**
 * @brief 复位并初始化 BMI088 陀螺仪，逐项写入寄存器并回读校验
 */
Bmi088Error Bmi088::gyroInit()
{
    // 读取 CHIP_ID 检查 SPI 通信
    uint8_t res = bus_.gyroReadReg(bmi088_reg::kGyroChipId);
    bsp::Dwt::delay(0.001f);
    res = bus_.gyroReadReg(bmi088_reg::kGyroChipId);
    bsp::Dwt::delay(0.001f);

    // 发送软件复位命令并等待芯片重启稳定（80ms）
    bus_.gyroWriteReg(bmi088_reg::kGyroSoftReset, bmi088_reg::kGyroSoftResetValue);
    bsp::Dwt::delay(0.08f);

    // 复位后校验陀螺仪芯片 ID
    res = bus_.gyroReadReg(bmi088_reg::kGyroChipId);
    bsp::Dwt::delay(0.001f);
    res = bus_.gyroReadReg(bmi088_reg::kGyroChipId);
    bsp::Dwt::delay(0.001f);

    if (res != bmi088_reg::kGyroChipIdValue)
    {
        bsp::log::error("[bmi088] Can not read bmi088 gyro chip id");
        return Bmi088Error::NoSensor;
    }

    // 查表写入各配置寄存器并回读校验
    Bmi088Error error = Bmi088Error::NoError;
    for (const auto &entry : kGyroInitTable)
    {
        bus_.gyroWriteReg(entry.reg, entry.value);
        bsp::Dwt::delay(0.001f);

        res = bus_.gyroReadReg(entry.reg);
        bsp::Dwt::delay(0.001f);

        if (res != entry.value)
        {
            error |= entry.error;
        }
    }

    return error;
}

/**
 * @brief 读取最新三轴加速度、三轴角速度及片上温度，并应用标定比例因子与零偏补偿
 */
void Bmi088::read()
{
    uint8_t buf[8] = {};

    // 连续读取加速度计 6 字节数据并应用灵敏度与重力比例因子
    bus_.accelReadMultiReg(bmi088_reg::kAccelXoutL, buf, 6);
    data_.accel[0] = static_cast<float>(combineInt16(buf[1], buf[0])) * accel_sen_ * data_.accel_scale;
    data_.accel[1] = static_cast<float>(combineInt16(buf[3], buf[2])) * accel_sen_ * data_.accel_scale;
    data_.accel[2] = static_cast<float>(combineInt16(buf[5], buf[4])) * accel_sen_ * data_.accel_scale;

    // 从 CHIP_ID 起连续读 8 字节，校验首字节 ID 合法后解析三轴角速度
    bus_.gyroReadMultiReg(bmi088_reg::kGyroChipId, buf, 8);
    if (buf[0] == bmi088_reg::kGyroChipIdValue)
    {
        if (cali_offset_enabled_)
        {
            data_.gyro[0] = static_cast<float>(combineInt16(buf[3], buf[2])) * gyro_sen_ - data_.gyro_offset[0];
            data_.gyro[1] = static_cast<float>(combineInt16(buf[5], buf[4])) * gyro_sen_ - data_.gyro_offset[1];
            data_.gyro[2] = static_cast<float>(combineInt16(buf[7], buf[6])) * gyro_sen_ - data_.gyro_offset[2];
        }
        else
        {
            data_.gyro[0] = static_cast<float>(combineInt16(buf[3], buf[2])) * gyro_sen_;
            data_.gyro[1] = static_cast<float>(combineInt16(buf[5], buf[4])) * gyro_sen_;
            data_.gyro[2] = static_cast<float>(combineInt16(buf[7], buf[6])) * gyro_sen_;
        }
    }

    // 读取 2 字节片上温度寄存器并解码为摄氏度
    bus_.accelReadMultiReg(bmi088_reg::kTempM, buf, 2);
    data_.temperature = decodeTemp(buf[0], buf[1]);
}

/**
 * @brief 读取传感器数据并拷贝输出至调用方结构体
 */
void Bmi088::read(ImuData &out)
{
    read();
    out = data_;
}

} // namespace mod
