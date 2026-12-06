#pragma once

#include <cstdint>

namespace mod::bmi088_reg {

/* ======================= Accelerometer Registers ======================= */

inline constexpr uint8_t kAccChipId = 0x00; // "Who am I"
inline constexpr uint8_t kAccChipIdValue = 0x1E;

inline constexpr uint8_t kAccErrReg = 0x02;
inline constexpr uint8_t kAccConfigErrorShift = 0x02;
inline constexpr uint8_t kAccConfigError = static_cast<uint8_t>(1U << kAccConfigErrorShift);
inline constexpr uint8_t kAccFatalErrorShift = 0x00;
inline constexpr uint8_t kAccFatalError = static_cast<uint8_t>(1U << kAccFatalErrorShift);

inline constexpr uint8_t kAccStatus = 0x03;
inline constexpr uint8_t kAccDrdyShift = 0x07;
inline constexpr uint8_t kAccDrdy = static_cast<uint8_t>(1U << kAccDrdyShift);

inline constexpr uint8_t kAccelXoutL = 0x12;
inline constexpr uint8_t kAccelXoutM = 0x13;
inline constexpr uint8_t kAccelYoutL = 0x14;
inline constexpr uint8_t kAccelYoutM = 0x15;
inline constexpr uint8_t kAccelZoutL = 0x16;
inline constexpr uint8_t kAccelZoutM = 0x17;

inline constexpr uint8_t kSensorTimeDataL = 0x18;
inline constexpr uint8_t kSensorTimeDataM = 0x19;
inline constexpr uint8_t kSensorTimeDataH = 0x1A;

inline constexpr uint8_t kAccIntStat1 = 0x1D;
inline constexpr uint8_t kAccDrdyInterruptShift = 0x07;
inline constexpr uint8_t kAccDrdyInterrupt = static_cast<uint8_t>(1U << kAccDrdyInterruptShift);

inline constexpr uint8_t kTempM = 0x22;
inline constexpr uint8_t kTempL = 0x23;

inline constexpr uint8_t kAccConf = 0x40;
inline constexpr uint8_t kAccConfMustSet = 0x80;
inline constexpr uint8_t kAccBwpShift = 0x04;
inline constexpr uint8_t kAccOsr4 = static_cast<uint8_t>(0x0U << kAccBwpShift);
inline constexpr uint8_t kAccOsr2 = static_cast<uint8_t>(0x1U << kAccBwpShift);
inline constexpr uint8_t kAccNormal = static_cast<uint8_t>(0x2U << kAccBwpShift);

inline constexpr uint8_t kAccOdrShift = 0x00;
inline constexpr uint8_t kAcc12_5Hz = static_cast<uint8_t>(0x5U << kAccOdrShift);
inline constexpr uint8_t kAcc25Hz = static_cast<uint8_t>(0x6U << kAccOdrShift);
inline constexpr uint8_t kAcc50Hz = static_cast<uint8_t>(0x7U << kAccOdrShift);
inline constexpr uint8_t kAcc100Hz = static_cast<uint8_t>(0x8U << kAccOdrShift);
inline constexpr uint8_t kAcc200Hz = static_cast<uint8_t>(0x9U << kAccOdrShift);
inline constexpr uint8_t kAcc400Hz = static_cast<uint8_t>(0xAU << kAccOdrShift);
inline constexpr uint8_t kAcc800Hz = static_cast<uint8_t>(0xBU << kAccOdrShift);
inline constexpr uint8_t kAcc1600Hz = static_cast<uint8_t>(0xCU << kAccOdrShift);

inline constexpr uint8_t kAccRange = 0x41;
inline constexpr uint8_t kAccRangeShift = 0x00;
inline constexpr uint8_t kAccRange3g = static_cast<uint8_t>(0x0U << kAccRangeShift);
inline constexpr uint8_t kAccRange6g = static_cast<uint8_t>(0x1U << kAccRangeShift);
inline constexpr uint8_t kAccRange12g = static_cast<uint8_t>(0x2U << kAccRangeShift);
inline constexpr uint8_t kAccRange24g = static_cast<uint8_t>(0x3U << kAccRangeShift);

inline constexpr uint8_t kInt1IoCtrl = 0x53;
inline constexpr uint8_t kAccInt1IoEnableShift = 0x03;
inline constexpr uint8_t kAccInt1IoEnable = static_cast<uint8_t>(0x1U << kAccInt1IoEnableShift);
inline constexpr uint8_t kAccInt1GpioModeShift = 0x02;
inline constexpr uint8_t kAccInt1GpioPp = static_cast<uint8_t>(0x0U << kAccInt1GpioModeShift);
inline constexpr uint8_t kAccInt1GpioOd = static_cast<uint8_t>(0x1U << kAccInt1GpioModeShift);
inline constexpr uint8_t kAccInt1GpioLvlShift = 0x01;
inline constexpr uint8_t kAccInt1GpioLow = static_cast<uint8_t>(0x0U << kAccInt1GpioLvlShift);
inline constexpr uint8_t kAccInt1GpioHigh = static_cast<uint8_t>(0x1U << kAccInt1GpioLvlShift);

inline constexpr uint8_t kInt2IoCtrl = 0x54;
inline constexpr uint8_t kAccInt2IoEnableShift = 0x03;
inline constexpr uint8_t kAccInt2IoEnable = static_cast<uint8_t>(0x1U << kAccInt2IoEnableShift);
inline constexpr uint8_t kAccInt2GpioModeShift = 0x02;
inline constexpr uint8_t kAccInt2GpioPp = static_cast<uint8_t>(0x0U << kAccInt2GpioModeShift);
inline constexpr uint8_t kAccInt2GpioOd = static_cast<uint8_t>(0x1U << kAccInt2GpioModeShift);
inline constexpr uint8_t kAccInt2GpioLvlShift = 0x01;
inline constexpr uint8_t kAccInt2GpioLow = static_cast<uint8_t>(0x0U << kAccInt2GpioLvlShift);
inline constexpr uint8_t kAccInt2GpioHigh = static_cast<uint8_t>(0x1U << kAccInt2GpioLvlShift);

inline constexpr uint8_t kIntMapData = 0x58;
inline constexpr uint8_t kAccInt2DrdyInterruptShift = 0x06;
inline constexpr uint8_t kAccInt2DrdyInterrupt = static_cast<uint8_t>(0x1U << kAccInt2DrdyInterruptShift);
inline constexpr uint8_t kAccInt1DrdyInterruptShift = 0x02;
inline constexpr uint8_t kAccInt1DrdyInterrupt = static_cast<uint8_t>(0x1U << kAccInt1DrdyInterruptShift);

inline constexpr uint8_t kAccSelfTest = 0x6D;
inline constexpr uint8_t kAccSelfTestOff = 0x00;
inline constexpr uint8_t kAccSelfTestPositiveSignal = 0x0D;
inline constexpr uint8_t kAccSelfTestNegativeSignal = 0x09;

inline constexpr uint8_t kAccPwrConf = 0x7C;
inline constexpr uint8_t kAccPwrSuspendMode = 0x03;
inline constexpr uint8_t kAccPwrActiveMode = 0x00;

inline constexpr uint8_t kAccPwrCtrl = 0x7D;
inline constexpr uint8_t kAccEnableAccOff = 0x00;
inline constexpr uint8_t kAccEnableAccOn = 0x04;

inline constexpr uint8_t kAccSoftReset = 0x7E;
inline constexpr uint8_t kAccSoftResetValue = 0xB6;

/* ======================= Gyroscope Registers ======================= */

inline constexpr uint8_t kGyroChipId = 0x00;
inline constexpr uint8_t kGyroChipIdValue = 0x0F;

inline constexpr uint8_t kGyroXL = 0x02;
inline constexpr uint8_t kGyroXH = 0x03;
inline constexpr uint8_t kGyroYL = 0x04;
inline constexpr uint8_t kGyroYH = 0x05;
inline constexpr uint8_t kGyroZL = 0x06;
inline constexpr uint8_t kGyroZH = 0x07;

inline constexpr uint8_t kGyroIntStat1 = 0x0A;
inline constexpr uint8_t kGyroDrdyShift = 0x07;
inline constexpr uint8_t kGyroDrdy = static_cast<uint8_t>(0x1U << kGyroDrdyShift);

inline constexpr uint8_t kGyroRange = 0x0F;
inline constexpr uint8_t kGyroRangeShift = 0x00;
inline constexpr uint8_t kGyro2000 = static_cast<uint8_t>(0x0U << kGyroRangeShift);
inline constexpr uint8_t kGyro1000 = static_cast<uint8_t>(0x1U << kGyroRangeShift);
inline constexpr uint8_t kGyro500 = static_cast<uint8_t>(0x2U << kGyroRangeShift);
inline constexpr uint8_t kGyro250 = static_cast<uint8_t>(0x3U << kGyroRangeShift);
inline constexpr uint8_t kGyro125 = static_cast<uint8_t>(0x4U << kGyroRangeShift);

inline constexpr uint8_t kGyroBandwidth = 0x10;
// First number: output data rate (Hz), second number: bandwidth (Hz)
inline constexpr uint8_t kGyroBandwidthMustSet = 0x80;
inline constexpr uint8_t kGyro2000_532Hz = 0x00;
inline constexpr uint8_t kGyro2000_230Hz = 0x01;
inline constexpr uint8_t kGyro1000_116Hz = 0x02;
inline constexpr uint8_t kGyro400_47Hz = 0x03;
inline constexpr uint8_t kGyro200_23Hz = 0x04;
inline constexpr uint8_t kGyro100_12Hz = 0x05;
inline constexpr uint8_t kGyro200_64Hz = 0x06;
inline constexpr uint8_t kGyro100_32Hz = 0x07;

inline constexpr uint8_t kGyroLpm1 = 0x11;
inline constexpr uint8_t kGyroNormalMode = 0x00;
inline constexpr uint8_t kGyroSuspendMode = 0x80;
inline constexpr uint8_t kGyroDeepSuspendMode = 0x20;

inline constexpr uint8_t kGyroSoftReset = 0x14;
inline constexpr uint8_t kGyroSoftResetValue = 0xB6;

inline constexpr uint8_t kGyroCtrl = 0x15;
inline constexpr uint8_t kDrdyOff = 0x00;
inline constexpr uint8_t kDrdyOn = 0x80;

inline constexpr uint8_t kGyroInt3Int4IoConf = 0x16;
inline constexpr uint8_t kGyroInt4GpioModeShift = 0x03;
inline constexpr uint8_t kGyroInt4GpioPp = static_cast<uint8_t>(0x0U << kGyroInt4GpioModeShift);
inline constexpr uint8_t kGyroInt4GpioOd = static_cast<uint8_t>(0x1U << kGyroInt4GpioModeShift);
inline constexpr uint8_t kGyroInt4GpioLvlShift = 0x02;
inline constexpr uint8_t kGyroInt4GpioLow = static_cast<uint8_t>(0x0U << kGyroInt4GpioLvlShift);
inline constexpr uint8_t kGyroInt4GpioHigh = static_cast<uint8_t>(0x1U << kGyroInt4GpioLvlShift);
inline constexpr uint8_t kGyroInt3GpioModeShift = 0x01;
inline constexpr uint8_t kGyroInt3GpioPp = static_cast<uint8_t>(0x0U << kGyroInt3GpioModeShift);
inline constexpr uint8_t kGyroInt3GpioOd = static_cast<uint8_t>(0x1U << kGyroInt3GpioModeShift);
inline constexpr uint8_t kGyroInt3GpioLvlShift = 0x00;
inline constexpr uint8_t kGyroInt3GpioLow = static_cast<uint8_t>(0x0U << kGyroInt3GpioLvlShift);
inline constexpr uint8_t kGyroInt3GpioHigh = static_cast<uint8_t>(0x1U << kGyroInt3GpioLvlShift);

inline constexpr uint8_t kGyroInt3Int4IoMap = 0x18;
inline constexpr uint8_t kGyroDrdyIoOff = 0x00;
inline constexpr uint8_t kGyroDrdyIoInt3 = 0x01;
inline constexpr uint8_t kGyroDrdyIoInt4 = 0x80;
inline constexpr uint8_t kGyroDrdyIoBoth = static_cast<uint8_t>(kGyroDrdyIoInt3 | kGyroDrdyIoInt4);

inline constexpr uint8_t kGyroSelfTest = 0x3C;
inline constexpr uint8_t kGyroRateOkShift = 0x04;
inline constexpr uint8_t kGyroRateOk = static_cast<uint8_t>(0x1U << kGyroRateOkShift);
inline constexpr uint8_t kGyroBistFailShift = 0x02;
inline constexpr uint8_t kGyroBistFail = static_cast<uint8_t>(0x1U << kGyroBistFailShift);
inline constexpr uint8_t kGyroBistRdyShift = 0x01;
inline constexpr uint8_t kGyroBistRdy = static_cast<uint8_t>(0x1U << kGyroBistRdyShift);
inline constexpr uint8_t kGyroTrigBistShift = 0x00;
inline constexpr uint8_t kGyroTrigBist = static_cast<uint8_t>(0x1U << kGyroTrigBistShift);

} // namespace mod::bmi088_reg
