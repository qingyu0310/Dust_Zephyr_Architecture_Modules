/**
 * @file bmi088.cpp
 * @author qingyu
 * @brief 纯底层 BMI088 驱动实现
 * @version 0.1
 * @date 2026-12-14
 */

#include "bmi088.hpp"
#include "log.hpp"

#include <cstring>
#include <zephyr/kernel.h>

namespace bmi088 {

Bmi088::Bmi088(const Config& cfg) : config_(cfg) , accel_sens_(AccelSensitivity(cfg.accel_range)) , gyro_sens_(GyroSensitivity(cfg.gyro_range)) {}

/**
 * @brief 初始化 BMI088 两个子器件
 */
bool Bmi088::Init()
{
    last_error_ = Error::None;

    if (config_.accel_spi == nullptr || !accel_.Init(*config_.accel_spi)) {
        DUST_LOG_ERR("Accel SPI init failed");
        last_error_ = Error::AccelNotReady;
        return false;
    }

    if (config_.gyro_spi == nullptr || !gyro_.Init(*config_.gyro_spi)) {
        DUST_LOG_ERR("Gyro SPI init failed");
        last_error_ = Error::GyroNotReady;
        return false;
    }

    if (!InitAccel() || !InitGyro()) {
        DUST_LOG_ERR("Device init failed");
        return false;
    }

    return true;
}

/**
 * @brief 读取一帧 BMI088 原始寄存器样本
 */
bool Bmi088::ReadRaw(imu_dev::RawSample& raw)
{
    uint8_t accel_raw[6] {};
    uint8_t gyro_raw[6]  {};
    uint8_t temp_raw[2]  {};

    if (!ReadAccel(reg::kAccXoutL, accel_raw, sizeof(accel_raw)) || !ReadGyro(reg::kGyroXoutL, gyro_raw, sizeof(gyro_raw)) || !ReadAccel(reg::kAccTempM, temp_raw, sizeof(temp_raw)))
    {
        last_error_ = Error::ReadFailed;
        return false;
    }

    raw.accel[0] = static_cast<int16_t>((static_cast<uint16_t>(accel_raw[1]) << 8) | static_cast<uint16_t>(accel_raw[0]));
    raw.accel[1] = static_cast<int16_t>((static_cast<uint16_t>(accel_raw[3]) << 8) | static_cast<uint16_t>(accel_raw[2]));
    raw.accel[2] = static_cast<int16_t>((static_cast<uint16_t>(accel_raw[5]) << 8) | static_cast<uint16_t>(accel_raw[4]));

    raw.gyro[0]  = static_cast<int16_t>((static_cast<uint16_t>(gyro_raw[1])  << 8) | static_cast<uint16_t>(gyro_raw[0]));
    raw.gyro[1]  = static_cast<int16_t>((static_cast<uint16_t>(gyro_raw[3])  << 8) | static_cast<uint16_t>(gyro_raw[2]));
    raw.gyro[2]  = static_cast<int16_t>((static_cast<uint16_t>(gyro_raw[5])  << 8) | static_cast<uint16_t>(gyro_raw[4]));

    raw.temp = static_cast<int16_t>((static_cast<uint16_t>(temp_raw[0]) << 3) | (static_cast<uint16_t>(temp_raw[1]) >> 5));
    if (raw.temp > 1023) {
        raw.temp -= 2048;
    }

    last_error_ = Error::None;
    return true;
}

/**
 * @brief 读取一帧 BMI088 物理量样本
 */
bool Bmi088::Read(imu_dev::PhysicalSample& sample)
{
    imu_dev::RawSample raw {};
    if (!ReadRaw(raw)) {
        return false;
    }

    for (uint8_t axis = 0; axis < 3; ++axis) {
        sample.accel[axis] = static_cast<float>(raw.accel[axis]) * accel_sens_;
        sample.gyro[axis]  = static_cast<float>(raw.gyro[axis])  * gyro_sens_;
    }
    sample.temp = ConvertTemperature(raw.temp);

    return true;
}

/**
 * @brief 初始化加速度计子器件
 */
bool Bmi088::InitAccel()
{
    uint8_t chip_id = 0;
    (void)ReadAccelReg(reg::kAccChipId, chip_id);
    k_busy_wait(1000);

    (void)ReadAccelReg(reg::kAccChipId, chip_id);
    k_busy_wait(1000);

    if (!WriteAccel(reg::kAccSoftReset, reg::kAccResetValue)) {
        DUST_LOG_ERR("Accel soft reset failed");
        last_error_ = Error::AccelConfig;
        return false;
    }
    k_busy_wait(80000);

    (void)ReadAccelReg(reg::kAccChipId, chip_id);
    k_busy_wait(1000);

    if (!ReadAccelReg(reg::kAccChipId, chip_id) || chip_id != reg::kAccChipIdValue) {
        DUST_LOG_ERR("Accel CHIP_ID mismatch, got 0x%02X", chip_id);
        last_error_ = Error::AccelChipId;
        return false;
    }

    const uint8_t acc_conf = static_cast<uint8_t>(reg::kAccNormal | static_cast<uint8_t>(config_.accel_odr) | reg::kAccConfMustSet);

    const struct {
        uint8_t reg;
        uint8_t value;
    } accel_table[] = {
        {reg::kAccPwrCtrl,    reg::kAccPowerOn},
        {reg::kAccPwrConf,    reg::kAccPowerActive},
        {reg::kAccConf,       acc_conf},
        {reg::kAccRange,      static_cast<uint8_t>(config_.accel_range)},
        {reg::kAccInt1IoCtrl, static_cast<uint8_t>(reg::kAccInt1Enable | reg::kAccInt1PushPull | reg::kAccInt1Low)},
        {reg::kAccIntMapData, reg::kAccInt1Drdy},
    };

    for (const auto& cfg : accel_table) 
	{
        if (!WriteCheckedAccel(cfg.reg, cfg.value)) {
            DUST_LOG_ERR("Accel reg 0x%02X write failed", cfg.reg);
            last_error_ = Error::AccelConfig;
            return false;
        }
        k_busy_wait(1000);
    }

    return true;
}

/**
 * @brief 初始化陀螺仪子器件
 */
bool Bmi088::InitGyro()
{
    uint8_t chip_id = 0;
    (void)ReadGyroReg(reg::kGyroChipId, chip_id);
    k_busy_wait(1000);

    (void)ReadGyroReg(reg::kGyroChipId, chip_id);
    k_busy_wait(1000);

    if (!WriteGyro(reg::kGyroSoftReset, reg::kGyroResetValue)) {
        DUST_LOG_ERR("Gyro soft reset failed");
        last_error_ = Error::GyroConfig;
        return false;
    }
    k_busy_wait(80000);

    (void)ReadGyroReg(reg::kGyroChipId, chip_id);
    k_busy_wait(1000);

    if (!ReadGyroReg(reg::kGyroChipId, chip_id) || chip_id != reg::kGyroChipIdValue) {
        DUST_LOG_ERR("Gyro CHIP_ID mismatch, got 0x%02X", chip_id);
        last_error_ = Error::GyroChipId;
        return false;
    }

    const struct {
        uint8_t reg;
        uint8_t value;
    } gyro_table[] = {
        {reg::kGyroRange,     static_cast<uint8_t>(config_.gyro_range)},
        {reg::kGyroBandwidth, static_cast<uint8_t>(config_.gyro_bw)},
        {reg::kGyroLpm1,      reg::kGyroNormalMode},
        {reg::kGyroCtrl,      reg::kGyroDrdyOn},
        {reg::kGyroIoConf,    reg::kGyroInt3PushPullLow},
        {reg::kGyroIoMap,     reg::kGyroDrdyInt3},
    };

    for (const auto& cfg : gyro_table) 
	{
        if (!WriteCheckedGyro(cfg.reg, cfg.value)) 
		{
            DUST_LOG_ERR("Gyro reg 0x%02X write failed", cfg.reg);
            last_error_ = Error::GyroConfig;
            return false;
        }
        k_busy_wait(1000);
    }

    return true;
}

/**
 * @brief 从加速度计读取连续寄存器
 */
bool Bmi088::ReadAccel(uint8_t addr, uint8_t* data, uint32_t len)
{
    constexpr uint8_t kReadDummyByte = 0x55U;
    constexpr uint8_t kRxClearByte   = 0x00U;

    if (data == nullptr || len == 0 || len + 2 > sizeof(tx_)) {
        return false;
    }

    std::memset(tx_, kReadDummyByte, len + 2);
    std::memset(rx_, kRxClearByte, len + 2);

    tx_[0] = addr | reg::kReadFlag;

    if (!accel_.Transceive(tx_, rx_, len + 2)) {
        return false;
    }

    std::memcpy(data, &rx_[2], len);
    return true;
}

/**
 * @brief 从陀螺仪读取连续寄存器
 */
bool Bmi088::ReadGyro(uint8_t addr, uint8_t* data, uint32_t len)
{
    constexpr uint8_t kReadDummyByte = 0x55U;
    constexpr uint8_t kRxClearByte   = 0x00U;

    if (data == nullptr || len == 0 || len + 1 > sizeof(tx_)) {
        return false;
    }

    std::memset(tx_, kReadDummyByte, len + 1);
    std::memset(rx_, kRxClearByte, len + 1);

    tx_[0] = addr | reg::kReadFlag;

    if (!gyro_.Transceive(tx_, rx_, len + 1)) {
        return false;
    }

    std::memcpy(data, &rx_[1], len);
    return true;
}

/**
 * @brief 写入加速度计寄存器并执行基本回读校验
 */
bool Bmi088::WriteCheckedAccel(uint8_t addr, uint8_t value)
{
    uint8_t readback = 0;
    if (!WriteAccel(addr, value)) {
        return false;
    }
    k_busy_wait(1000);
    return ReadAccelReg(addr, readback) && readback == value;
}

/**
 * @brief 写入陀螺仪寄存器并执行基本回读校验
 */
bool Bmi088::WriteCheckedGyro(uint8_t addr, uint8_t value)
{
    uint8_t readback = 0;
    if (!WriteGyro(addr, value)) {
        return false;
    }
    k_busy_wait(1000);
    return ReadGyroReg(addr, readback) && readback == value;
}

float Bmi088::AccelSensitivity(AccelRange range)
{
    constexpr float kGravity = 9.8f;
    switch (range) {
        case AccelRange::G3:  return (3.0f  / 32768.0f) * kGravity;
        case AccelRange::G6:  return (6.0f  / 32768.0f) * kGravity;
        case AccelRange::G12: return (12.0f / 32768.0f) * kGravity;
        case AccelRange::G24:
        default:              return (24.0f / 32768.0f) * kGravity;
    }
}

float Bmi088::GyroSensitivity(GyroRange range)
{
    constexpr float kDegToRad = 0.017453292519943295f;
    switch (range) {
        case GyroRange::Dps125:  return (125.0f  / 32768.0f) * kDegToRad;
        case GyroRange::Dps250:  return (250.0f  / 32768.0f) * kDegToRad;
        case GyroRange::Dps500:  return (500.0f  / 32768.0f) * kDegToRad;
        case GyroRange::Dps1000: return (1000.0f / 32768.0f) * kDegToRad;
        case GyroRange::Dps2000:
        default:                 return (2000.0f / 32768.0f) * kDegToRad;
    }
}

} // namespace bmi088
