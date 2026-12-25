/**
 * @file icm42688p_hxy.cpp
 * @author qingyu
 * @brief 华轩阳 (HXY) ICM-42688P (H113661) 底层驱动实现
 * @note 已按官网中文规格书及实测修正：
 *       SOFT_RST(4Ah)=0xA5、PWR_CTRL(7Dh)=0x0E (+10ms)、
 *       ACC_RANGE(41h)=±4/±8/±16/±32g、温度 raw/512+23、SPI max 10MHz
 * @version 0.2
 * @date 2026-12-26
 */

#include "icm42688p_hxy.hpp"
#include "icm42688p_hxy_reg.hpp"
#include "log.hpp"

#include <cstring>
#include <zephyr/kernel.h>

namespace icm42688p_hxy {

Icm42688pHxy::Icm42688pHxy(const Config& cfg)
    : config_(cfg),
      accel_sens_(AccelSensitivity(cfg.accel_range)),
      gyro_sens_(GyroSensitivity(cfg.gyro_range))
{
}

bool Icm42688pHxy::Init()
{
    current_segment_ = 0xFFU;
    last_error_ = Error::None;

    if (config_.spi == nullptr || !spi_.Init(*config_.spi)) {
        DUST_LOG_ERR("HXY SPI init failed");
        last_error_ = Error::DeviceNotReady;
        return false;
    }

    k_busy_wait(3000);

    if (!SoftReset()) {
        DUST_LOG_ERR("HXY soft reset failed");
        last_error_ = Error::Config;
        return false;
    }

    if (!SelectSegment(reg::kSegSelGeneral)) {
        DUST_LOG_ERR("HXY select general segment failed");
        last_error_ = Error::Config;
        return false;
    }

    uint8_t chip_id = 0;
    if (!ReadReg(reg::kWhoAmI, chip_id)) {
        DUST_LOG_ERR("HXY read WHO_AM_I failed");
        last_error_ = Error::ChipId;
        return false;
    }
    if (chip_id != reg::kWhoAmIValue) {
        DUST_LOG_ERR("HXY WHO_AM_I mismatch, got 0x%02X, expected 0x%02X", chip_id, reg::kWhoAmIValue);
        last_error_ = Error::ChipId;
        return false;
    }

    if (!InitRegisters()) {
        DUST_LOG_ERR("HXY init registers failed");
        last_error_ = Error::Config;
        return false;
    }

    return true;
}

bool Icm42688pHxy::ReadRaw(imu_dev::RawSample& raw)
{
    uint8_t motion_data[12] {};
    uint8_t temp_data[2]    {};

    if (!SelectSegment(reg::kSegSelGeneral) ||
        !ReadRegs(reg::kAccXH, motion_data, sizeof(motion_data)) ||
        !ReadRegs(reg::kTempH, temp_data, sizeof(temp_data)))
    {
        last_error_ = Error::ReadFailed;
        return false;
    }

    raw.accel[0] = static_cast<int16_t>((static_cast<uint16_t>(motion_data[0])  << 8) | static_cast<uint16_t>(motion_data[1]));
    raw.accel[1] = static_cast<int16_t>((static_cast<uint16_t>(motion_data[2])  << 8) | static_cast<uint16_t>(motion_data[3]));
    raw.accel[2] = static_cast<int16_t>((static_cast<uint16_t>(motion_data[4])  << 8) | static_cast<uint16_t>(motion_data[5]));

    raw.gyro[0]  = static_cast<int16_t>((static_cast<uint16_t>(motion_data[6])  << 8) | static_cast<uint16_t>(motion_data[7]));
    raw.gyro[1]  = static_cast<int16_t>((static_cast<uint16_t>(motion_data[8])  << 8) | static_cast<uint16_t>(motion_data[9]));
    raw.gyro[2]  = static_cast<int16_t>((static_cast<uint16_t>(motion_data[10]) << 8) | static_cast<uint16_t>(motion_data[11]));

    raw.temp     = static_cast<int16_t>((static_cast<uint16_t>(temp_data[0])    << 8) | static_cast<uint16_t>(temp_data[1]));

    last_error_ = Error::None;
    return true;
}

bool Icm42688pHxy::Read(imu_dev::PhysicalSample& sample)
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

bool Icm42688pHxy::SoftReset()
{
    current_segment_ = reg::kSegSelGeneral;
    if (!WriteReg(reg::kSegSel, reg::kSegSelGeneral) || !WriteReg(reg::kSoftRstReg, reg::kSoftRstValue)) {
        return false;
    }

    k_busy_wait(10000);
    current_segment_ = 0xFFU;
    return true;
}

bool Icm42688pHxy::InitRegisters()
{
    if (!SelectSegment(reg::kSegSelGeneral)) {
        return false;
    }

    // 手册 §5.45：先写 0x0E 上电并等待 10 ms 后再配置其余寄存器
    if (!WriteChecked(reg::kPwrCtrl, reg::kPwrOnAll)) {
        return false;
    }
    k_busy_wait(10000);

    const uint8_t acc_conf = static_cast<uint8_t>(reg::kAccConfBwpMask | static_cast<uint8_t>(config_.accel_odr));
    const uint8_t gyr_conf = static_cast<uint8_t>(reg::kGyrConfBwpMask | static_cast<uint8_t>(config_.gyro_odr));

    const struct {
        uint8_t reg;
        uint8_t value;
    } init_table[] = {
        {reg::kComCfg,    reg::kComCfgDefault},
        {reg::kHpfLpfCfg, reg::kHpfLpfCfgDefault},
        {reg::kStepCfg,   reg::kStepCfgDefault},
        {reg::kAccConf,   acc_conf},
        {reg::kAccRange,  static_cast<uint8_t>(config_.accel_range)},
        {reg::kGyrConf,   gyr_conf},
        {reg::kGyrRange,  static_cast<uint8_t>(config_.gyro_range)},
        {reg::kFifoDowns, reg::kFifoDownsDefault},
    };

    for (const auto& item : init_table) {
        if (!WriteChecked(item.reg, item.value)) {
            return false;
        }
        k_busy_wait(1000);
    }

    if (config_.gyro_noise_perf) {
        // 手册 §5.39：切换 GYR_NOISE_PERF 前需先关闭 accel/gyro，配置后再打开
        const uint8_t gyr_noise_conf = static_cast<uint8_t>(reg::kGyrConfNoiseOptMask | static_cast<uint8_t>(config_.gyro_odr));

        if (!WriteReg(reg::kPwrCtrl, reg::kPwrOff) ||
            !WriteChecked(reg::kGyrConf, gyr_noise_conf) ||
            !WriteChecked(reg::kPwrCtrl, reg::kPwrOnAll))
        {
            return false;
        }
    }

    // 手册第 7 页：On Time = 50 ms
    k_busy_wait(50000);
    return true;
}

bool Icm42688pHxy::SelectSegment(uint8_t segment)
{
    if (current_segment_ == segment) {
        return true;
    }

    tx_[0] = reg::kSegSel;
    tx_[1] = segment;

    if (!spi_.Send(tx_, 2)) {
        return false;
    }

    current_segment_ = segment;
    return true;
}

bool Icm42688pHxy::ReadRegs(uint8_t addr, uint8_t* data, uint32_t len)
{
    constexpr uint8_t kDummyByte = 0x00;

    if (data == nullptr || len == 0 || len + 1 > sizeof(tx_)) {
        return false;
    }

    std::memset(tx_, kDummyByte, len + 1);
    std::memset(rx_, 0x00, len + 1);
    tx_[0] = addr | reg::kReadFlag;

    if (!spi_.Transceive(tx_, rx_, len + 1)) {
        return false;
    }

    std::memcpy(data, &rx_[1], len);
    return true;
}

bool Icm42688pHxy::WriteChecked(uint8_t addr, uint8_t value)
{
    uint8_t readback = 0;
    if (!WriteReg(addr, value)) {
        return false;
    }

    k_busy_wait(1000);
    return ReadReg(addr, readback) && readback == value;
}

float Icm42688pHxy::AccelSensitivity(AccelRange range)
{
    constexpr float kGravity = 9.8f;
    switch (range) {
        case AccelRange::G4:  return (4.0f  / 32768.0f) * kGravity;
        case AccelRange::G8:  return (8.0f  / 32768.0f) * kGravity;
        case AccelRange::G16: return (16.0f / 32768.0f) * kGravity;
        case AccelRange::G32:
        default:              return (32.0f / 32768.0f) * kGravity;
    }
}

float Icm42688pHxy::GyroSensitivity(GyroRange range)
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

} // namespace icm42688p_hxy
