/**
 * @file icm42688p.cpp
 * @author qingyu
 * @brief 纯底层 ICM42688P 驱动实现
 * @version 0.1
 * @date 2026-12-14
 */

#include "icm42688p.hpp"
#include "icm42688p_reg.hpp"
#include "log.hpp"

#include <cstring>
#include <zephyr/kernel.h>

namespace icm42688p {

Icm42688p::Icm42688p(const Config& cfg) : config_(cfg) , accel_sens_(AccelSensitivity(cfg.accel_range)) , gyro_sens_(GyroSensitivity(cfg.gyro_range)) {}

/**
 * @brief 初始化 ICM42688P 器件与寄存器
 */
bool Icm42688p::Init()
{
    current_segment_ = 0xFFU;
    last_error_ = Error::None;

    if (config_.spi == nullptr || !spi_.Init(*config_.spi)) {
        DUST_LOG_ERR("SPI init failed");
        last_error_ = Error::DeviceNotReady;
        return false;
    }

    // SPI 初始化完成后忙等 3ms，待器件就绪再软复位
    k_busy_wait(3000);

    if (!SoftReset()) {
        DUST_LOG_ERR("Soft reset failed");
        last_error_ = Error::Config;
        return false;
    }

    if (!SelectSegment(reg::kSegSelGeneral)) {
        DUST_LOG_ERR("Select general segment failed");
        last_error_ = Error::Config;
        return false;
    }

    uint8_t chip_id = 0;
    if (!ReadReg(reg::kWhoAmI, chip_id)) {
        DUST_LOG_ERR("Read WHO_AM_I failed");
        last_error_ = Error::ChipId;
        return false;
    }
    if (chip_id != reg::kWhoAmIValue) {
        DUST_LOG_ERR("WHO_AM_I mismatch, got 0x%02X, expected 0x%02X", chip_id, reg::kWhoAmIValue);
        last_error_ = Error::ChipId;
        return false;
    }

    if (!InitRegisters()) {
        DUST_LOG_ERR("Init registers failed");
        last_error_ = Error::Config;
        return false;
    }

    return true;
}

/**
 * @brief 读取一帧 ICM42688P 原始寄存器样本
 */
bool Icm42688p::ReadRaw(imu_dev::RawSample& raw)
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

/**
 * @brief 读取一帧 ICM42688P 物理量样本
 */
bool Icm42688p::Read(imu_dev::PhysicalSample& sample)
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
 * @brief 触发芯片软复位并清空本地段选择状态
 */
bool Icm42688p::SoftReset()
{
    current_segment_ = reg::kSegSelGeneral;
    if (!WriteReg(reg::kSegSel, reg::kSegSelGeneral) || !WriteReg(reg::kSoftRstReg, 0x01)) {
        return false;
    }

    k_busy_wait(2000);
    current_segment_ = 0xFFU;
    return true;
}

/**
 * @brief 写入启动寄存器表并打开 accel/gyro 工作模式
 */
bool Icm42688p::InitRegisters()
{
    if (!SelectSegment(reg::kSegSelGeneral)) {
        return false;
    }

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

    for (const auto& item : init_table) 
	{
        if (!WriteChecked(item.reg, item.value)) {
            return false;
        }
        k_busy_wait(1000);
    }

    if (!WriteChecked(reg::kPwrCtrl, reg::kPwrOnAll)) {
        return false;
    }
    k_busy_wait(50000);

    if (config_.gyro_noise_perf) 
	{
        const uint8_t gyr_noise_conf = static_cast<uint8_t>(reg::kGyrConfNoiseOptMask | static_cast<uint8_t>(config_.gyro_odr));

        if (!WriteReg(reg::kPwrCtrl, reg::kPwrOff) || !WriteChecked(reg::kGyrConf, gyr_noise_conf) || !WriteReg(reg::kPwrCtrl, reg::kPwrOnAll))
        {
            return false;
        }
        k_busy_wait(50000);
    }

    return true;
}

/**
 * @brief 仅在段变化时切换寄存器段
 */
bool Icm42688p::SelectSegment(uint8_t segment)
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

/**
 * @brief 通过一次 SPI transceive 连续读取多个寄存器
 */
bool Icm42688p::ReadRegs(uint8_t addr, uint8_t* data, uint32_t len)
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

/**
 * @brief 写入寄存器并执行基本回读校验
 */
bool Icm42688p::WriteChecked(uint8_t addr, uint8_t value)
{
    uint8_t readback = 0;
    if (!WriteReg(addr, value)) {
        return false;
    }

    k_busy_wait(1000);
    return ReadReg(addr, readback) && readback == value;
}

float Icm42688p::AccelSensitivity(AccelRange range)
{
    constexpr float kGravity = 9.8f;
    switch (range) {
        case AccelRange::G2:  return (2.0f  / 32768.0f) * kGravity;
        case AccelRange::G4:  return (4.0f  / 32768.0f) * kGravity;
        case AccelRange::G8:  return (8.0f  / 32768.0f) * kGravity;
        case AccelRange::G16:
        default:              return (16.0f / 32768.0f) * kGravity;
    }
}

float Icm42688p::GyroSensitivity(GyroRange range)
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

} // namespace icm42688p
