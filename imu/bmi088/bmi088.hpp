/**
 * @file bmi088.hpp
 * @author qingyu
 * @brief 纯底层 BMI088 驱动接口与 Builder 配置
 * @version 0.1
 * @date 2026-12-14
 */

#pragma once

#include "imu_types.hpp"
#include "bmi088_reg.hpp"
#include "spi.hpp"

#include <cstdint>

namespace bmi088 {

/**
 * @brief BMI088 驱动错误类型
 */
enum class Error : uint8_t
{
    None = 0,
    AccelNotReady,
    GyroNotReady,
    AccelChipId,
    GyroChipId,
    AccelConfig,
    GyroConfig,
    ReadFailed,
};

/**
 * @brief 加速度计量程
 */
enum class AccelRange : uint8_t
{
    G3  = 0x00,
    G6  = 0x01,
    G12 = 0x02,
    G24 = 0x03,
};

/**
 * @brief 加速度计输出数据速率 (ODR)
 */
enum class AccelOdr : uint8_t
{
    Hz12_5 = 0x05,
    Hz25   = 0x06,
    Hz50   = 0x07,
    Hz100  = 0x08,
    Hz200  = 0x09,
    Hz400  = 0x0A,
    Hz800  = 0x0B,
    Hz1600 = 0x0C,
};

/**
 * @brief 陀螺仪量程
 */
enum class GyroRange : uint8_t
{
    Dps2000 = 0x00,
    Dps1000 = 0x01,
    Dps500  = 0x02,
    Dps250  = 0x03,
    Dps125  = 0x04,
};

/**
 * @brief 陀螺仪输出数据速率与低通滤波带宽
 */
enum class GyroBandwidth : uint8_t
{
    Hz2000_532 = 0x80,
    Hz2000_230 = 0x81,
    Hz1000_116 = 0x82,
    Hz400_47   = 0x83,
    Hz200_23   = 0x84,
    Hz100_12   = 0x85,
    Hz200_64   = 0x86,
    Hz100_32   = 0x87,
};

/**
 * @brief BMI088 运行时配置
 */
struct Config
{
    const struct spi_dt_spec* accel_spi = nullptr;
    const struct spi_dt_spec* gyro_spi  = nullptr;
	
    AccelRange    accel_range = AccelRange::G6;
    AccelOdr      accel_odr   = AccelOdr::Hz800;
    GyroRange     gyro_range  = GyroRange::Dps2000;
    GyroBandwidth gyro_bw     = GyroBandwidth::Hz2000_230;
};

/**
 * @brief BMI088 纯底层驱动
 */
class Bmi088 final : public imu_dev::Source
{
public:
    /**
     * @brief BMI088 配置构建器
     */
    class Builder
    {
    public:
        Builder& AccelSpi(const struct spi_dt_spec* spi) { cfg_.accel_spi = spi; return *this; }
        Builder& GyroSpi(const struct spi_dt_spec* spi)  { cfg_.gyro_spi = spi;  return *this; }
        Builder& AccelRange(bmi088::AccelRange r)        { cfg_.accel_range = r; return *this; }
        Builder& AccelOdr(bmi088::AccelOdr odr)          { cfg_.accel_odr = odr; return *this; }
        Builder& GyroRange(bmi088::GyroRange r)          { cfg_.gyro_range = r;  return *this; }
        Builder& GyroBandwidth(bmi088::GyroBandwidth bw) { cfg_.gyro_bw = bw;    return *this; }

        Bmi088 Build() const { return Bmi088(cfg_); }

    private:
        Config cfg_{};
    };

    bool Init() override;
    bool Read(imu_dev::PhysicalSample& sample) override;
    Error LastError() const { return last_error_; }

private:
    explicit Bmi088(const Config& cfg);

	Config config_     {};
    Spi    accel_      {};
    Spi    gyro_       {};
    Error  last_error_ = Error::None;

    float accel_sens_ = 0.0f;
    float gyro_sens_  = 0.0f;

    static constexpr uint32_t kSpiBufferSize = 8;
    uint8_t tx_[kSpiBufferSize] {};
    uint8_t rx_[kSpiBufferSize] {};

    bool ReadRaw(imu_dev::RawSample& raw);

    bool InitAccel();
    bool InitGyro();

    bool ReadAccel(uint8_t addr, uint8_t* data, uint32_t len);
    bool ReadGyro(uint8_t addr, uint8_t* data, uint32_t len);
    bool WriteCheckedAccel(uint8_t addr, uint8_t value);
    bool WriteCheckedGyro(uint8_t addr, uint8_t value);

    bool WriteAccel(uint8_t addr, uint8_t value)
    {
        tx_[0] = addr & reg::kWriteFlag;
        tx_[1] = value;
        return accel_.Send(tx_, 2);
    }

    bool WriteGyro(uint8_t addr, uint8_t value)
    {
        tx_[0] = addr & reg::kWriteFlag;
        tx_[1] = value;
        return gyro_.Send(tx_, 2);
    }

    bool ReadAccelReg(uint8_t addr, uint8_t& value)
    {
        return ReadAccel(addr, &value, 1);
    }

    bool ReadGyroReg(uint8_t addr, uint8_t& value)
    {
        return ReadGyro(addr, &value, 1);
    }

    static float AccelSensitivity(AccelRange range);
	
    static float GyroSensitivity(GyroRange range);

    static float ConvertTemperature(int16_t raw)
    {
        constexpr float kFactor = 0.125f;
        constexpr float kOff    = 23.0f;
        return static_cast<float>(raw) * kFactor + kOff;
    }
};

} // namespace bmi088
