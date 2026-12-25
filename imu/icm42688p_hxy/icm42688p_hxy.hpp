/**
 * @file icm42688p_hxy.hpp
 * @author qingyu
 * @brief 华轩阳 (HXY) ICM-42688P (H113661) 底层驱动接口与 Builder 配置
 * @note
 * - WHO_AM_I(0x01) = 0x6A，非 TDK 原厂 ICM-42688-P
 * - ACC_RANGE(41h) 按官网中文规格书为 ±4/±8/±16/±32g (0x03 = ±32g, 1024 LSB/g, 0.976 mg/LSB)
 * - 注意：中文规格书第 22/36 页仍残留旧 ±2~±16g 表，实际以第 4/34 页及双面实测为准
 * - GYR_RANGE(43h) 为 ±2000/±1000/±500/±250/±125 dps (默认 0x00 = ±2000 dps, 61 mdps/LSB)
 * - SPI 最大频率 10 MHz；SOFT_RST(4Ah) 需写 0xA5；PWR_CTRL(7Dh) 需写 0x0E 并等待 10 ms
 * - 温度公式：raw / 512.0f + 23.0f (切勿误用 TDK 公式 raw / 132.48f + 25.0f)
 * @version 0.2
 * @date 2026-12-26
 */

#pragma once

#include "imu_types.hpp"
#include "spi.hpp"

#include <cstdint>

namespace icm42688p_hxy {

/**
 * @brief 驱动错误类型
 */
enum class Error : uint8_t
{
    None = 0,
    DeviceNotReady,
    ChipId,
    Config,
    ReadFailed,
};

/**
 * @brief 加速度计量程（HXY 中文规格书 ACC_RANGE 41h: FS[1:0] = ±4/±8/±16/±32g）
 */
enum class AccelRange : uint8_t
{
    G4  = 0x00,
    G8  = 0x01,
    G16 = 0x02,
    G32 = 0x03,
};

/**
 * @brief 陀螺仪量程（GYR_RANGE 43h: FS[2:0]）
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
 * @brief 输出数据速率 (ODR)
 */
enum class Odr : uint8_t
{
    Hz12_5 = 0x05,
    Hz25   = 0x06,
    Hz50   = 0x07,
    Hz100  = 0x08,
    Hz200  = 0x09,
    Hz400  = 0x0A,
    Hz800  = 0x0B,
    Hz1600 = 0x0C,
    Hz3200 = 0x0D,
};

/**
 * @brief 运行时配置
 */
struct Config
{
    const struct spi_dt_spec* spi = nullptr;
    AccelRange accel_range = AccelRange::G32;
    GyroRange  gyro_range  = GyroRange::Dps2000;
    Odr        accel_odr   = Odr::Hz1600;
    Odr        gyro_odr    = Odr::Hz1600;
    bool       gyro_noise_perf = true;
};

/**
 * @brief 华轩阳 (HXY) ICM-42688P 底层驱动
 */
class Icm42688pHxy final : public imu_dev::Source
{
public:
    class Builder
    {
    public:
        Builder& Spi(const struct spi_dt_spec* spi)      { cfg_.spi = spi;             return *this; }
        Builder& AccelRange(icm42688p_hxy::AccelRange r) { cfg_.accel_range = r;       return *this; }
        Builder& GyroRange(icm42688p_hxy::GyroRange r)   { cfg_.gyro_range = r;        return *this; }
        Builder& AccelOdr(Odr odr)                       { cfg_.accel_odr = odr;       return *this; }
        Builder& GyroOdr(Odr odr)                        { cfg_.gyro_odr = odr;        return *this; }
        Builder& GyroNoisePerf(bool enable)              { cfg_.gyro_noise_perf = enable; return *this; }

        Icm42688pHxy Build() const { return Icm42688pHxy(cfg_); }

    private:
        Config cfg_{};
    };

    bool Init() override;
    bool Read(imu_dev::PhysicalSample& sample) override;
    Error LastError() const { return last_error_; }

private:
    explicit Icm42688pHxy(const Config& cfg);

    Config  config_          {};
    Spi     spi_             {};
    Error   last_error_      = Error::None;
    uint8_t current_segment_ = 0xFFU;

    float accel_sens_ = 0.0f;
    float gyro_sens_  = 0.0f;

    static constexpr uint32_t kSpiBufferSize = 16;
    uint8_t tx_[kSpiBufferSize] {};
    uint8_t rx_[kSpiBufferSize] {};

    bool ReadRaw(imu_dev::RawSample& raw);

    bool SoftReset();
    bool InitRegisters();
    bool SelectSegment(uint8_t segment);

    bool ReadRegs(uint8_t addr, uint8_t* data, uint32_t len);
    bool WriteChecked(uint8_t addr, uint8_t value);

    bool WriteReg(uint8_t addr, uint8_t value)
    {
        tx_[0] = addr;
        tx_[1] = value;
        return spi_.Send(tx_, 2);
    }

    bool ReadReg(uint8_t addr, uint8_t& value)
    {
        return ReadRegs(addr, &value, 1);
    }

    static float AccelSensitivity(AccelRange range);
    static float GyroSensitivity(GyroRange range);

    static float ConvertTemperature(int16_t raw)
    {
        constexpr float kFactor = 1.0f / 512.0f;
        constexpr float kOff    = 23.0f;
        return static_cast<float>(raw) * kFactor + kOff;
    }
};

} // namespace icm42688p_hxy
