/**
 * @file imu_types.hpp
 * @author qingyu
 * @brief IMU 公共数据类型与后端数据源接口
 * @version 0.3
 * @date 2026-12-14
 */

#pragma once

#include <cstdint>

namespace imu_dev {

/**
 * @brief 原始 IMU 寄存器样本
 */
struct RawSample
{
    int16_t accel[3] = {0, 0, 0};
    int16_t gyro[3]  = {0, 0, 0};
    int16_t temp     = 0;
};

/**
 * @brief 物理量 IMU 样本（未经上层零偏/比例校准）
 */
struct PhysicalSample
{
    float gyro[3]  = {0.0f, 0.0f, 0.0f};   // rad/s
    float accel[3] = {0.0f, 0.0f, 0.0f};   // m/s^2
    float temp     = 0.0f;                 // degC
};

/**
 * @brief IMU 后端数据源统一接口（仅硬件初始化与物理量读取）
 */
class Source
{
public:
    virtual ~Source() = default;

    /**
     * @brief 初始化底层 IMU 器件
     */
    virtual bool Init() = 0;

    /**
     * @brief 读取一帧物理量样本（未经零偏/比例修正）
     */
    virtual bool Read(PhysicalSample& sample) = 0;
};

} // namespace imu_dev

using Source = imu_dev::Source;

/**
 * @brief 一帧经过校准与步长标注的 IMU 工程量样本
 */
struct Sample
{
    float gyro[3]  = {0.0f, 0.0f, 0.0f};
    float accel[3] = {0.0f, 0.0f, 0.0f};
    float temp     = 0.0f;
    float dt       = 0.001f;           // 积分步长(s)，EKF 姿态解算使用
};

/**
 * @brief IMU 零偏校准参数
 */
struct ImuOffsetData
{
    float gyro_offset[3]  = {0.0f, 0.0f, 0.0f};
    float accel_offset[3] = {0.0f, 0.0f, 0.0f};
};

/**
 * @brief IMU 灵敏度比例
 */
struct ImuScaleData
{
    float gyro_scale[3]  = {1.0f, 1.0f, 1.0f};
    float accel_scale[3] = {1.0f, 1.0f, 1.0f};
};
