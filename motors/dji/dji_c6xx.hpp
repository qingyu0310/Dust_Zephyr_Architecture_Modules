/**
 * @file dji_c6xx.hpp
 * @author qingyu
 * @brief DJI C610 / C620 电机驱动 —— CAN 数据解析与状态回馈
 * @version 0.2
 * @date 2026-09-27
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include "stdint.h"
#include <zephyr/sys/atomic.h>

namespace motor::dji {

/**
 * @brief DJI C610 电调（M2006 电机）
 *
 * 反馈帧（1KHz）:
 *   [0-1] 转子机械角度  (0~8191 → 0~360°)
 *   [2-3] 转子转速       (rpm, int16)
 *   [4-5] 实际输出转矩   (raw * 5/16384 → A)
 *   [6-7] Null
 */
class DjiC610 final
{
public:
    struct Config {
        uint16_t rx_id         = 0x201;
        float    gearbox_ratio = 3591.f / 187.f;
        float    wheel_r       = 0.1f;
        float    torque_k      = 0.18f;       // M2006 转矩常数 (N·m/A)
    };

    struct Snapshot {
        float radian, angle, omega, current, torque, velocity;
    };

    void Init(Config cfg) { cfg_ = cfg; }
    void CanCpltRxCallback(uint8_t* buffer);

    /**
     * @brief 把目标电流写入 C610 控制帧的对应槽位（大端 int16）
     * @param data    8 字节控制帧数据
     * @param current 目标电流 A
     */
    void PackCurrent(uint8_t* data, float current) const { PackCurrentTo(data, Slot(), current); }

    /**
     * @brief 把目标电流写入指定槽位（大端 int16）
     * @param data    8 字节控制帧数据
     * @param slot    控制帧槽位 0–3
     * @param current 目标电流 A
     */
    void PackCurrentTo(uint8_t* data, uint8_t slot, float current) const
    {
        const int16_t raw = static_cast<int16_t>(current * kCurrentScale);

        data[slot * 2]     = static_cast<uint8_t>(raw >> 8);
        data[slot * 2 + 1] = static_cast<uint8_t>(raw & 0xFF);
    }

    Snapshot ReadAll() const
    {
        Snapshot snap;
        atomic_t seq;
        for (;;) {
            seq = atomic_get(&seq_);
            if (seq & 1) continue;                  // 写中 → 重读
            snap.radian      = now_rad_;
            snap.angle       = now_angle_;
            snap.omega       = now_omega_;
            snap.current     = now_current_;
            snap.torque      = now_torque_;
            snap.velocity    = now_velocity_;
            if (atomic_get(&seq_) == seq) break;    // 读期间没被写 → 快照有效
        }
        return snap;
    }

    float GetCurrentMax()     const { return kCurrentMax;   }
    float GetNowRadian()      const { return now_rad_;      }
    float GetNowAngle()       const { return now_angle_;    }
    float GetNowOmega()       const { return now_omega_;    }
    float GetNowCurrent()     const { return now_current_;  }
    float GetNowTorque()      const { return now_torque_;   }
    float GetNowVelocity()    const { return now_velocity_; }

private:
    static constexpr uint16_t kEncPerRound   = 8192;
    static constexpr float    kCurrentK      = 10.0f / 16384.0f;
    static constexpr float    kCurrentMax    = 10.0f;
    static constexpr float    kCurrentScale  = 16384.0f / 10.0f;		// ±10A 对应 ±16384
    static constexpr uint16_t kControlBaseId = 0x201;					// 控制帧槽位基准

    uint8_t Slot() const { return static_cast<uint8_t>(cfg_.rx_id - kControlBaseId); }

    Config cfg_ {};

    uint32_t last_enc_   = 0;
    int32_t  total_enc_  = 0;
    int32_t  total_round_ = 0;

    float now_rad_      = 0.0f;
    float now_angle_    = 0.0f;
    float now_omega_    = 0.0f;
    float now_current_  = 0.0f;
    float now_torque_   = 0.0f;
    float now_velocity_ = 0.0f;

    mutable atomic_t seq_ = 0;
};

/**
 * @brief DJI C620 电调（M3508 电机）
 *
 * 反馈帧（1KHz）:
 *   [0-1] 编码器         (16bit)
 *   [2-3] 转子转速       (rpm, int16)
 *   [4-5] 实际电流       (raw * 20/16384 → A)
 *   [6]   MOS 温度
 *   [7]   Null
 */
class DjiC620 final
{
public:
    struct Config {
        uint16_t rx_id         = 0x201;
        float    gearbox_ratio = 3591.f / 187.f;
        float    wheel_r       = 0.1f;
        float    torque_k      = 0.3f;       // M3508 转矩常数 (N·m/A)
    };

    struct Snapshot {
        float radian, angle, omega, current, torque, velocity, temperature;
    };

    void Init(Config cfg) { cfg_ = cfg; }
    void CanCpltRxCallback(uint8_t* buffer);

    /**
     * @brief 把目标电流写入 C620 控制帧的对应槽位（大端 int16）
     * @param data    8 字节控制帧数据
     * @param current 目标电流 A
     */
    void PackCurrent(uint8_t* data, float current) const { PackCurrentTo(data, Slot(), current); }

    /**
     * @brief 把目标电流写入指定槽位（大端 int16）
     * @param data    8 字节控制帧数据
     * @param slot    控制帧槽位 0–3
     * @param current 目标电流 A
     */
    void PackCurrentTo(uint8_t* data, uint8_t slot, float current) const
    {
        const int16_t raw = static_cast<int16_t>(current * kCurrentScale);

        data[slot * 2]     = static_cast<uint8_t>(raw >> 8);
        data[slot * 2 + 1] = static_cast<uint8_t>(raw & 0xFF);
    }

    Snapshot ReadAll() const
    {
        Snapshot snap;
        atomic_t seq;
        for (;;) {
            seq = atomic_get(&seq_);
            if (seq & 1) continue;                  // 写中 → 重读
            snap.radian      = now_rad_;
            snap.angle       = now_angle_;
            snap.omega       = now_omega_;
            snap.current     = now_current_;
            snap.torque      = now_torque_;
            snap.velocity    = now_velocity_;
            snap.temperature = now_temp_;
            if (atomic_get(&seq_) == seq) break;    // 读期间没被写 → 快照有效
        }
        return snap;
    }
    float GetCurrentMax()     const { return kCurrentMax;   }
    float GetNowRadian()      const { return now_rad_;      }
    float GetNowAngle()       const { return now_angle_;    }
    float GetNowOmega()       const { return now_omega_;    }
    float GetNowCurrent()     const { return now_current_;  }
    float GetNowTorque()      const { return now_torque_;   }
    float GetNowVelocity()    const { return now_velocity_; }
    float GetNowTemperature() const { return now_temp_;     }

private:
    static constexpr uint16_t kEncPerRound   = 8192;
    static constexpr float    kCurrentK      = 20.0f / 16384.0f;
    static constexpr float    kCurrentMax    = 20.0f;
    static constexpr float    kCurrentScale  = 16384.0f / 20.0f;		// ±20A 对应 ±16384
    static constexpr uint16_t kControlBaseId = 0x201;					// 控制帧槽位基准

    uint8_t Slot() const { return static_cast<uint8_t>(cfg_.rx_id - kControlBaseId); }

    Config cfg_ {};

    uint32_t last_enc_   = 0;
    int32_t  total_enc_  = 0;
    int32_t  total_round_ = 0;

    float now_rad_      = 0.0f;
    float now_angle_    = 0.0f;
    float now_omega_    = 0.0f;
    float now_current_  = 0.0f;
    float now_torque_   = 0.0f;
    float now_velocity_ = 0.0f;
    float now_temp_     = 0.0f;

    mutable atomic_t seq_ = 0;
};

} // namespace motor::dji
