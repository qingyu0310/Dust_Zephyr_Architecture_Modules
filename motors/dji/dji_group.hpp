/**
 * @file dji_group.hpp
 * @author qingyu
 * @brief DJI C610 / C620 电机模板组——任意 N 颗电机的接收、快照与自动分帧发送
 * @version 0.1
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>
#include <cstring>
#include <zephyr/kernel.h>

#include "dji_c6xx.hpp"
#include "to_can_tx.hpp"

namespace motor::dji {

/**
 * @brief N 颗同型号 DJI 电机的模板组
 *
 * - 反馈 ID 连续：rx_id_base + 0 .. + N - 1，接收由使用者逐颗注册 CAN_RX_HANDLER
 * - 控制帧 0x200 一帧四槽，组不跨帧
 * - N 上限 4（一帧控制帧的槽数）
 *
 * @tparam Motor DjiC610 或 DjiC620
 * @tparam N     电机数量 1..4
 */
template <typename Motor, uint8_t N>
class DjiGroup final
{
public:
    static_assert(N >= 1 && N <= 4, "DJI group supports 1..4 motors (one 0x200 frame)");

    /**
     * @brief 组配置：同组电机共用一组机械参数
     */
    struct Config
    {
        uint16_t rx_id_base    = 0x201;     // 第一颗电机的反馈 ID
        k_msgq*  tx_queue      = nullptr;   // 控制帧发送队列（user_canX_msgq）
        float    gearbox_ratio = 1.0f;      // 减速比
        float    wheel_r       = 0.1f;      // 轮半径 m
        float    torque_k      = 0.3f;      // 转矩常数 N·m/A
        uint32_t online_age_ms = 100;       // 在线判定阈值 ms
    };

    /**
     * @brief 初始化 N 颗电机
     * @param cfg 组配置
     * @return true=成功；发送队列为空时失败
     */
    bool Init(const Config& cfg)
    {
        if (cfg.tx_queue == nullptr) {
            return false;
        }

        cfg_ = cfg;

        for (uint8_t i = 0; i < N; ++i)
        {
            typename Motor::Config m {};

            m.rx_id         = static_cast<uint16_t>(cfg_.rx_id_base + i);
            m.gearbox_ratio = cfg_.gearbox_ratio;
            m.wheel_r       = cfg_.wheel_r;
            m.torque_k      = cfg_.torque_k;

            motor_[i].Init(m);
        }

        ready_ = true;
        return true;
    }

    /**
     * @brief 读取指定槽的反馈快照
     * @param slot 槽位 0..N-1
     * @return 快照；越界或未初始化返回全零
     */
    typename Motor::Snapshot Read(uint8_t slot) const
    {
        return (slot < N) ? motor_[slot].ReadAll() : typename Motor::Snapshot {};
    }

    /**
     * @brief 距该槽最近一次反馈的时间
     * @param slot 槽位 0..N-1
     * @return ms，饱和 0xFFFF（从未收到）
     */
    uint16_t AgeMs(uint8_t slot) const
    {
        if (slot >= N) {
            return UINT16_MAX;
        }

        const uint32_t last_us = last_rx_us_[slot];
        if (last_us == 0) {
            return UINT16_MAX;
        }

        const int32_t diff = static_cast<int32_t>(NowUs() - last_us);
        if (diff <= 0) {
            return 0;
        }

        const uint32_t age = static_cast<uint32_t>(diff) / 1000u;

        return static_cast<uint16_t>(age > UINT16_MAX ? UINT16_MAX : age);
    }

    /**
     * @brief 该槽是否在线
     * @param slot 槽位 0..N-1
     * @return true=AgeMs < online_age_ms
     */
    bool Online(uint8_t slot) const { return AgeMs(slot) < cfg_.online_age_ms; }

    /**
     * @brief 整组的在线位图（组共用，一个 uint8 覆盖所有槽）
     * @return bit i = 槽 i 在线；i >= N 的位为 0
     */
    uint8_t OnlineMask() const
    {
        uint8_t mask = 0;

        for (uint8_t i = 0; i < N; ++i) {
            mask |= static_cast<uint8_t>(Online(i) ? 1u : 0u) << i;
        }

        return mask;
    }

    /**
     * @brief CAN 接收（ISR 上下文）：槽位由注册行给出
     * @param slot 槽位 0..N-1
     * @param data 8 字节反馈数据
     */
    void OnRx(uint8_t slot, uint8_t* data)
    {
        if (!ready_ || slot >= N) {
            return;
        }

        motor_[slot].CanCpltRxCallback(data);
        last_rx_us_[slot] = NowUs();
    }

    /**
     * @brief 按安培值下发整组电流，自动分帧
     * @param current 各槽目标电流 A
     */
    void Publish(const float (&current)[N])
    {
        PackFrames([&](uint8_t slot, uint8_t in_slot, uint8_t* data) 
		{
			motor_[slot].PackCurrentTo(data, in_slot, current[slot]); 
		});
    }

    /**
     * @brief 按原始 int16 下发整组电流，自动分帧
     * @param raw 各槽原始值（C620：±16384 ↔ ±20 A）
     */
    void PublishRaw(const int16_t (&raw)[N])
    {
        PackFrames([&](uint8_t slot, uint8_t in_slot, uint8_t* data) 
		{
            const uint16_t v = static_cast<uint16_t>(raw[slot]);

            data[in_slot * 2]     = static_cast<uint8_t>(v >> 8);
            data[in_slot * 2 + 1] = static_cast<uint8_t>(v & 0xFF);
        });
    }

private:
    static constexpr uint16_t kFrameId = 0x200;         // 一组固定一帧

    static uint32_t NowUs()
    {
        return static_cast<uint32_t>(k_cyc_to_us_floor64(k_cycle_get_64()));
    }

    /**
     * @brief 逐槽打包成 0x200 一帧（未用槽写 0），整帧入队
     * @param pack 回调 (slot, in_frame_slot, data)
     */
    template <typename Pack>
    void PackFrames(Pack pack)
    {
        topic::to_can_tx::Message msg {};

        msg.tx_id   = kFrameId;
        msg.version = ++tx_version_;

        std::memset(msg.data, 0, sizeof(msg.data));

        for (uint8_t slot = 0; slot < N; ++slot) {
            pack(slot, slot, msg.data);
        }

        k_msgq_put(cfg_.tx_queue, &msg, K_NO_WAIT);
    }

    Config   cfg_ {};
    Motor    motor_[N] {};
    uint32_t last_rx_us_[N] {};
    uint32_t tx_version_ = 0;
    bool     ready_ = false;
};

} // namespace motor::dji
