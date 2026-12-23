/**
 * @file dm.hpp
 * @author qingyu
 * @brief 
 * @version 0.2
 * @date 2026-09-27
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include <cstdint>
#include <zephyr/sys/atomic.h>

enum class DmErrorStatus : uint8_t
{
    Disable        = 0x0,       // 失能
    Enable         = 0x1,       // 使能
    EncoderUncalib = 0x2,       // 输出轴编码器未校准
    OverVoltage    = 0x8,       // 超压
    UnderVoltage   = 0x9,       // 欠压
    OverCurrent    = 0xA,       // 过电流
    MosOvertemp    = 0xB,       // MOS 过温
    CoilOvertemp   = 0xC,       // 电机线圈过温
    CommLost       = 0xD,       // 通讯丢失
    Overload       = 0xE,       // 过载
};

enum class ControlMethon : uint8_t
{
    Mit = 0,                    // MIT控制模式
    Pos,                        // 位置速度控制模式
    Spd,                        // 速度控制模式
    Psi,                        // 力位控制模式
};

/**
 * @brief DM 达妙电机驱动
 *
 * ## MIT 模式用法说明
 *
 * 1. kp=0, kd≠0 — 给定 v_des 实现匀速转动，存在静差，kd 过大会引起震荡
 * 2. kp=0, kd=0 — 给定 t_ff 实现恒力矩输出；空转/轻载时若 t_ff 过大会持续加速
 * 3. kp≠0, kd=0 — 位置控制时 kd 不能赋 0，否则震荡甚至失控
 * 4. kp≠0, kd≠0 — 具体看官方文档
 */
class DmMotor final
{
public:
    static constexpr float kRad2Deg = 57.2957795f;          // 180° / π

    struct Config  {
        ControlMethon ctrl_met  = ControlMethon::Mit;

        uint16_t can_id     = 0x01;             // 发送给电机的控制帧 ID（TX）
        uint16_t master_id  = 0x00;             // 电机反馈帧的 ID（RX），建议 ≠ can_id

        float gearbox_ratio = 10.f;             // 电机减速比 (J4310)
        float wheel_r       = 0.1f;             // 车轮半径 (m)

        // 无 vel_kp/vel_kd——DM 协议只有位置环 Kp/Kd，无独立速度环系数
        float kp            = 0.0f;             // 位置环比例系数 [0, 500]
        float kd            = 0.0f;             // 位置环微分系数 [0, 5]

        float PMAX          = 12.5f;            // 位置量程 ±12.5 rad
        float VMAX          = 45.0f;            // 速度量程 ±45 rad/s
        float TMAX          = 18.0f;            // 转矩量程 ±18 N*m
    };

    /**
     * @brief 电机状态快照
     */
    struct Snapshot {
        float radian, angle, velocity, omega, torque, tmos, tcoil;
        DmErrorStatus err;
    };

    enum class Cmd : uint8_t {
        ClearErr = 0xFB,
        Enable   = 0xFC,
        Disable  = 0xFD,
        SaveZero = 0xFE,
    };

    // 控制模式值（写寄存器 0x0A）
    enum class CtrlModeVal : uint32_t {
        Mit = 1,
        Pos = 2,
        Spd = 3,
        Psi = 4,
    };

    // 寄存器读写/保存广播 CAN ID 与命令字
    static constexpr uint16_t kRegCanId = 0x7FF;

    enum class RegCmd : uint8_t {
        Read  = 0x33,
        Write = 0x55,
        Save  = 0xAA,
    };

    // 达妙电机寄存器地址（RID）
    enum class Reg : uint8_t {
        UvValue  = 0x00,    // 欠压保护阈值 (RW, float)
        KtValue  = 0x01,    // 扭矩常数 (RW, float)
        OtValue  = 0x02,    // 过温保护阈值 (RW, float)
        OcValue  = 0x03,    // 过流保护阈值 (RW, float)
        Acc      = 0x04,    // 加速度 (RW, float)
        Dec      = 0x05,    // 减速度 (RW, float)
        MaxSpd   = 0x06,    // 最大转速 (RW, float)
        MstId    = 0x07,    // 反馈报文 ID (RW, uint32)
        EscId    = 0x08,    // 电机接收 ID (RW, uint32)
        Timeout  = 0x09,    // 通信超时参数 (RW, uint32)
        CtrlMode = 0x0A,    // 控制模式 (RW, uint32)
        Damp     = 0x0B,    // 黏滞阻尼系数 (RO, float)
        Inertia  = 0x0C,    // 转动惯量 (RO, float)
        HwVer    = 0x0D,    // 保留 (RO, uint32)
        SwVer    = 0x0E,    // 固件版本 (RO, uint32)
        Sn       = 0x0F,    // 保留 (RO, uint32)
        Npp      = 0x10,    // 极对数 (RO, uint32)
        Rs       = 0x11,    // 相电阻 (RO, float)
        Ls       = 0x12,    // 相电感 (RO, float)
        Flux     = 0x13,    // 磁链 (RO, float)
        Gr       = 0x14,    // 减速比 (RO, float)
        Pmax     = 0x15,    // 位置映射上限 (RW, float)
        Vmax     = 0x16,    // 速度映射上限 (RW, float)
        Tmax     = 0x17,    // 力矩映射上限 (RW, float)
        IBw      = 0x18,    // 电流环带宽 (RW, float)
        KpAsr    = 0x19,    // 速度环比例增益 (RW, float)
        KiAsr    = 0x1A,    // 速度环积分增益 (RW, float)
        KpApr    = 0x1B,    // 位置环比例增益 (RW, float)
        KiApr    = 0x1C,    // 位置环积分增益 (RW, float)
        OvValue  = 0x1D,    // 过压保护阈值 (RW, float)
        Gref     = 0x1E,    // 齿轮传动力矩效率 (RW, float)
        Deta     = 0x1F,    // 速度环阻尼 (RW, float)
        VBw      = 0x20,    // 速度滤波带宽 (RW, float)
        IqC1     = 0x21,    // 电流环增强参数 (RW, float)
        VlC1     = 0x22,    // 速度环增强参数 (RW, float)
        CanBr    = 0x23,    // CAN 波特率编码 (RW, uint32)
        SubVer   = 0x24,    // 固件子版本 (RO, uint32)
        UOff     = 0x32,    // U 相偏置 (RO, float)
        VOff     = 0x33,    // V 相偏置 (RO, float)
        K1       = 0x34,    // 补偿系数 1 (RO, float)
        K2       = 0x35,    // 补偿系数 2 (RO, float)
        MOff     = 0x36,    // 角度偏置 (RO, float)
        Dir      = 0x37,    // 转动方向 (RO, float)
        PM       = 0x50,    // 电机位置 (RO, float)
        XOut     = 0x51,    // 输出轴位置 (RO, float)
    };

    /**
     * @brief 寄存器读/写/保存应答解析结果
     */
    struct RegReply {
        uint16_t id  = 0;   // 目标电机 ESC_ID
        uint8_t  cmd = 0;   // 0x33 读 / 0x55 写 / 0xAA 保存
        uint8_t  rid = 0;   // 寄存器地址
        uint32_t raw = 0;   // 原始 32 位小端值（Save 时为 0）
    };

    void Init(Config cfg);

    bool PwrLossCheck();

    void CanCpltRxCallback(uint8_t* buffer);

    /**
     * @brief 批量读——seqlock 保护，一次拿到所有值的一致快照
     */
    Snapshot ReadAll() const
    {
        Snapshot snap;
        atomic_t seq;
        for (;;) {
            seq = atomic_get(&seq_);
            if (seq & 1) continue;                  // 写中 → 重读
            snap.radian   = now_rad_;
            snap.angle    = now_ang_;
            snap.velocity = now_vel_;
            snap.omega    = now_omg_;
            snap.torque   = now_tor_;
            snap.tmos     = now_tmos_;
            snap.tcoil    = now_tcoil_;
            snap.err      = now_err_;
            if (atomic_get(&seq_) == seq) break;    // 读期间没被写 → 快照有效
        }
        return snap;
    }

    void PackCtrlFrame(uint8_t (&data)[8]);
    void PackCmdFrame (uint8_t (&data)[8], Cmd cmd);
    void PackSetCtrlMode(uint8_t (&data)[8], CtrlModeVal mode);

    // 寄存器操作（发送帧 CAN ID 固定为 kRegCanId = 0x7FF；返回帧在 MST_ID 上）
    void PackReadReg      (uint8_t (&data)[8], uint8_t rid) const;
    void PackWriteRegU32  (uint8_t (&data)[8], uint8_t rid, uint32_t value) const;
    void PackWriteRegFloat(uint8_t (&data)[8], uint8_t rid, float value) const;
    void PackSaveReg      (uint8_t (&data)[8]) const;

    static bool  ParseRegReply(RegReply& out, const uint8_t* data, uint8_t len = 8);
    static float RegRawToFloat(uint32_t raw);

    // 判断并解析针对本电机当前等待请求的寄存器应答（避免把普通 MIT 反馈误判为寄存器应答）
    void ExpectRegReply(RegCmd cmd, uint8_t rid);
    void ClearRegExpect();
    bool TryHandleRegReply(RegReply& out, const uint8_t* data, uint8_t len = 8);

    /**
     * @brief 清零多圈计数——SaveZero 后调用，让本地角度与电机内部零点对齐
     */
    void ResetEncoder()
    {
        pre_encoder_   = 0;
        total_round_   = 0;
        total_encoder_ = 0;
        now_rad_       = 0.0f;
        now_ang_       = 0.0f;
    }

    // 读取当前状态
    float GetNowRadian()      const { return now_rad_;    }         // 电机轴位置 (rad)
    float GetNowAngle()       const { return now_ang_;    }         // 电机轴角度 (°)
    float GetNowVelocity()    const { return now_vel_;    }         // 线速度 (m/s)
    float GetNowOmega()       const { return now_omg_;    }         // 当前角速度 (rad/s)
    float GetNowTorque()      const { return now_tor_;    }         // 转矩 (N*m)
    float GetNowTmos()        const { return now_tmos_;   }         // MOSFET 温度 (°C)
    float GetNowTcoil()       const { return now_tcoil_;  }         // 线圈温度 (°C)
    uint16_t GetTxId()        const { return cfg_.can_id; }         // 控制帧CAN ID
    DmErrorStatus GetNowErr() const { return now_err_;    }         // 电机故障状态

    // 读取目标值
    float GetTargetRadian()   const { return ctrl.target_radian_;   }   // rad
    float GetTargetAngle()    const { return ctrl.target_angle_;    }   // °
    float GetTargetVelocity() const { return ctrl.target_velocity_; }   // m/s（线速度）
    float GetTargetOmega()    const { return ctrl.target_omega_;    }   // rad/s（角速度）
    float GetTargetTorque()   const { return ctrl.target_torque_;   }   // N*m

    // 设定目标值
    // CtrlData 只认 rad / rad/s，其他单位自动转成协议值后再赋给 target_radian_ / target_omega_
    // Init() 之后调用（依赖 cfg_ 的 wheel_r / gearbox_ratio）
    void SetTargetRadian(float v)   { ctrl.target_radian_ = v; ctrl.target_angle_  = v * kRad2Deg; }
    void SetTargetAngle(float v)    { ctrl.target_angle_  = v; ctrl.target_radian_ = v / kRad2Deg; }

    void SetTargetVelocity(float v) 
	{
        ctrl.target_velocity_ = v;
        if (cfg_.wheel_r != 0.0f) {
            ctrl.target_omega_ = v / (cfg_.wheel_r * 0.5f) * cfg_.gearbox_ratio;
		}
    }

    void SetTargetOmega(float v) 
	{
        ctrl.target_omega_ = v;
        if (cfg_.wheel_r != 0.0f)
		{
            ctrl.target_velocity_ = v * cfg_.wheel_r * 0.5f / cfg_.gearbox_ratio;
		}
    }

    void SetTargetTorque(float v)   { ctrl.target_torque_ = v; }               // N*m

private:
    Config   cfg_    {};
    uint16_t esc_id_ = 0x01;                // 电机基础 ID（不含模式偏移，供 0x7FF 寄存器读写使用）

    atomic_t reg_expect_cmd_ = 0;           // 非 0 表示正在等待该命令字应答 (0x33/0x55/0xAA)
    uint8_t  reg_expect_rid_ = 0;           // 正在等待的寄存器地址

    float now_rad_          = 0.0f;         // 电机轴位置 (rad)
    float now_ang_          = 0.0f;         // 电机轴角度 (°)
    float now_vel_          = 0.0f;         // 当前线速度 (m/s)
    float now_omg_          = 0.0f;         // 当前角速度 (rad/s)
    float now_tor_          = 0.0f;         // 当前转矩 (N*m)
    float now_tmos_         = 0.0f;         // MOSFET 温度 (°C)
    float now_tcoil_        = 0.0f;         // 线圈温度 (°C)

    uint16_t pre_encoder_   = 0;
    int32_t  total_round_   = 0;
    int32_t  total_encoder_ = 0;

    uint32_t flag_          = 0;            // 接收计数（每帧+1）
    uint32_t pre_flag_      = 0;            // 上次检测的快照
    bool     power_lost_    = true;         // 断电标志

    struct
    {
        float target_radian_   = 0.0f;      // rad（控制协议所需的发送数据）
        float target_angle_    = 0.0f;      // ° = rad × kRad2Deg
        float target_velocity_ = 0.0f;      // m/s = omg × wheel_r × 0.5 / gearbox_ratio
        float target_omega_    = 0.0f;      // rad/s（控制协议所需的发送数据）
        float target_torque_   = 0.0f;      // N*m
    } ctrl;

    DmErrorStatus now_err_ = DmErrorStatus::Disable;    // 电机状态

    mutable atomic_t seq_   = 0;
};




























