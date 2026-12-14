/**
 * @file sbus.cpp
 * @author qingyu
 * @brief SBUS 协议解析与注册实现
 * @version 0.1
 * @date 2026-07-22
 */

#include "protocol_base.hpp"
#include "remote.hpp"
#include "sbus.hpp"
#include "log.hpp"

using namespace topic::remote_to;

namespace sbus {

static constexpr uint16_t kFrameSizeSBUS = 25;

class SbusProtocol final : public remote::RemoteProtocol
{
public:
    SbusProtocol()
    {
        line_cfg_.baudrate  = 100000;
        line_cfg_.parity    = UART_CFG_PARITY_EVEN;
        line_cfg_.stop_bits = UART_CFG_STOP_BITS_2;
        line_cfg_.data_bits = UART_CFG_DATA_BITS_8;
        line_cfg_.flow_ctrl = UART_CFG_FLOW_CTRL_NONE;
    }

    bool Validate(const uint8_t* buffer, uint8_t len) override;
    bool Decode(const uint8_t* buffer, uint8_t len, topic::remote_to::Message& pub) override;

private:
    static constexpr uint16_t kMin    = 353;
    static constexpr uint16_t kMax    = 1694;
    static constexpr uint16_t kCenter = 1024;

    static bool IsValidChannel(uint16_t v) { return v >= kMin && v <= kMax; }
    static void ClassifyTwoPos(uint16_t v, TwoPos& status);
    static void ClassifyThreePos(uint16_t v, ThreePos& status);
    static void DefaultFillOutputData(const OutputData& od, topic::remote_to::Message& pub);
};

bool SbusProtocol::Validate(const uint8_t* buffer, uint8_t len)
{
    if (len != kFrameSizeSBUS) return false;
    if (buffer[0] != 0x0F)     return false;
    if (buffer[24] != 0x00)    return false;

    const uint8_t* d = buffer + 1;
    uint16_t ch0 = (d[0]      | d[1] << 8) & 0x07FF;
    uint16_t ch1 = (d[1] >> 3 | d[2] << 5) & 0x07FF;
    uint16_t ch2 = (d[2] >> 6 | d[3] << 2 | d[4] << 10) & 0x07FF;
    uint16_t ch3 = (d[4] >> 1 | d[5] << 7) & 0x07FF;

    return IsValidChannel(ch0) && IsValidChannel(ch1) && IsValidChannel(ch2) && IsValidChannel(ch3);
}

bool SbusProtocol::Decode(const uint8_t* buffer, uint8_t len, Message& pub)
{
    constexpr float kInvChannelSpan = 1.0f / 660.0f;

    OutputData od {};

    const uint8_t* d = buffer + 1;
    uint16_t raw_ch0 = (d[0]      | d[1]  << 8) & 0x07FF;
    uint16_t raw_ch1 = (d[1] >> 3 | d[2]  << 5) & 0x07FF;
    uint16_t raw_ch2 = (d[2] >> 6 | d[3]  << 2 | d[4] << 10) & 0x07FF;
    uint16_t raw_ch3 = (d[4] >> 1 | d[5]  << 7) & 0x07FF;
    uint16_t raw_ch5 = (d[6] >> 7 | d[7]  << 1 | d[8] << 9) & 0x07FF;
    uint16_t raw_ch6 = (d[8] >> 2 | d[9]  << 6) & 0x07FF;
    uint16_t raw_ch7 = (d[9] >> 5 | d[10] << 3) & 0x07FF;

    if (!IsValidChannel(raw_ch0) || !IsValidChannel(raw_ch1) || !IsValidChannel(raw_ch2) || !IsValidChannel(raw_ch3)) {
        DUST_LOG_ERR("channel out of range");
        return false;
    }

    od.ch.chassisx = normChannelInv(raw_ch0, kCenter, kInvChannelSpan);
    od.ch.chassisy = normChannelInv(raw_ch1, kCenter, kInvChannelSpan);
    od.ch.yaw      = normChannelInv(raw_ch3, kCenter, kInvChannelSpan);
    od.ch.pitch    = normChannelInv(raw_ch2, kCenter, kInvChannelSpan);

    ClassifyTwoPos(raw_ch5, od.sw.sa);
    ClassifyThreePos(raw_ch6, od.sw.sb);
    ClassifyThreePos(raw_ch7, od.sw.sc);

    DefaultFillOutputData(od, pub);
    FillOutputData(od, pub);
    ValidateOutput(pub);

    return true;
}

void SbusProtocol::ClassifyTwoPos(uint16_t v, TwoPos& status)
{
    status = (v < kCenter) ? TwoPos::Up : TwoPos::Down;
}

void SbusProtocol::ClassifyThreePos(uint16_t v, ThreePos& status)
{
    if      (v == kMin) status = ThreePos::Up;
    else if (v == kMax) status = ThreePos::Down;
    else                status = ThreePos::Mid;
}

void SbusProtocol::DefaultFillOutputData(const OutputData& od, Message& pub)
{
    pub.chassisx = od.ch.chassisx;
    pub.chassisy = od.ch.chassisy;
    pub.yaw      = od.ch.yaw;
    pub.pitch    = od.ch.pitch;

    pub.chassis_mode = (od.sw.sa == TwoPos::Up) ? ChassisMode::Normal : ChassisMode::Spin;

    switch (od.sw.sb) {
        case ThreePos::Up:   pub.shoot_ctrl  = StartMode::On;  break;
        case ThreePos::Down: pub.reload_ctrl = StartMode::On;  break;
        case ThreePos::Mid:
        default:
            pub.shoot_ctrl  = StartMode::Off;
            pub.reload_ctrl = StartMode::Off;
            break;
    }

    pub.autoaim_ctrl = (od.sw.sc == ThreePos::Up) ? StartMode::On : StartMode::Off;
}

__weak void FillOutputData(const OutputData& od, topic::remote_to::Message& pub)
{
    (void)od;
    (void)pub;
}

REGISTER_REMOTE(SbusProtocol, kFrameSizeSBUS, remote::Priority::Medium, 3, sbus);

} // namespace sbus
