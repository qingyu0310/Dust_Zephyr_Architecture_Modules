/**
 * @file dr16.cpp
 * @author qingyu
 * @brief DR16 协议解析与注册实现
 * @version 0.1
 * @date 2026-05-12
 */

#include "protocol_base.hpp"
#include "remote.hpp"
#include "dr16.hpp"
#include "log.hpp"

using namespace topic::remote_to;

namespace dr16 {

static constexpr uint16_t kFrameSizeDR16 = 18;

class Dr16Protocol final : public remote::RemoteProtocol
{
public:
    Dr16Protocol()
    {
        line_cfg_.baudrate  = 100000;
        line_cfg_.parity    = UART_CFG_PARITY_EVEN;
        line_cfg_.stop_bits = UART_CFG_STOP_BITS_1;
        line_cfg_.data_bits = UART_CFG_DATA_BITS_8;
        line_cfg_.flow_ctrl = UART_CFG_FLOW_CTRL_NONE;
    }

    bool Validate(const uint8_t* buffer, uint8_t len) override;
    bool Decode(const uint8_t* buffer, uint8_t len, topic::remote_to::Message& pub) override;

private:
    static constexpr uint16_t kMinChannel = 364;
    static constexpr uint16_t kMaxChannel = 1684;

    static bool IsValidChannel(uint16_t ch0, uint16_t ch1, uint16_t ch2, uint16_t ch3);
    static bool IsValidSwitch(uint8_t sw1, uint8_t sw2);
    static void DefaultFillOutputData(const OutputData& od, topic::remote_to::Message& pub);
};

bool Dr16Protocol::Validate(const uint8_t* buffer, uint8_t len)
{
    if (len != kFrameSizeDR16) return false;

    uint16_t ch0 = ( buffer[0]       | (buffer[1] << 8)) & 0x07FF;
    uint16_t ch1 = ((buffer[1] >> 3) | (buffer[2] << 5)) & 0x07FF;
    uint16_t ch2 = ((buffer[2] >> 6) | (buffer[3] << 2)  | (buffer[4] << 10)) & 0x07FF;
    uint16_t ch3 = ((buffer[4] >> 1) | (buffer[5] << 7)) & 0x07FF;

    if (!IsValidChannel(ch0, ch1, ch2, ch3)) return false;

    uint8_t sw1 = ((buffer[5] >> 4) & 0x0C) >> 2;
    uint8_t sw2 = ((buffer[5] >> 4) & 0x03);

    return IsValidSwitch(sw1, sw2);
}

bool Dr16Protocol::Decode(const uint8_t* buffer, uint8_t len, Message& pub)
{
    uint16_t ch0 = ( buffer[0]       | (buffer[1] << 8)) & 0x07FF;
    uint16_t ch1 = ((buffer[1] >> 3) | (buffer[2] << 5)) & 0x07FF;
    uint16_t ch2 = ((buffer[2] >> 6) | (buffer[3] << 2)  | (buffer[4] << 10)) & 0x07FF;
    uint16_t ch3 = ((buffer[4] >> 1) | (buffer[5] << 7)) & 0x07FF;

    if (!IsValidChannel(ch0, ch1, ch2, ch3)) {
        DUST_LOG_ERR("channel out of range");
        return false;
    }

    uint8_t sw1 = ((buffer[5] >> 4) & 0x0C) >> 2;
    uint8_t sw2 = ((buffer[5] >> 4) & 0x03);

    if (!IsValidSwitch(sw1, sw2)) {
        DUST_LOG_ERR("invalid switch");
        return false;
    }

    OutputData od {};
    od.sw.sw1 = sw1;
    od.sw.sw2 = sw2;

    int16_t dx = static_cast<int16_t>(buffer[6]  | (buffer[7] << 8));
    int16_t dy = static_cast<int16_t>(buffer[8]  | (buffer[9] << 8));
    int16_t dz = static_cast<int16_t>(buffer[10] | (buffer[11] << 8));

    constexpr int16_t kCenter         = 1024;
    constexpr float   kInvChannelSpan = 1.0f / 660.0f;

    od.ch.chassisx = normChannelInv(ch0, kCenter, kInvChannelSpan);
    od.ch.chassisy = normChannelInv(ch1, kCenter, kInvChannelSpan);
    od.ch.yaw      = normChannelInv(ch2, kCenter, kInvChannelSpan);
    od.ch.pitch    = normChannelInv(ch3, kCenter, kInvChannelSpan);

    od.mouse.x     = normMouse(static_cast<float>(dx));
    od.mouse.y     = normMouse(static_cast<float>(dy));
    od.mouse.z     = normMouse(static_cast<float>(dz));

    od.mouse.left  = buffer[12] != 0;
    od.mouse.right = buffer[13] != 0;

    od.keyboard.all = buffer[14];

    DefaultFillOutputData(od, pub);
    FillOutputData(od, pub);
    ValidateOutput(pub);

    return true;
}

void Dr16Protocol::DefaultFillOutputData(const OutputData& od, Message& pub)
{
    constexpr float    kMouseSensitivityX = 30.0f;
    constexpr float    kMouseSensitivityY = 2.0f;
    constexpr uint16_t kKeyboardMode      = 0;

    static KeyboardState keyboard_state_ { kKeyboardMode };

    Keyboard kb {};
    keyboard_state_.Process(kb, od.keyboard);

    pub.chassisy = kb.w ? 1.0f : kb.s ? -1.0f : od.ch.chassisy;
    pub.chassisx = kb.a ? 1.0f : kb.d ? -1.0f : od.ch.chassisx;
    pub.pitch    = ClampAxis(od.mouse.y * kMouseSensitivityY + od.ch.pitch);
    pub.yaw      = ClampAxis(od.mouse.x * kMouseSensitivityX + od.ch.yaw);

    pub.shoot_ctrl  = (od.sw.sw1 == SWITCH_UP) ? StartMode::On : StartMode::Off;
    pub.reload_ctrl = (od.sw.sw2 == SWITCH_UP) ? StartMode::On : StartMode::Off;
}

__weak void FillOutputData(const OutputData& od, topic::remote_to::Message& pub)
{
    (void)od;
    (void)pub;
}

bool Dr16Protocol::IsValidChannel(uint16_t ch0, uint16_t ch1, uint16_t ch2, uint16_t ch3)
{
    if (ch0 < kMinChannel || ch0 > kMaxChannel) return false;
    if (ch1 < kMinChannel || ch1 > kMaxChannel) return false;
    if (ch2 < kMinChannel || ch2 > kMaxChannel) return false;
    if (ch3 < kMinChannel || ch3 > kMaxChannel) return false;
    return true;
}

bool Dr16Protocol::IsValidSwitch(uint8_t sw1, uint8_t sw2)
{
    if (sw1 != SWITCH_UP && sw1 != SWITCH_MID && sw1 != SWITCH_DOWN) return false;
    if (sw2 != SWITCH_UP && sw2 != SWITCH_MID && sw2 != SWITCH_DOWN) return false;
    return true;
}

REGISTER_REMOTE(Dr16Protocol, kFrameSizeDR16, remote::Priority::High, 3, dr16);

} // namespace dr16
