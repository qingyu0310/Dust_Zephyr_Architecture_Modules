/**
 * @file vt12.cpp
 * @author qingyu
 * @brief VT12 协议解析与注册实现
 * @version 0.1
 * @date 2026-05-12
 */

#include "protocol_base.hpp"
#include "remote.hpp"
#include "vt12.hpp"

using namespace topic::remote_to;

namespace vt12 {

static constexpr uint16_t kFrameSizeVT12 = 16;

class Vt12Protocol final : public remote::RemoteProtocol
{
public:
    Vt12Protocol()
    {
        line_cfg_.baudrate  = 115200;
        line_cfg_.parity    = UART_CFG_PARITY_NONE;
        line_cfg_.stop_bits = UART_CFG_STOP_BITS_1;
        line_cfg_.data_bits = UART_CFG_DATA_BITS_8;
        line_cfg_.flow_ctrl = UART_CFG_FLOW_CTRL_NONE;
    }

    bool Validate(const uint8_t* buffer, uint8_t len) override;
    bool Decode(const uint8_t* buffer, uint8_t len, topic::remote_to::Message& pub) override;

private:
    static void DefaultFillOutputData(const OutputData& od, topic::remote_to::Message& pub);
};

bool Vt12Protocol::Validate(const uint8_t* buffer, uint8_t len)
{
    if (len != kFrameSizeVT12) return false;
    if (buffer[0] != 0xA5)     return false;

    int16_t dx = static_cast<int16_t>(static_cast<uint16_t>(buffer[6])  | (static_cast<uint16_t>(buffer[7])  << 8));
    int16_t dy = static_cast<int16_t>(static_cast<uint16_t>(buffer[8])  | (static_cast<uint16_t>(buffer[9])  << 8));
    int16_t dz = static_cast<int16_t>(static_cast<uint16_t>(buffer[10]) | (static_cast<uint16_t>(buffer[11]) << 8));

    constexpr int16_t kMouseMax = 32767;
    if (dx < -kMouseMax || dx > kMouseMax) return false;
    if (dy < -kMouseMax || dy > kMouseMax) return false;
    if (dz < -kMouseMax || dz > kMouseMax) return false;

    if (buffer[12] > 1) return false;
    if (buffer[13] > 1) return false;

    return true;
}

bool Vt12Protocol::Decode(const uint8_t* buffer, uint8_t len, Message& pub)
{
    OutputData od {};

    int16_t dx = static_cast<int16_t>(static_cast<uint16_t>(buffer[6])  | (static_cast<uint16_t>(buffer[7])  << 8));
    int16_t dy = static_cast<int16_t>(static_cast<uint16_t>(buffer[8])  | (static_cast<uint16_t>(buffer[9])  << 8));
    int16_t dz = static_cast<int16_t>(static_cast<uint16_t>(buffer[10]) | (static_cast<uint16_t>(buffer[11]) << 8));

    od.mouse.x     = normMouse(static_cast<float>(dx));
    od.mouse.y     = normMouse(static_cast<float>(dy));
    od.mouse.z     = normMouse(static_cast<float>(dz));
    od.mouse.left  = buffer[12] != 0;
    od.mouse.right = buffer[13] != 0;

    od.keyboard.all = static_cast<uint16_t>(static_cast<uint16_t>(buffer[14]) | (static_cast<uint16_t>(buffer[15]) << 8));

    DefaultFillOutputData(od, pub);
    FillOutputData(od, pub);
    ValidateOutput(pub);

    return true;
}

void Vt12Protocol::DefaultFillOutputData(const OutputData& od, Message& pub)
{
    constexpr float    kMouseSensitivityX = 30.0f;
    constexpr float    kMouseSensitivityY = 2.0f;
    constexpr uint16_t kKeyboardMode      = 0;

    static KeyboardState keyboard_state_ { kKeyboardMode };

    Keyboard kb {};
    keyboard_state_.Process(kb, od.keyboard);

    pub.chassisy = kb.w ? 1.0f : kb.s ? -1.0f : 0.0f;
    pub.chassisx = kb.a ? 1.0f : kb.d ? -1.0f : 0.0f;
    pub.pitch    = ClampAxis(od.mouse.y * kMouseSensitivityY);
    pub.yaw      = ClampAxis(od.mouse.x * kMouseSensitivityX);

    pub.chassis_mode  = kb.shift       ? ChassisMode::Spin : ChassisMode::Normal;
    pub.shoot_ctrl    = kb.f           ? StartMode::On     : StartMode::Off;
    pub.reload_ctrl   = od.mouse.left  ? StartMode::On     : StartMode::Off;
    pub.autoaim_ctrl  = od.mouse.right ? StartMode::On     : StartMode::Off;
    pub.supercap_ctrl = kb.v           ? StartMode::On     : StartMode::Off;
}

__weak void FillOutputData(const OutputData& od, topic::remote_to::Message& pub)
{
    (void)od;
    (void)pub;
}

REGISTER_REMOTE(Vt12Protocol, kFrameSizeVT12, remote::Priority::Medium, 3, vt12);

} // namespace vt12
