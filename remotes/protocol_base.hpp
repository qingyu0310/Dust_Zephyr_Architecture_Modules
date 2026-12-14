/**
 * @file protocol_base.hpp
 * @author qingyu
 * @brief 遥控协议共用类型与映射工具
 * @version 0.1
 * @date 2026-05-12
 */

#pragma once

#include <cstdint>
#include "remote_to.hpp"

struct Mouse
{
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float left = 0.0f, right = 0.0f;
};

union Keyboard
{
    uint16_t all;
    struct {
        uint16_t w     : 1;  // bit 0
        uint16_t s     : 1;  // bit 1
        uint16_t a     : 1;  // bit 2
        uint16_t d     : 1;  // bit 3
        uint16_t shift : 1;  // bit 4
        uint16_t ctrl  : 1;  // bit 5
        uint16_t q     : 1;  // bit 6
        uint16_t e     : 1;  // bit 7
        uint16_t r     : 1;  // bit 8
        uint16_t f     : 1;  // bit 9
        uint16_t g     : 1;  // bit 10
        uint16_t z     : 1;  // bit 11
        uint16_t x     : 1;  // bit 12
        uint16_t c     : 1;  // bit 13
        uint16_t v     : 1;  // bit 14
        uint16_t b     : 1;  // bit 15
    };
};

struct KeyboardState
{
public:
    KeyboardState() : keyboard_mode(0) {}
    explicit KeyboardState(uint16_t mode) : keyboard_mode(mode) {}

    void Process(Keyboard& current_output, const Keyboard& current_raw)
    {
        uint16_t trigger     =  current_raw.all & (~last_raw_all);
        uint16_t toggle_mask =  keyboard_mode;
        toggle_output.all   ^= (trigger & toggle_mask);
        uint16_t normal_mask = ~toggle_mask;
        current_output.all   = (toggle_output.all & toggle_mask) | (current_raw.all   & normal_mask);

        last_raw_all = current_raw.all;
    }

private:
    const uint16_t keyboard_mode;

    Keyboard toggle_output {};
    uint16_t last_raw_all  = 0;
};

inline float normChannel(int16_t v, int16_t center, int16_t max)
{
    float maxDist = max - center;
    float r = (static_cast<float>(v) - center) / maxDist;
    if (r >  1.0f) r =  1.0f;
    if (r < -1.0f) r = -1.0f;
    return r;
}

inline float normChannelInv(int16_t v, int16_t center, float inv_max_dist)
{
    float r = (static_cast<float>(v) - static_cast<float>(center)) * inv_max_dist;
    if (r >  1.0f) r =  1.0f;
    if (r < -1.0f) r = -1.0f;
    return r;
}

inline float normMouse(float v)
{
    constexpr float kInvNorm = 1.0f / 32767.0f;
    return v * kInvNorm;
}

inline float ClampAxis(float v)
{
    if (!(v == v)) return  0.0f;
    if (v >  1.0f) return  1.0f;
    if (v < -1.0f) return -1.0f;
    return v;
}

inline void ValidateOutput(topic::remote_to::Message& pub)
{
    pub.chassisx = ClampAxis(pub.chassisx);
    pub.chassisy = ClampAxis(pub.chassisy);
    pub.yaw      = ClampAxis(pub.yaw);
    pub.pitch    = ClampAxis(pub.pitch);

    if (pub.start1  > topic::remote_to::StartMode::On)    pub.start1  = topic::remote_to::StartMode::Off;
    if (pub.start2  > topic::remote_to::StartMode::On)    pub.start2  = topic::remote_to::StartMode::Off;
    if (pub.start3  > topic::remote_to::StartMode::On)    pub.start3  = topic::remote_to::StartMode::Off;
    if (pub.start4  > topic::remote_to::StartMode::On)    pub.start4  = topic::remote_to::StartMode::Off;
    if (pub.start5  > topic::remote_to::StartMode::On)    pub.start5  = topic::remote_to::StartMode::Off;
    if (pub.start6  > topic::remote_to::StartMode::On)    pub.start6  = topic::remote_to::StartMode::Off;
    if (pub.start7  > topic::remote_to::StartMode::On)    pub.start7  = topic::remote_to::StartMode::Off;
    if (pub.switch1 > topic::remote_to::SwitchMode::Down) pub.switch1 = topic::remote_to::SwitchMode::Mid;
    if (pub.switch2 > topic::remote_to::SwitchMode::Down) pub.switch2 = topic::remote_to::SwitchMode::Mid;
    if (pub.switch3 > topic::remote_to::SwitchMode::Down) pub.switch3 = topic::remote_to::SwitchMode::Mid;
    if (pub.switch4 > topic::remote_to::SwitchMode::Down) pub.switch4 = topic::remote_to::SwitchMode::Mid;
}
