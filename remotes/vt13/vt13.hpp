/**
 * @file vt13.hpp
 * @author qingyu
 * @brief VT13 协议输出数据结构与后处理接口
 * @version 0.1
 * @date 2026-11-01
 */

#pragma once

#include "protocol_base.hpp"
#include "remote_to.hpp"

namespace vt13 {

enum SwitchCNS
{
    SWITCH_C = 0,
    SWITCH_N,
    SWITCH_S
};

struct Switch
{
    uint8_t fn1;
    uint8_t fn2;
    uint8_t trigger;
    uint8_t pause;
    uint8_t cns;
    float   wheel;
};

struct OutputData
{
    topic::remote_to::Channel ch;
    Switch                    sw;
    Mouse                     mouse;
    Keyboard                  keyboard;
};

/**
 * @brief 后处理入口（__weak），用户区按需覆盖
 */
void FillOutputData(const OutputData& in, topic::remote_to::Message& out);

} // namespace vt13
