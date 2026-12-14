/**
 * @file sbus.hpp
 * @author qingyu
 * @brief SBUS 协议输出数据结构与后处理接口
 * @version 0.1
 * @date 2026-11-01
 */

#pragma once

#include "remote_to.hpp"

namespace sbus {

enum class ThreePos
{
    Up   = 1,
    Mid  = 3,
    Down = 2,
};

enum class TwoPos
{
    Up   = 1,
    Down = 2,
};

struct Switch
{
    TwoPos   sa;
    ThreePos sb;
    ThreePos sc;
};

struct OutputData
{
    topic::remote_to::Channel ch;
    Switch sw;
};

/**
 * @brief 后处理入口（__weak），用户区按需覆盖
 */
void FillOutputData(const OutputData& in, topic::remote_to::Message& out);

} // namespace sbus
