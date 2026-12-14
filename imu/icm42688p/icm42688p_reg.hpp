/**
 * @file icm42688p_reg.hpp
 * @author qingyu
 * @brief ICM42688P 寄存器定义
 * @version 0.1
 * @date 2026-12-14
 */

#pragma once

#include <cstdint>

namespace icm42688p::reg {

// 通用寄存器区
constexpr uint8_t kReadFlag             = 0x80;
constexpr uint8_t kSegSel               = 0x7F;
constexpr uint8_t kSegSelGeneral        = 0x00;
constexpr uint8_t kSegSelSpecial1       = 0x83;
constexpr uint8_t kSegSelSpecial2       = 0x8C;
constexpr uint8_t kSegSelSpecial3       = 0x90;

constexpr uint8_t kWhoAmI               = 0x01;
constexpr uint8_t kWhoAmIValue          = 0x6A;

constexpr uint8_t kOisConf              = 0x04;
constexpr uint8_t kComCfg               = 0x05;
constexpr uint8_t kComCfgDefault        = 0x50;
constexpr uint8_t kIntCfg1              = 0x06;
constexpr uint8_t kIntCfg2              = 0x07;
constexpr uint8_t kHpfLpfCfg            = 0x08;
constexpr uint8_t kHpfLpfCfgDefault     = 0x80;
constexpr uint8_t kDataStat             = 0x0B;

constexpr uint8_t kAccXH                = 0x0C;
constexpr uint8_t kAccXL                = 0x0D;
constexpr uint8_t kAccYH                = 0x0E;
constexpr uint8_t kAccYL                = 0x0F;
constexpr uint8_t kAccZH                = 0x10;
constexpr uint8_t kAccZL                = 0x11;
constexpr uint8_t kGyrXH                = 0x12;
constexpr uint8_t kGyrXL                = 0x13;
constexpr uint8_t kGyrYH                = 0x14;
constexpr uint8_t kGyrYL                = 0x15;
constexpr uint8_t kGyrZH                = 0x16;
constexpr uint8_t kGyrZL                = 0x17;
constexpr uint8_t kTimeH                = 0x18;
constexpr uint8_t kTimeM                = 0x19;
constexpr uint8_t kTimeL                = 0x1A;

constexpr uint8_t kFifoCfg0             = 0x1C;
constexpr uint8_t kFifoCfg1             = 0x1D;
constexpr uint8_t kFifoCfg1Default      = 0x07;
constexpr uint8_t kFifoCfg2             = 0x1E;
constexpr uint8_t kFifoCfg2Default      = 0xFF;
constexpr uint8_t kFifoStat0            = 0x1F;
constexpr uint8_t kFifoStat0Default     = 0x40;
constexpr uint8_t kFifoStat1            = 0x20;
constexpr uint8_t kFifoData             = 0x21;
constexpr uint8_t kTempH                = 0x22;
constexpr uint8_t kTempL                = 0x23;

constexpr uint8_t kStepCfg              = 0x3A;
constexpr uint8_t kStepCfgDefault       = 0x08;

constexpr uint8_t kAccConf              = 0x40;
constexpr uint8_t kAccConfBwpMask       = 0xA0;         // 默认 ACC_BWP=101
constexpr uint8_t kAccRange             = 0x41;
constexpr uint8_t kGyrConf              = 0x42;
constexpr uint8_t kGyrConfBwpMask       = 0xA0;         // 默认 GYR_BWP=10
constexpr uint8_t kGyrConfNoiseOptMask  = 0xC0;         // GYR_NOISE_PERF=1, GYR_FILTER_PERF=1
constexpr uint8_t kGyrRange             = 0x43;
constexpr uint8_t kFifoDowns            = 0x45;
constexpr uint8_t kFifoDownsDefault     = 0x88;
constexpr uint8_t kSoftRstReg           = 0x4A;
constexpr uint8_t kPwrCtrl              = 0x7D;
constexpr uint8_t kPwrOff               = 0x00;         // accel + gyro + temp 全部下电
constexpr uint8_t kPwrOnAll             = 0x0F;         // accel + gyro + temp 全部上电

} // namespace icm42688p::reg
