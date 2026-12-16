// Copyright 2026 mjbots Robotic Systems, LLC.  info@mjbots.com
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <algorithm>
#include <cstdint>

#include "mbed.h"

#include "fw/millisecond_timer.h"

namespace moteus
{

/* ------------------ 软件模拟 I²C，控制 FXL6408 这颗 8 位 GPIO 扩展芯片 ------------------ */

// Synchronous bit-banged I2C driver for the ONsemi FXL6408 8-bit I/O
// expander.  All transactions block the caller; this is only intended
// to be invoked from main-loop context (e.g. AuxPort::HandleConfigUpdate),
// not from any ISR.
//
// Usage: callers stage their desired direction/state changes with
// SetAsOutput()/SetAsInput(), then call Apply() once to flush all
// pending changes to the device in a single I2C burst.
class Fxl6408
{
public:
    struct Options { // 硬件参数
        PinName sda = NC; // SDA 引脚
        PinName scl = NC; // SCL 引脚
        // 7-bit I2C address.  FXL6408 ADDR tied low -> 0x43, tied high -> 0x44.
        uint8_t i2c_address = 0x43; // i2c 地址
        int frequency_hz = 100000; // 频率，单位为赫兹
    };

    // 初始化 Fxl6408 实例
    // timer：提供时基的定时器
    // options：初始化或执行本操作时采用的选项
    Fxl6408(MillisecondTimer *timer, const Options &options)
        : timer_(timer)
        , options_(options)
    {
        InitPin(options.sda, &sda_);
        InitPin(options.scl, &scl_);

        // Release both lines (open-drain high) so the bus idles correctly
        // even before any transaction is issued.
        SdaRelease();
        SclRelease();

        // Ceiling division so we never run faster than frequency_hz.
        us_delay_ = std::max<uint32_t>(1u, (500000u + options.frequency_hz - 1) / options.frequency_hz);
    }

    // Stage bit `bit` (0..7) as a driven output with the given value.
    // No I2C activity occurs until Apply() is called.
    // 记录目标引脚的输出模式及电平
    // bit：位
    // value：待设置或检查的逻辑值
    void SetAsOutput(int bit, bool value)
    {
        const uint8_t mask = static_cast<uint8_t>(1u << bit); // 掩码
        staged_dir_ |= mask;
        if (value) {
            staged_state_ |= mask;
        } else {
            staged_state_ &= ~mask;
        }
    }

    // Stage bit `bit` (0..7) as a high-impedance input.  No I2C
    // activity occurs until Apply() is called.
    // 将目标引脚标记为输入
    // bit：位
    void SetAsInput(int bit)
    {
        const uint8_t mask = static_cast<uint8_t>(1u << bit); // 掩码
        staged_dir_ &= ~mask;
        staged_state_ &= ~mask;
    }

    // Flush any pending direction or state changes to the device.  On
    // the first call, also performs one-time initialization (sets all
    // outputs to "driven" rather than high-Z).  No-op if nothing has
    // changed since the last Apply().
    // 将暂存的方向和输出状态同步到端口扩展器
    void Apply()
    {
        // FXL6408 register map:
        //   0x03  I/O Direction      (1 = output, 0 = input)
        //   0x05  Output State
        //   0x07  Output High-Z      (1 = high-Z, 0 = driven)
        if (!initialized_) {
            WriteReg(0x07, 0x00);
            WriteReg(0x03, staged_dir_);
            WriteReg(0x05, staged_state_);
            device_dir_ = staged_dir_;
            device_state_ = staged_state_;
            initialized_ = true;
            return;
        }
        if (staged_dir_ != device_dir_) {
            WriteReg(0x03, staged_dir_);
            device_dir_ = staged_dir_;
        }
        if (staged_state_ != device_state_) {
            WriteReg(0x05, staged_state_);
            device_state_ = staged_state_;
        }
    }

private:
    struct Pin {
        volatile uint32_t *bsrr = nullptr; // GPIO 置位和复位寄存器
        volatile uint32_t *brr = nullptr; // GPIO 输出复位寄存器
        volatile uint32_t *idr = nullptr; // GPIO 输入数据寄存器
        uint32_t mask = 0; // 掩码
    };

    // 配置引脚的模式和外设映射
    // pin：当前配置或访问的硬件引脚
    // out：输出
    static void InitPin(PinName pin, Pin *out)
    {
        const uint32_t port_index1 = STM_PORT(pin); // 端口索引 1
        // GPIO 接口或其配置
        GPIO_TypeDef *gpio = reinterpret_cast<GPIO_TypeDef *>([&]() {
            switch (port_index1) {
            case PortA:
                return GPIOA_BASE;
            case PortB:
                return GPIOB_BASE;
            case PortC:
                return GPIOC_BASE;
            case PortD:
                return GPIOD_BASE;
            case PortE:
                return GPIOE_BASE;
            case PortF:
                return GPIOF_BASE;
            }
            MJ_ASSERT(false);
            return GPIOA_BASE;
        }());
        const uint32_t pin_offset = (static_cast<uint32_t>(pin) & 0xf); // 引脚偏移量

        // We program the GPIO registers directly below.

        out->bsrr = &gpio->BSRR;
        out->brr = &gpio->BRR;
        out->idr = &gpio->IDR;
        out->mask = 1u << pin_offset;

        // Drive the pin high before switching to output mode so we don't
        // glitch the bus low.
        gpio->BSRR = out->mask;

        // Open-drain output: OTYPER=1 (open drain), MODER=01 (output),
        // PUPDR=01 (internal pull-up).  The moteus-r5 has no external
        // pull-ups on the expander I2C bus, so the STM32's internal
        // pull-ups supply the bus bias.
        gpio->OTYPER |= out->mask;
        const uint32_t pupdr_mask = 0x3u << (pin_offset * 2); // pupdr 掩码
        gpio->PUPDR = (gpio->PUPDR & ~pupdr_mask) | (0x1u << (pin_offset * 2));
        const uint32_t mode_mask = 0x3u << (pin_offset * 2); // 模式掩码
        gpio->MODER = (gpio->MODER & ~mode_mask) | (0x1u << (pin_offset * 2));
    }

    // 释放 I2C 数据线，让上拉电阻恢复高电平
    void SdaRelease()
    {
        *sda_.bsrr = sda_.mask;
    }
    // 将 I2C 数据线拉低
    void SdaDrive()
    {
        *sda_.brr = sda_.mask;
    }
    // 释放 I2C 时钟线
    void SclRelease()
    {
        *scl_.bsrr = scl_.mask;
    }
    // 将 I2C 时钟线拉低
    void SclDrive()
    {
        *scl_.brr = scl_.mask;
    }
    // 读取 I2C 数据线上的电平
    bool SdaRead()
    {
        return (*sda_.idr & sda_.mask) != 0;
    }

    // 等待软件 I2C 的半个位周期
    void HalfBit()
    {
        timer_->wait_us(us_delay_);
    }

    void Start()
    { // 生成 I²C 起始信号
        SdaRelease();
        SclRelease();
        HalfBit();
        SdaDrive();
        HalfBit();
        SclDrive();
        HalfBit();
    }

    // 停止 Fxl6408 的运行
    void Stop()
    {
        SdaDrive();
        HalfBit();
        SclRelease();
        HalfBit();
        SdaRelease();
        HalfBit();
    }

    // 写入字节
    // value：待设置或检查的逻辑值
    bool WriteByte(uint8_t value)
    {
        // 当前遍历位置的索引
        for (int i = 7; i >= 0; i--) {
            if ((value >> i) & 1) {
                SdaRelease();
            } else {
                SdaDrive();
            }
            HalfBit();
            SclRelease();
            HalfBit();
            SclDrive();
            HalfBit();
        }
        // 9th clock: release SDA, sample for ACK.
        SdaRelease();
        HalfBit();
        SclRelease();
        HalfBit();
        const bool ack = !SdaRead(); // 应答
        SclDrive();
        HalfBit();
        return ack;
    }

    // 写入寄存器
    // reg：访问的寄存器地址或编号
    // value：处理中的数值
    void WriteReg(uint8_t reg, uint8_t value)
    {
        Start();
        // 从设备是否应答地址字节
        const bool a1 = WriteByte(static_cast<uint8_t>(options_.i2c_address << 1));
        const bool a2 = WriteByte(reg); // 从设备是否应答寄存器地址字节
        const bool a3 = WriteByte(value); // 从设备是否应答写入的数据字节
        Stop();
        // The expander is on-board; a missing ACK is a hardware fault.
        MJ_ASSERT(a1 && a2 && a3);
    }

    MillisecondTimer *const timer_; // 提供计时服务的定时器
    const Options options_; // 保留供后续操作使用的选项
    uint32_t us_delay_ = 1; // 微秒延时

    Pin sda_; // I2C 数据线
    Pin scl_; // I2C 时钟线

    // Caller-visible staged state (modified by SetAs*).
    uint8_t staged_dir_ = 0; // 下次同步时要写入的引脚方向位图
    uint8_t staged_state_ = 0; // 下次同步时要写入的输出电平位图

    // Last values written to the device.
    uint8_t device_dir_ = 0; // 设备方向
    uint8_t device_state_ = 0; // 设备状态
    bool initialized_ = false; // 已初始化
};

} // namespace moteus
