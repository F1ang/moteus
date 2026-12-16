// Copyright 2023 mjbots Robotic Systems, LLC.  info@mjbots.com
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

#include "mbed.h"

#include "fw/millisecond_timer.h"

namespace moteus
{
class Stm32BitbangSpi
{
public:
    struct Options { // 软件模拟 SPI
        PinName mosi = NC; // SPI 主发从收引脚
        PinName miso = NC; // SPI 主收从发引脚
        PinName sck = NC; // SPI 时钟引脚
        PinName cs = NC; // SPI 片选引脚
        int frequency = 10000000; // 频率
        int width = 16; // 宽度
        int mode = 1; // 模式
    };

    // 初始化 Stm32BitbangSpi 实例
    // timer：提供时基的定时器
    // options：初始化或执行本操作时采用的选项
    Stm32BitbangSpi(MillisecondTimer *timer, const Options &options)
        : timer_(timer)
        , cs_(options.cs, 1)
        , mosi_(options.mosi, 0)
        , miso_(options.miso)
        , sck_(options.sck, 0)
        , options_(options)
    {
        if (options.mode != 1) {
            mbed_die();
        }

        us_delay_ = std::max(1, 500000 / options.frequency);
    }

    // 逐位输出 SPI 数据并同步采样 MISO，返回接收到的数据字
    // value：按配置位宽、从最高有效位起发送的数据字
    uint16_t write(uint16_t value)
    {
        cs_.write(0);
        timer_->wait_us(us_delay_);

        uint16_t result = 0; // 按接收顺序移入的各位组成的数据字

        // 尚待传输的位数，当前位的编号为 i 减一
        for (int i = options_.width; i > 0; i--) {
            mosi_.write((value & (1 << (i - 1))) ? 1 : 0);
            sck_.write(1);
            timer_->wait_us(us_delay_);

            sck_.write(0);
            result <<= 1;
            result |= miso_.read() ? 1 : 0;
            timer_->wait_us(us_delay_);
        }

        mosi_.write(0);
        cs_.write(1);

        timer_->wait_us(us_delay_);

        return result;
    }

    MillisecondTimer *const timer_; // 提供计时服务的定时器

    DigitalOut cs_; // 片选
    DigitalOut mosi_; // SPI 主发从收的数据引脚
    DigitalIn miso_; // SPI 主收从发的数据引脚
    DigitalOut sck_; // SPI 时钟引脚

    const Options options_; // 保留供后续操作使用的选项

    uint32_t us_delay_ = 1; // 每次切换时钟后保持电平的时长，单位为微秒
};
} // namespace moteus
