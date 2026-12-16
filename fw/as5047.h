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

#include "hal/spi_api.h"

#include "fw/ccm.h"
#include "fw/moteus_hw.h"
#include "fw/stm32_spi.h"

namespace moteus
{

class AS5047
{ /* AS5047 14bit编码器 */
public:
    using Options = Stm32Spi::Options;

    // 初始化 AS5047 实例
    // options：初始化或执行本操作时采用的选项
    AS5047(const Options &options)
        : spi_(options)
    {
    }

    // 采集并返回当前编码器读数
    uint16_t Sample() MOTEUS_CCM_ATTRIBUTE
    {
        return (spi_.write(0xffff) & 0x3fff) << 2;
    }

    // 启动下一次采样
    void StartSample() MOTEUS_CCM_ATTRIBUTE
    {
        return spi_.start_write(0xffff);
    }

    // 完成采样并取回本次读数
    uint16_t FinishSample() MOTEUS_CCM_ATTRIBUTE
    {
        return (spi_.finish_write() & 0x3fff);
    }

private:
    Stm32Spi spi_; // SPI 接口或其配置
};

} // namespace moteus
