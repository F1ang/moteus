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
#include "serial_api_hal.h"
#include "PeripheralPins.h"

namespace moteus
{

/// When constructed, this will configure the given serial port,
/// including marking the relevant pins as alternate function.
///
/// NOTE: Unlike the Mbed RawSerial class, this will use 8X
/// oversampling when necessary to achieve higher baud rates.
class Stm32Serial
{
public:
    struct Options {
        PinName tx = NC; // 串行发送引脚
        PinName rx = NC; // 串行接收引脚

        int baud_rate = 115200; // 串行链路的波特率
    };

    // 初始化 Stm32Serial 实例
    Stm32Serial(const Options &);

    // 返回底层 UART 外设标识
    UARTName uart_name() const
    {
        return static_cast<UARTName>(reinterpret_cast<uint32_t>(uart_));
    }

    // 获取底层 UART 接口
    USART_TypeDef *uart()
    {
        return uart_;
    }

    // 返回 HAL 使用的串口句柄
    UART_HandleTypeDef *huart()
    {
        return &huart_;
    }

private:
    USART_TypeDef *uart_ = nullptr; // 用于收发串行数据的 UART 接口
    UART_HandleTypeDef huart_{}; // HAL 使用的 UART 句柄
};

} // namespace moteus
