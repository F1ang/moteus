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

namespace moteus
{

// pull：上下拉
inline PinMode MbedMapPull(aux::Pin::Pull pull)
{ // 引脚模式
    switch (pull) {
    case aux::Pin::kNone: {
        return PullNone;
    }
    case aux::Pin::kPullUp: {
        return PullUp;
    }
    case aux::Pin::kPullDown: {
        return PullDown;
    }
    case aux::Pin::kOpenDrain: {
        return OpenDrain;
    }
    }
    return PullNone;
}

// Like MbedMapPull, but maps to the open-drain PinMode variants.  Use
// this for pins that must remain open-drain (e.g. I2C SDA/SCL): mbed's
// pin_mode() forces a push-pull output type for the plain
// PullUp/PullDown/PullNone modes on an alternate-function pin, which
// would break an open-drain bus.
// pull：上下拉
inline PinMode MbedMapPullOpenDrain(aux::Pin::Pull pull)
{ // 开漏
    switch (pull) {
    case aux::Pin::kNone: {
        return OpenDrainNoPull;
    }
    case aux::Pin::kPullUp: {
        return OpenDrainPullUp;
    }
    case aux::Pin::kPullDown: {
        return OpenDrainPullDown;
    }
    case aux::Pin::kOpenDrain: {
        return OpenDrainNoPull;
    }
    }
    return OpenDrainNoPull;
}

/// Figure out which mbed alt pin is associated with the given STM32
/// timer.
// GPIO 匹配的 PWM 复用功能
// pin：当前配置或访问的硬件引脚
// timer：提供时基的定时器
inline PinName FindTimerAlt(PinName pin, TIM_TypeDef *timer)
{
    const auto int_timer = reinterpret_cast<uint32_t>(timer); // mbed 定时器标识的整数表示

    // 复用功能
    for (uint32_t alt : {0, 0x100, 0x200, 0x300, 0x400}) {
        const PinName mbed_pin = static_cast<PinName>(pin | alt); // mbed 引脚
        if (pinmap_find_peripheral(mbed_pin, PinMap_PWM) == int_timer) {
            return mbed_pin;
        }
    }
    return NC;
}

} // namespace moteus
