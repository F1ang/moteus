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

#include "mjlib/base/inplace_function.h"

#include "fw/fet_thermal_model.h"

namespace moteus
{

class MotorDriver
{
public:
    enum EnableResult { // 驱动器使能状态
        kDisabled,
        kEnabled,
        kEnabling1, // 正在执行使能阶段 1
        kEnabling2,
        kEnabling3,
        kCalibrateFailed, // 校准失败
    };

    /// Start the process of turning on or off the driver.
    // 启动功率驱动器的使能或禁用序列
    virtual EnableResult StartEnable(bool) = 0;

    /// Enable power to the output stage.
    virtual void PowerOn() = 0; // 功率级控制
    // 关闭输出功率级
    virtual void PowerOff() = 0;

    /// Return true if the driver is currently reporting a fault.
    virtual bool fault() = 0; // 故障检测

    /// Return the maximum resistor sense voltage for the current
    /// config.
    virtual float max_sense_V() = 0; // 最大采样电阻电压

    /// Return the current configured sense amplifier gain.
    virtual float i_gain() = 0; // 电流采样放大器增益

    /// Return the minimum time required for the current sense
    /// amplifiers to settle.
    virtual float csa_settling_time() = 0; // 电流放大器稳定时间

    /// Return the physical gate drive currents currently configured.
    virtual GateDriveCurrents gate_drive() = 0; // 获取 MOSFET 栅极驱动电流

    /// Register a callback to be invoked any time the configuration of
    /// this module is changed.  Only one callback can be active.
    virtual void SetConfigUpdateCallback( // 注册配置更新回调
        mjlib::base::inplace_function<void()>) = 0;
};

} // namespace moteus
