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

#include <cstdint>

#include "PinNames.h"

#include "mjlib/base/visitor.h"

#include "mjlib/micro/persistent_config.h"
#include "mjlib/micro/pool_ptr.h"
#include "mjlib/micro/telemetry_manager.h"

#include "fw/aux_adc.h"
#include "fw/aux_port.h"
#include "fw/bldc_servo_structs.h"
#include "fw/error.h"
#include "fw/millisecond_timer.h"
#include "fw/moteus_hw.h"
#include "fw/motor_driver.h"
#include "fw/motor_position.h"
#include "fw/pid.h"
#include "fw/simple_pi.h"

namespace moteus
{

/// Implements a closed loop servo around a brushless DC motor.
class BldcServo
{
public:
    struct Options { // 引脚配置
        // These three pins must be on the same timer, and one that
        // supports center aligned PWM.
        PinName pwm1 = NC; // 第一路 PWM 输出的设置
        PinName pwm2 = NC; // 第二路 PWM 输出的设置
        PinName pwm3 = NC; // 第三路 PWM 输出的设置

        // 电流 1
        PinName current1 = NC; // Must be sampled from ADC1
        // 电流 2
        PinName current2 = NC; // Must be sampled from ADC3
        // 电流 3
        PinName current3 = NC; // Must be sampled from ADC2

        // 电压采样
        PinName vsense = NC; // Must be sampled from ADC4/5
        // 功率级热敏电阻的采样输入
        PinName tsense = NC; // Must be sampled from ADC5
        // 电机热敏电阻的采样输入
        PinName msense = NC; // Must be sampled from ADC5/4

        PinName debug_dac = NC; // DAC 输出模拟调试信号
        PinName debug_out = NC; // 数字调试输出
        PinName debug_out2 = NC; // 调试输出 2

        // If set, a constant telemetry stream will be emitted at the
        // control rate.
        PinName debug_uart_out = NC; // 调试 UART 输出

        // DMA channel used to trigger LPTIM1 for ADC synchronization.
        // This must be set to an available DMA channel.
        DMA_Channel_TypeDef *lptim_trigger_dma = nullptr; // lptim 触发 DMA
    };

    // 内存池、持久化配置管理、遥测管理器、毫秒计时器、驱动器、辅助 ADC、辅助端口、位置传感器和选项配置
    BldcServo(mjlib::micro::Pool *, mjlib::micro::PersistentConfig *, mjlib::micro::TelemetryManager *, MillisecondTimer *, MotorDriver *, AuxADC *,
              AuxPort *, AuxPort *, MotorPosition *, const Options &);

    // 结束 BldcServo 实例的生命周期
    ~BldcServo();

    // 执行每毫秒调度一次的维护工作
    void PollMillisecond();

    // 类型别名 using
    using Mode = BldcServoMode;
    using Status = BldcServoStatus;
    using CommandData = BldcServoCommandData;
    using Motor = BldcServoMotor;
    using Config = BldcServoConfig;
    using PositionConfig = BldcServoPositionConfig; // 位置传感器配置
    using Control = BldcServoControl_Control;

    void Start(); // 启动电机伺服控制器
    void Command(const CommandData &); // 电机控制命令

    // 状态读取
    const Status &status() const;
    // 本模块使用的配置
    const Config &config() const;
    // 返回控制
    const Control &control() const;
    // 返回辅助端口 1
    const AuxPort::Status &aux1() const;
    // 返回辅助端口 2
    const AuxPort::Status &aux2() const;
    // 返回电机位置
    const MotorPosition::Status &motor_position() const;
    MotorPosition::Config *motor_position_config(); // 位置配置读取
    // 返回电机位置配置
    const MotorPosition::Config *motor_position_config() const;

    // position：位置
    void SetOutputPositionNearest(float position); // 设置最近的输出位置
    // position：位置
    void SetOutputPosition(float position); // 设置输出轴位置
    void RequireReindex(); // 位置索引或位置基准校准
    void RecapturePositionVelocity(); // 重新捕获当前的位置和速度状态
    // fault_code：故障代码
    void Fault(moteus::errc fault_code); // 电机故障状态

private:
    class Impl; // 前向声明(实际电机控制逻辑->内部实现)
    mjlib::micro::PoolPtr<Impl> impl_; // 前向声明Impl的持有对象=>BldcServo::BldcServo=>对外
};

} // namespace moteus
