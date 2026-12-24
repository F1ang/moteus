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

#include "bldc_servo.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>

#include "mbed.h"

#include "PeripheralPins.h"

#include "mjlib/base/assert.h"
#include "mjlib/base/windowed_average.h"

#include "fw/bldc_servo_control.h"
#include "fw/bldc_servo_position.h"
#include "fw/foc.h"
#include "fw/moteus_hw.h"
#include "fw/stm32_dma.h"
#include "fw/stm32g4_adc.h"
#include "fw/thermistor.h"
#include "fw/torque_model.h"

#ifdef wait_us
#undef wait_us
#endif

/* ------------- 电机控制的底层硬件初始化、PWM 配置、ADC 同步采样、------------ */
/* ------------- 中断调度、编码器读取以及电机驱动输出 -------------- */

namespace micro = mjlib::micro;

namespace moteus
{

namespace
{

// 硬件资源映射(根据硬件型号和当前采样时间，生成 PWM 控制频率配置)
// pwm_rate_hz_in：请求的 PWM 开关频率，单位为赫兹
// current_sample_time：电流采样时间
RateConfig MakeRateConfig(int pwm_rate_hz_in, float current_sample_time)
{
    // 电路板最小 PWM 速率，单位为赫兹
    const int board_min_pwm_rate_hz = (g_measured_hw_family == 0 && g_measured_hw_rev == 2) ? 60000 : 15000;
    return RateConfig(pwm_rate_hz_in, board_min_pwm_rate_hz, current_sample_time);
}

constexpr int kCalibrateCount = 256; // 校准计数

constexpr int kMaxVelocityFilter = 256; // 最大速度滤波

// timer：提供时基的定时器
IRQn_Type FindUpdateIrq(TIM_TypeDef *timer)
{ // 根据传入的定时器，返回对应的中断号
#if defined(TARGET_STM32G4)
    if (timer == TIM1) {
        return TIM1_UP_TIM16_IRQn;
    } else if (timer == TIM2) {
        return TIM2_IRQn;
    } else if (timer == TIM3) {
        return TIM3_IRQn;
    } else if (timer == TIM4) {
        return TIM4_IRQn;
    } else if (timer == TIM5) {
        return TIM5_IRQn;
    }
    MJ_ASSERT(false);
    return TIM2_IRQn;
#else
#error "Unknown target"
#endif
}

// 获取捕获比较寄存器
volatile uint32_t *FindCcr(TIM_TypeDef *timer, PinName pin)
{
    const auto function = pinmap_function(pin, PinMap_PWM);
    const auto inverted = STM_PIN_INVERTED(function); // 反相
    MJ_ASSERT(!inverted);
    const auto channel = STM_PIN_CHANNEL(function); // 通道

    switch (channel) {
    case 1: {
        return &timer->CCR1;
    }
    case 2: {
        return &timer->CCR2;
    }
    case 3: {
        return &timer->CCR3;
    }
    case 4: {
        return &timer->CCR4;
    }
    }
    MJ_ASSERT(false);
    return nullptr;
}

// ADC 引脚找到对应的 ADC 通道编号，用于配置 ADC 的序列寄存器 SQR1
// pin：当前配置或访问的硬件引脚
uint32_t FindSqr(PinName pin)
{
    const auto function = pinmap_function(pin, PinMap_ADC); // 功能
    const auto channel = STM_PIN_CHANNEL(function); // 通道
    return channel;
}

/// Read a digital input, but without configuring it in any way.
class PhaseMonitors
{
public:
    PhaseMonitors(PinName pin1, PinName pin2, PinName pin3)
    { // 读取三个电机相线对应 GPIO 引脚的输入状态
        const uint32_t port_index1 = STM_PORT(pin1);
        const uint32_t port_index2 = STM_PORT(pin3);
        const uint32_t port_index3 = STM_PORT(pin3);
        MJ_ASSERT(port_index1 == port_index2);
        MJ_ASSERT(port_index2 == port_index3);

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
        reg_in_ = &gpio->IDR;
        mask_ = static_cast<uint32_t>(1 << (static_cast<uint32_t>(pin1) & 0xf)) | static_cast<uint32_t>(1 << (static_cast<uint32_t>(pin2) & 0xf)) |
                static_cast<uint32_t>(1 << (static_cast<uint32_t>(pin3) & 0xf));
    }

    // 从当前接口读取数据
    bool read()
    {
        return (*reg_in_ & mask_) != 0;
    }

private:
    volatile uint32_t *reg_in_ = nullptr; // 寄存器输入
    uint32_t mask_ = 0; // 掩码
};

} // namespace

// 电机控制层与硬件实现
// 持久化配置管理、遥测数据管理、毫秒定时器、电机驱动器、辅助 ADC、辅助接口1、辅助接口1
// 电机位置传感器、硬件引脚及其他配置
// 定义 Impl 对象
class BldcServo::Impl : public BldcServoControl<BldcServo::Impl>
{
public:
    // persistent_config：负责注册和保存持久化参数
    // telemetry_manager：注册可供上位机读取的遥测数据
    // millisecond_timer：毫秒定时器
    // motor_driver：电机驱动器
    // aux_adc：辅助端口 ADC
    // aux1_port：辅助端口 1 端口
    // aux2_port：辅助端口 2 端口
    // motor_position：电机位置
    // options：初始化或执行本操作时采用的选项
    // Impl的构造函数
    Impl(micro::PersistentConfig *persistent_config, micro::TelemetryManager *telemetry_manager, MillisecondTimer *millisecond_timer,
         MotorDriver *motor_driver, AuxADC *aux_adc, AuxPort *aux1_port, AuxPort *aux2_port, MotorPosition *motor_position, const Options &options)
        : options_(options)
        , ms_timer_(millisecond_timer)
        , motor_driver_(motor_driver)
        , aux_adc_(aux_adc)
        , aux1_port_(aux1_port)
        , aux2_port_(aux2_port)
        , motor_position_(motor_position)
        , pwm1_(options.pwm1)
        , pwm2_(options.pwm2)
        , pwm3_(options.pwm3)
        , phase_monitors_(options.pwm1, options.pwm2, options.pwm3)
        , current1_(options.current1)
        , current2_(options.current2)
        , current3_(options.current3)
        , vsense_(options.vsense)
        , vsense_sqr_(FindSqr(options.vsense))
        , tsense_(options.tsense)
        , tsense_sqr_(FindSqr(options.tsense))
        , msense_(options.msense)
        , msense_sqr_(FindSqr(options.msense))
        , debug_dac_(options.debug_dac)
        ,
#ifdef MOTEUS_DEBUG_OUT
        debug_out_(options.debug_out)
        ,
#endif
        vsense_adc_scale_(g_hw_pins.vsense_adc_scale)
    {

        // 注册配置和遥测
        persistent_config->Register("servo", &config_, std::bind(&Impl::UpdateConfig, this));
        persistent_config->Register("servopos", &position_config_, std::bind(&Impl::UpdateConfig, this));
        telemetry_manager->Register("servo_stats", &status_);
        telemetry_manager->Register("servo_cmd", &telemetry_data_);
        telemetry_manager->Register("servo_control", &control_);
        telemetry_manager->Register("fet_model", &fet_model_status_);
        // The constants are fixed per board, so the model uses them where
        // they are rather than a copy in the pool.
        telemetry_manager->Register("fet_model_params", &g_hw_pins.fet_thermal);

        // The motor driver's csa_settling_time() depends on its
        // csa_gain config, which is registered separately as
        // "drv8323_conf".  Have the driver re-trigger UpdateConfig
        // whenever its config changes so rate_config_'s min_pwm /
        // max_pwm track csa_gain live.
        motor_driver_->SetConfigUpdateCallback(std::bind(&Impl::UpdateConfig, this));

        UpdateConfig();

        MJ_ASSERT(!g_impl_);
        g_impl_ = this;
    }

    // 底层硬件启动
    void Start()
    {
        ConfigureADC();
        ConfigureLPTIM1();
        ConfigureDmaLptimTrigger();
        ConfigurePwmIrq();

        if (options_.debug_uart_out != NC) {
            // UART 接口或其配置
            const auto uart = pinmap_peripheral(options_.debug_uart_out, PinMap_UART_TX);
            debug_uart_ = onboard_debug_uart_ = reinterpret_cast<USART_TypeDef *>(uart);
        }
    }

    // 结束 Impl 实例的生命周期
    ~Impl()
    {
        g_impl_ = nullptr;
    }

    // 上层电机控制指令
    void Command(const CommandData &data)
    {
        if (data.mode == kFault || data.mode == kEnabling || data.mode == kCalibrating || data.mode == kCalibrationComplete) {
            // These are not valid states to command.  Ignore the command
            // entirely.
            return;
        }

        // Actually setting values will happen in the interrupt routine,
        // so we need to update this atomically.
        // 双缓冲机制
        CommandData *next = next_data_;
        *next = data; // 复制控制命令

        // Apply defaults, transform positions, and validate the command.
        errc err = PrepareCommand(next); // 状态码

        telemetry_data_ = *next; // 更新遥测数据

        if (err != errc::kSuccess) {
            volatile auto *mode_volatile = &status_.mode;
            volatile auto *fault_volatile = &status_.fault;
            *fault_volatile = err;
            *mode_volatile = kFault;
        }

        std::swap(current_data_, next_data_); // 交换 current_data_ 和 next_data_
    }

    // 供调用方读取或更新的运行状态
    const Status &status() const
    {
        return status_;
    }
    // 本模块使用的配置
    const Config &config() const
    {
        return config_;
    }
    // 返回控制
    const Control &control() const
    {
        return control_;
    }
    // 返回辅助端口 1
    const AuxPort::Status &aux1() const
    {
        return *aux1_port_->status();
    }
    // 返回辅助端口 2
    const AuxPort::Status &aux2() const
    {
        return *aux2_port_->status();
    }
    // 返回电机位置
    const MotorPosition::Status &motor_position() const
    {
        return motor_position_->status();
    }
    // 电机位置配置
    MotorPosition::Config *motor_position_config()
    {
        return motor_position_->config();
    }

    // 返回电机位置配置
    const MotorPosition::Config *motor_position_config() const
    {
        return motor_position_->config();
    }

    // 检查转矩常数已配置
    bool is_torque_constant_configured() const
    {
        return motor_.Kv != 0.0f;
    }

    // 使用电机的转矩模型将电流换算为转矩
    // current：电流
    float current_to_torque(float current) const MOTEUS_CCM_ATTRIBUTE
    {
        // 模型
        TorqueModel model(torque_constant_, motor_.rotation_current_cutoff_A, motor_.rotation_current_scale, motor_.rotation_torque_scale);
        return model.current_to_torque(current);
    }

    // 按当前配置重新设置本模块
    void UpdateConfig()
    {
        // The actual sample time is the max of two unrelated
        // contributions: the ISR/ADC chain floor (kIsrSampleTime) and
        // the gate driver's CSA settling time at the configured gain.
        // 计算控制频率和采样时间
        rate_config_ = MakeRateConfig(config_.pwm_rate_hz, std::max(kIsrSampleTime, motor_driver_->csa_settling_time()));
        // Update the saved config to match our limits.
        config_.pwm_rate_hz = rate_config_.pwm_rate_hz;

        // 弱磁制动最低电压
        flux_brake_min_voltage_ = config_.max_voltage - config_.flux_brake_margin_voltage;

        // FET 温度降额阈值
        derate_temperature_ = config_.fault_temperature - config_.temperature_margin;

        // 电机温度降额阈值
        motor_derate_temperature_ = config_.motor_fault_temperature - config_.motor_temperature_margin;

        // 初始化滤波器
        velocity_filter_ = ExponentialFilter(rate_config_.pwm_rate_hz, 100.0f);
        temperature_filter_ = ExponentialFilter(rate_config_.pwm_rate_hz, 100.0f);
        InitControlFilters(rate_config_.pwm_rate_hz);

        // Ensure that our maximum current stays within the range that can
        // be sensed.
        // 限制最大可测电流
        constexpr float kSensableCurrentMargin = 0.95f; // 留出5%的采样余量
        // 可测电流上限
        const float max_sensable_current_A = kSensableCurrentMargin * motor_driver_->max_sense_V() / config_.current_sense_ohm;
        config_.max_current_A = std::min(config_.max_current_A, max_sensable_current_A);

        ConfigurePwmTimer();

        // From https://things-in-motion.blogspot.com/2018/12/how-to-estimate-torque-of-bldc-pmsm.html
        // 转矩系数
        constexpr float kTorqueFactor = (3.0f / 2.0f) * (1.0f / kSqrt3) * (60.0f / k2Pi);

        // 计算力矩常数
        torque_constant_ = is_torque_constant_configured() ? kTorqueFactor / motor_.Kv : kDefaultTorqueConstant;

        // 计算 ADC 电流转换系数
        adc_scale_ = 3.3f / (4096.0f * config_.current_sense_ohm * motor_driver_->i_gain());

        pwm_derate_ = (static_cast<float>(config_.pwm_rate_hz) / 30000.0f);

        fet_thermistor_.Reset(47000.0f);
        motor_thermistor_.Reset(config_.motor_thermistor_ohm);
        motor_position_->SetRate(rate_config_.period_s);

        UpdateDerivedMotorConstants(); // 更新电机参数
        UpdateFieldWeakeningIdChar(); // 更新弱磁Id参数
    }

    // FET结温模型与降额系数、PI参数
    void PollMillisecond()
    {
        UpdateFetThermalModel(); // FET结温模型->降额系数

        volatile auto *mode_volatile = &status_.mode; // 模式异步可见
        volatile auto *fault_volatile = &status_.fault; // 故障异步可见
        Mode mode = *mode_volatile; // 模式
        if (mode == kEnabling) {
            const auto enable_result = motor_driver_->StartEnable(true); // 使能结果
            switch (enable_result) {
            case MotorDriver::kEnabled: {
                *mode_volatile = kCalibrating;
                break;
            }
            case MotorDriver::kCalibrateFailed: {
                *fault_volatile = errc::kDriverEnableFault;
                *mode_volatile = kFault;
                break;
            }
            case MotorDriver::kDisabled:
            case MotorDriver::kEnabling1:
            case MotorDriver::kEnabling2:
            case MotorDriver::kEnabling3: {
                // Not done yet.
                break;
            }
            }
        }

        // Because the aux ports can be configured after us, we just poll
        // periodically to see if we need to point our debug uart
        // somewhere different.
        // 目标调试 UART
        auto *desired_debug_uart = [&]() {
            if (aux1_port_->debug_uart()) {
                return aux1_port_->debug_uart();
            } else if (aux2_port_->debug_uart()) {
                return aux2_port_->debug_uart();
            } else {
                return onboard_debug_uart_;
            }
        }();
        if (desired_debug_uart != debug_uart_) {
            debug_uart_ = desired_debug_uart;
        }

        if (motor_position_->status().epoch != main_motor_position_epoch_) {
            main_motor_position_epoch_ = motor_position_->status().epoch;
            UpdateConfig();
        }
    }

    // 将输出位置对齐到与给定位置最近的等效圈数
    // position：位置
    void SetOutputPositionNearest(float position)
    {
        // The required function can only officially be called in an ISR
        // context.  To simplify things, we just disable IRQs to
        // deconflict.
        __disable_irq();
        motor_position_->ISR_SetOutputPositionNearest(position);
        __enable_irq();
    }

    // 以给定的位置重新标定输出坐标
    // position：位置
    void SetOutputPosition(float position)
    {
        __disable_irq();
        motor_position_->ISR_SetOutputPosition(position);
        __enable_irq();
    }

    // 请求重新捕获编码器索引
    void RequireReindex()
    {
        __disable_irq();
        motor_position_->ISR_RequireReindex();
        __enable_irq();
    }

    // 将轨迹控制的初始位置和速度对齐到当前反馈
    void RecapturePositionVelocity()
    {
        __disable_irq();

        status_.pid_position.Clear();
        status_.control_position_raw = {};
        status_.control_position = std::numeric_limits<float>::quiet_NaN();
        status_.control_velocity = {};
        status_.control_acceleration = {};

        __enable_irq();
    }

    // 返回故障状态
    // fault_code：故障代码
    void Fault(moteus::errc fault_code)
    {
        __disable_irq();

        if (status_.mode != kFault) {
            status_.mode = kFault;
            status_.fault = fault_code;
        }

        __enable_irq();
    }

private:
    friend class BldcServoControl<Impl>; // 允许父模板访问 Impl 的私有成员和方法

    // 采样时序->PendSV 执行FOC
    void ConfigurePwmIrq()
    {
        // NOTE: We don't use micro::CallbackTable here because we need the
        // absolute minimum latency possible.
        const auto irqn = FindUpdateIrq(timer_); // 该外设对应的中断号
        NVIC_SetVector(irqn, reinterpret_cast<uint32_t>(&Impl::GlobalInterrupt));
        HAL_NVIC_SetPriority(irqn, 0, 0);

        // Our handler is broken up into two parts.  One which runs on the
        // timer interrupt and is the highest priority.  It makes sure the
        // current is sampled as close to the center of the PWM waveform
        // as possible.
        //
        // Then, once that is done, we trigger the PendSV interrupt to do
        // the remainder of the processing at a lower interrupt priority
        // level.  That way things like soft-GPIO handling interrupts
        // (quadrature, step-dir), can pre-empt the rest.
        // TIM中断采样(采样优先级高)->PendSV中断(最低)实现控制算法<-编码器中断也可抢断
        NVIC_SetVector(PendSV_IRQn, reinterpret_cast<uint32_t>(&Impl::GlobalPendSv));
        // Set to the lowest priority we are using.
        HAL_NVIC_SetPriority(PendSV_IRQn, 6, 0);

        NVIC_EnableIRQ(PendSV_IRQn);
        pwm_irqn_ = irqn;
        NVIC_EnableIRQ(irqn);
    }

    // TIM_CCR4的更新中断使能 CC4->DMA->LPTIM1->ADC
    void ConfigurePwmTimer()
    {
        // Disable PWM interrupt during reconfiguration to prevent ISR from
        // running while timer/DMA chain is in an inconsistent state.
        // Only do this if interrupts have been configured (pwm_irqn_ is set).
        // 在重新配置期间禁用 PWM 中断，防止 PWM 定时器和 DMA 在重新配置过程中触发中断
        // 仅在中断已经完成配置（pwm_irqn_ 已设置）时执行此操作
        const bool irq_was_enabled = (pwm_irqn_ != IRQn_Type{}) && NVIC_GetEnableIRQ(pwm_irqn_);
        if (irq_was_enabled) {
            NVIC_DisableIRQ(pwm_irqn_);
        }

        const auto pwm1_timer = pinmap_peripheral(options_.pwm1, PinMap_PWM);
        const auto pwm2_timer = pinmap_peripheral(options_.pwm2, PinMap_PWM);
        const auto pwm3_timer = pinmap_peripheral(options_.pwm3, PinMap_PWM);

        // All three must be the same and be valid.
        MJ_ASSERT(pwm1_timer != 0 && pwm1_timer == pwm2_timer && pwm2_timer == pwm3_timer);
        timer_ = reinterpret_cast<TIM_TypeDef *>(pwm1_timer);
        timer_sr_ = &timer_->SR;
        timer_cr1_ = &timer_->CR1;

        pwm1_ccr_ = FindCcr(timer_, options_.pwm1);
        pwm2_ccr_ = FindCcr(timer_, options_.pwm2);
        pwm3_ccr_ = FindCcr(timer_, options_.pwm3);

        // Enable the update interrupt.
        timer_->DIER = TIM_DIER_UIE;

        // Enable the update interrupt.
        timer_->CR1 =
            // Center-aligned mode 2.  The counter counts up and down
            // alternatively.  Output compare interrupt flags of channels
            // configured in output are set only when the counter is
            // counting up.
            (2 << TIM_CR1_CMS_Pos) |

            // ARR register is buffered.
            TIM_CR1_ARPE;

        // Enable DMA request on CC4 event. The DMA will trigger LPTIM1
        // which then triggers all ADCs simultaneously.
        // Using CC4 instead of Update because in center-aligned mode 2 (CMS=2),
        // the CC4 flag is set only when counting down, giving us exactly one
        // DMA trigger per PWM cycle. Update events would trigger twice per cycle.
        // CC4->DMA->LPTIM1->ADC
        timer_->DIER |= TIM_DIER_CC4DE;

        // Set up PWM.
        timer_->PSC = 0; // No prescaler.
        pwm_counts_ = HAL_RCC_GetPCLK1Freq() * 2 / (2 * rate_config_.pwm_rate_hz);
        timer_->ARR = pwm_counts_;

        // Set CCR4 to trigger at the top of the count (when counting
        // down).  Current sensing requires sampling when low-side
        // switches are ON, which happens at the peak of the PWM cycle
        // (counter near ARR).  We set CCR4 = ARR so the DMA triggers
        // right at the peak when counting down.
        // 将 CCR4 = ARR，使 DMA 在向下计数的峰值位置触发
        timer_->CCR4 = pwm_counts_;

        // Reinitialize the counter and update all registers.
        timer_->EGR |= TIM_EGR_UG;

        // Finally, enable the timer.
        timer_->CR1 |= TIM_CR1_CEN;

        // Re-enable PWM interrupt now that reconfiguration is complete.
        if (irq_was_enabled) {
            NVIC_EnableIRQ(pwm_irqn_);
        }
    }

    // ADC1~ADC5
    // 配置 ADC
    void ConfigureADC()
    {
        constexpr uint16_t kCycleMap[] = {
            /* 采样周期 */
            2, 6, 12, 24, 47, 92, 247, 640,
        };

        /* 将用户配置的 ADC 采样周期映射为寄存器编码 */
        const uint32_t cur_cycles = MapConfig(kCycleMap, config_.adc_cur_cycles); // 电流周期数
        const uint32_t aux_cycles = MapConfig(kCycleMap, config_.adc_aux_cycles); // 辅助端口周期数
        // make_cycles：生成周期数
        // v：用于选择 ADC 采样周期的请求值
        auto make_cycles = [](auto v) {
            return (v << 0) | (v << 3) | (v << 6) | (v << 9) | (v << 12) | (v << 15) | (v << 18) | (v << 21) | (v << 24);
        };
        const uint32_t all_cur_cycles = make_cycles(cur_cycles); // 采样周期
        const uint32_t all_aux_cycles = make_cycles(aux_cycles); // 采样通道

        __HAL_RCC_ADC12_CLK_ENABLE();
        __HAL_RCC_ADC345_CLK_ENABLE();

        // First, we have to disable everything to ensure we are in a
        // known state.
        DisableAdc(ADC1);
        DisableAdc(ADC2);
        DisableAdc(ADC3);
        DisableAdc(ADC4);
        DisableAdc(ADC5);

        // Per STM32G4 errata ES0430 section 2.7.11, ADC instances can impact
        // each other's accuracy when conversions are concurrent. To avoid this,
        // all ADCs must use the same clock configuration and be triggered
        // simultaneously by the same timer. We use synchronous AHB/2 mode
        // and ensure each ADC is started in an exact phase relationship to
        // the global cycle counter.
        // 多ADC相同TIM触发+相同时钟配置
        ADC12_COMMON->CCR = (2 << ADC_CCR_CKMODE_Pos) | // synchronous AHB/2
                            (1 << ADC_CCR_DUAL_Pos); // dual mode, regular + injected
        ADC345_COMMON->CCR = (2 << ADC_CCR_CKMODE_Pos) | // synchronous AHB/2
                             (1 << ADC_CCR_DUAL_Pos); // dual mode, regular + injected

        // ADC 预分频
        constexpr int kAdcPrescale = 2; // from the CKMODE above

        // Enable all ADCs with LPTIM1 external trigger for synchronized sampling.
        // Per STM32G4 errata ES0430 section 2.7.11, all ADCs must be triggered
        // simultaneously to avoid accuracy issues between ADC instances.
        // LPTIM1 is triggered via DMA from the PWM timer update event.
        EnableAdc(ms_timer_, ADC1, kAdcPrescale, 0, AdcTriggerMode::kLptim1);
        EnableAdc(ms_timer_, ADC2, kAdcPrescale, 0, AdcTriggerMode::kLptim1);
        EnableAdc(ms_timer_, ADC3, kAdcPrescale, 0, AdcTriggerMode::kLptim1);
        EnableAdc(ms_timer_, ADC4, kAdcPrescale, 0, AdcTriggerMode::kLptim1);
        EnableAdc(ms_timer_, ADC5, kAdcPrescale, 0, AdcTriggerMode::kLptim1);

        // ADC1~ADC3 CH1采样电流，ADC4 ADC5按硬件采温度、电压
        if (family0_) {
            adc1_sqr_ = ADC1->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                                     FindSqr(options_.current2) << ADC_SQR1_SQ1_Pos;
            adc2_sqr_ = ADC2->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                                     FindSqr(options_.current3) << ADC_SQR1_SQ1_Pos;
            adc3_sqr_ = ADC3->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                                     FindSqr(options_.current1) << ADC_SQR1_SQ1_Pos;
        } else {
            adc1_sqr_ = ADC1->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                                     FindSqr(options_.current1) << ADC_SQR1_SQ1_Pos;
            adc2_sqr_ = ADC2->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                                     FindSqr(options_.current2) << ADC_SQR1_SQ1_Pos;
            adc3_sqr_ = ADC3->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                                     FindSqr(options_.current3) << ADC_SQR1_SQ1_Pos;
        }
        if (family0_rev4_and_older_) {
            // For version <=4, we sample the motor temperature and the
            // battery sense first.
            adc4_sqr_ = ADC4->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                                     (msense_sqr_ << ADC_SQR1_SQ1_Pos);
            ADC5->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                         (vsense_sqr_ << ADC_SQR1_SQ1_Pos);
        } else if (g_measured_hw_family == 0) {
            // For 5+, ADC4 always stays on the battery.
            adc4_sqr_ = ADC4->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                                     (vsense_sqr_ << ADC_SQR1_SQ1_Pos);
            ADC5->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                         (tsense_sqr_ << ADC_SQR1_SQ1_Pos);
        } else if (family1or2or3or4_) {
            // For family 1, ADC4 always stays on temperature sense.
            adc4_sqr_ = ADC4->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                                     (tsense_sqr_ << ADC_SQR1_SQ1_Pos);
            ADC5->SQR1 = (0 << ADC_SQR1_L_Pos) | // length 1
                         (vsense_sqr_ << ADC_SQR1_SQ1_Pos);
        }

        // 采样周期
        ADC1->SMPR1 = all_cur_cycles;
        ADC1->SMPR2 = all_cur_cycles;
        ADC2->SMPR1 = all_cur_cycles;
        ADC2->SMPR2 = all_cur_cycles;
        ADC3->SMPR1 = all_cur_cycles;
        ADC3->SMPR2 = all_cur_cycles;

        // 采样通道
        ADC4->SMPR1 = all_aux_cycles;
        ADC4->SMPR2 = all_aux_cycles;
        ADC5->SMPR1 = all_aux_cycles;
        ADC5->SMPR2 = all_aux_cycles;
    }

    // Get the DMAMUX request input number for the given timer's CH4 event.
    // Using CH4 instead of Update because in center-aligned mode 2, the CC4
    // flag is set only when counting down, giving us exactly one DMA trigger
    // per PWM cycle. Update events would trigger on both edges.
    // 找出与定时器第 4 通道匹配的 DMAMUX 请求输入
    // timer：提供时基的定时器
    static uint32_t GetTimerCh4DmamuxInput(TIM_TypeDef *timer)
    {
        // From STM32G4 reference manual Table 93 (DMAMUX request MUX inputs)
        if (timer == TIM1)
            return 45; // TIM1_CH4
        if (timer == TIM2)
            return 59; // TIM2_CH4
        if (timer == TIM3)
            return 64; // TIM3_CH4
        if (timer == TIM4)
            return 70; // TIM4_CH4
        if (timer == TIM5)
            return 75; // TIM5_CH4
        mbed_die();
        return 0;
    }

    // TIM5_CH4->DMA->启动请求->脉冲触发->ADC采样
    void ConfigureLPTIM1()
    {
        // Configure LPTIM1 to generate a pulse on LPTIM1_OUT when triggered.
        // This pulse triggers all ADCs simultaneously.

        // Configure LPTIM1 clock source using proper HAL method
        RCC_PeriphCLKInitTypeDef PeriphClkInit = {}; // 外设时钟初始化
        PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_LPTIM1;
        PeriphClkInit.Lptim1ClockSelection = RCC_LPTIM1CLKSOURCE_PCLK1;
        if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
            return;
        }

        // Reset and enable LPTIM1 peripheral
        __HAL_RCC_LPTIM1_FORCE_RESET();
        __HAL_RCC_LPTIM1_RELEASE_RESET();
        __HAL_RCC_LPTIM1_CLK_ENABLE();

        // Initialize LPTIM1 for ADC triggering
        static LPTIM_HandleTypeDef lptim_adc; // lptimADC 对应的数据
        lptim_adc.Instance = LPTIM1;
        lptim_adc.Init.Clock.Source = LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC;
        lptim_adc.Init.Clock.Prescaler = LPTIM_PRESCALER_DIV4;
        lptim_adc.Init.Trigger.Source = LPTIM_TRIGSOURCE_SOFTWARE;
        lptim_adc.Init.OutputPolarity = LPTIM_OUTPUTPOLARITY_HIGH;
        lptim_adc.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
        lptim_adc.Init.CounterSource = LPTIM_COUNTERSOURCE_INTERNAL;
        lptim_adc.Init.Input1Source = LPTIM_INPUT1SOURCE_GPIO;
        lptim_adc.Init.Input2Source = LPTIM_INPUT2SOURCE_GPIO;

        if (HAL_LPTIM_Init(&lptim_adc) != HAL_OK) {
            while (true)
                ;
        }

        // Configure ARR/CMP values once during initialization and leave enabled
        // ARR 和 CMP 只在初始化时配置一次，后续运行过程中保持使能，不需要反复重新配置
        LPTIM1->CR |= LPTIM_CR_ENABLE;
        LPTIM1->ICR = LPTIM_ICR_ARROKCF;
        LPTIM1->ARR = 4;
        while (!(LPTIM1->ISR & LPTIM_ISR_ARROK))
            ;
        LPTIM1->ICR = LPTIM_ICR_CMPOKCF;
        LPTIM1->CMP = 1;
        while (!(LPTIM1->ISR & LPTIM_ISR_CMPOK))
            ;
    }

    // 触发采样(PWM更新事件 → DMA → LPTIM1 → ADCx采样)
    void ConfigureDmaLptimTrigger()
    {
        // Configure DMA to transfer SNGSTRT to LPTIM1->CR on each PWM timer
        // update event. This triggers LPTIM1 which then triggers all ADCs.
        // DMA 将 PWM 更新事件与 LPTIM1 的启动关联
        __HAL_RCC_DMA1_CLK_ENABLE();
        __HAL_RCC_DMA2_CLK_ENABLE();
        __HAL_RCC_DMAMUX1_CLK_ENABLE();

        MJ_ASSERT(options_.lptim_trigger_dma != nullptr);
        DMA_Channel_TypeDef *dma = options_.lptim_trigger_dma;
        DMAMUX_Channel_TypeDef *dmamux = Stm32Dma::SelectDmamux(dma);

        // Disable DMA channel before configuration
        dma->CCR = 0;

        // Configure DMAMUX to route PWM timer CH4 event to this DMA channel
        // TIMx_CH4->DMA
        dmamux->CCR = GetTimerCh4DmamuxInput(timer_);

        // Store the value to be transferred (ENABLE | SNGSTRT)
        lptim1_sngstrt_value_ = LPTIM_CR_ENABLE | LPTIM_CR_SNGSTRT;

        // Configure DMA channel:
        // - Memory to peripheral
        // - Memory address: &lptim1_sngstrt_value_
        // - Peripheral address: &LPTIM1->CR
        // - Transfer size: 32-bit
        // - No increment (single value, single destination)
        // - Circular mode (repeat on each trigger)
        dma->CPAR = reinterpret_cast<uint32_t>(&LPTIM1->CR);
        dma->CMAR = reinterpret_cast<uint32_t>(&lptim1_sngstrt_value_);
        dma->CNDTR = 1;

        dma->CCR = DMA_CCR_CIRC | // Circular mode
                   (0x2 << DMA_CCR_MSIZE_Pos) | // 32-bit memory size
                   (0x2 << DMA_CCR_PSIZE_Pos) | // 32-bit peripheral size
                   DMA_CCR_DIR | // Memory to peripheral
                   DMA_CCR_EN; // Enable channel
    }

    // 等待 ADC 到达所需状态
    // adc：ADC 外设或通道
    static void WaitForAdc(ADC_TypeDef *adc) MOTEUS_CCM_ATTRIBUTE
    {
        while ((adc->ISR & ADC_ISR_EOS) == 0)
            ;
    }

    // CALLED IN INTERRUPT CONTEXT.
    // 全局中断入口
    static void GlobalInterrupt() MOTEUS_CCM_ATTRIBUTE
    {
        g_impl_->ISR_HandleTimer();
    }

    // CALLED IN INTERRUPT CONTEXT.
    // 处理中断标志并调度本周期的控制工作
    void ISR_HandleTimer() __attribute__((always_inline)) MOTEUS_CCM_ATTRIBUTE
    {
        // From here, until when we finish sampling the ADC has a critical
        // speed requirement.  Any extra cycles will result in a lower
        // maximal duty cycle of the controller.  Thus there are lots of
        // micro-optimizations to try and speed things up by little bits.
        const auto sr = *timer_sr_; // 进入中断时定时器状态寄存器的快照
        const auto cr = *timer_cr1_; // 进入中断时定时器控制寄存器的快照

        // Reset the status register.
        timer_->SR = 0x00;

        if ((sr & TIM_SR_UIF) && (cr & TIM_CR1_DIR)) {
            ISR_DoTimer();
        }
    }

    // 暂时关闭 PWM 中断，防止低优先级处理期间重新进入
    // 设置 PendSV 挂起标志，触发后续处理
    void ISR_DoTimer() __attribute__((always_inline)) MOTEUS_CCM_ATTRIBUTE
    {
        phase_ = (phase_ + 1) & rate_config_.interrupt_mask;
        if (phase_) {
            return;
        }

#ifdef MOTEUS_PERFORMANCE_MEASURE
        DWT->CYCCNT = 0;
#endif

        // No matter what mode we are in, always sample our ADC and
        // position sensors.
        ISR_DoSenseCritical();

        // We should not re-enter into this interrupt until our low
        // priority portion is complete.
        NVIC_DisableIRQ(pwm_irqn_);

        SCB->ICSR |= SCB_ICSR_PENDSVSET_Msk;
    }

    // 从 PendSV 入口执行较低优先级的伺服工作
    static void GlobalPendSv() MOTEUS_CCM_ATTRIBUTE
    {
        g_impl_->ISR_DoTimerLowerPriority();
    }

    // PendSV 的执行入口 FOC控制实现
    // 完成 ADC 数据读取
    // 读取编码器等传感器
    // 计算当前电机状态
    // 执行电机控制算法
    void ISR_DoTimerLowerPriority() __attribute__((always_inline)) MOTEUS_CCM_ATTRIBUTE
    {
        SCB->ICSR |= SCB_ICSR_PENDSVCLR_Msk;

        ISR_DoSense();
#ifdef MOTEUS_PERFORMANCE_MEASURE
        status_.dwt.sense = DWT->CYCCNT;
#endif

        // current_data_ is volatile, so read it out now, and operate on
        // the pointer for the rest of the routine.
        CommandData *data = current_data_; // 供当前操作读取或更新的数据

        SinCos sin_cos = ISR_CalculateCurrentState(data->synthetic_theta); // 电流采样后变换

        if (config_.fixed_voltage_mode) {
            // Don't pretend we know where we are.
            status_.position = 0.0f;
            status_.velocity = 0.0f;
            status_.torque_Nm = 0.0f;
            status_.torque_error_Nm = 0.0f;
        }

#ifdef MOTEUS_PERFORMANCE_MEASURE
        status_.dwt.curstate = DWT->CYCCNT;
#endif

        ISR_DoControl(sin_cos, data);

#ifdef MOTEUS_PERFORMANCE_MEASURE
        status_.dwt.control = DWT->CYCCNT;
#endif

        ISR_MaybeEmitDebug();

#ifdef MOTEUS_PERFORMANCE_MEASURE
        status_.dwt.done = DWT->CYCCNT;
#endif

        const uint32_t cnt = timer_->CNT; // 计数值
        status_.final_timer = ((*timer_cr1_) & TIM_CR1_DIR) ? (pwm_counts_ - cnt) : (pwm_counts_ + cnt);
        status_.total_timer = 2 * pwm_counts_ * rate_config_.interrupt_divisor;

#ifdef MOTEUS_DEBUG_OUT
        debug_out_ = 0;
#endif

        NVIC_EnableIRQ(pwm_irqn_);
    }

    // ADC 数据读取与编码器采样
    // GlobalInterrupt->ISR_HandleTimer->ISR_DoTimer
    void ISR_DoSenseCritical() __attribute__((always_inline)) MOTEUS_CCM_ATTRIBUTE
    {
        // ADCs are triggered by hardware: Timer Update -> DMA -> LPTIM1
        // -> LPTIM1_OUT -> ADCs.  This satisfies STM32G4 errata ES0430
        // section 2.7.11 (simultaneous triggering).

        // Wait for ADC sampling to complete.
        // EOSMP采样阶段结束 EOS转换完成
        while ((ADC3->ISR & ADC_ISR_EOSMP) == 0)
            ;

#ifdef MOTEUS_DEBUG_OUT
        // We would like to set this debug pin as soon as possible.
        // However, if we flip it while the current ADCs are sampling,
        // they can get a lot more noise in some situations.  Thus just
        // wait until now.
        debug_out_ = 1;
#endif

        // We are now out of the most time critical portion of the ISR,
        // although it is still all pretty time critical since it runs at
        // up to 30kHz.  But time spent until now actually limits the
        // maximum duty cycle we can achieve, whereas time spent below
        // just eats cycles the rest of the code could be using.

        // Check to see if any motor outputs are now high.  If so, fault,
        // because we have exceeded the maximum duty cycle we can achieve
        // while still sampling current correctly.

#ifndef MOTEUS_DISABLE_PWM_CYCLE_OVERRUN
        // 避免占空比过高导致电流采样失效
        if (status_.mode != kFault && phase_monitors_.read()) { // 检测到 PWM 相线在规定的电流采样窗口内处于不允许的状态，就触发 PWM 周期过载故障
            status_.mode = kFault;
            status_.fault = errc::kPwmCycleOverrun;
        }
#endif
    }

    // 更新本控制周期使用的传感器反馈
    void ISR_DoSense() __attribute__((always_inline)) MOTEUS_CCM_ATTRIBUTE
    {
        // With sampling done, we can kick off our encoder read.
        aux1_port_->ISR_MaybeStartSample();
        aux2_port_->ISR_MaybeStartSample();

        if (std::isnan(current_data_->timeout_s) || current_data_->timeout_s != 0.0f) {
            status_.timeout_s = current_data_->timeout_s;
            current_data_->timeout_s = 0.0;
        }

        // And now, wait for the entire conversion to complete.  We
        // started ADC3 last, so we just wait for it.
        WaitForAdc(ADC3);

#ifdef MOTEUS_PERFORMANCE_MEASURE
        status_.dwt.adc_done = DWT->CYCCNT;
#endif

        if (family0_) {
            status_.adc_cur1_raw = ADC3->DR;
            status_.adc_cur2_raw = ADC1->DR;
            status_.adc_cur3_raw = ADC2->DR;
        } else if (family1_) {
            status_.adc_cur1_raw = ADC1->DR;
            status_.adc_cur2_raw = ADC2->DR;
            status_.adc_cur3_raw = ADC3->DR;
        } else if (family2or3or4_) {
            status_.adc_cur1_raw = ADC3->DR;
            status_.adc_cur2_raw = ADC2->DR;
            status_.adc_cur3_raw = ADC1->DR;
        }

        // With hardware LPTIM1 triggering, ADC5 samples one channel per
        // control cycle. We alternate between the two channels
        // (vsense/tsense or tsense/msense depending on board version)
        // each cycle.
        WaitForAdc(ADC4);
        WaitForAdc(ADC5);

        // Clear the end of sample flag for the ADCs we check.
        ADC3->ISR |= (ADC_ISR_EOSMP | ADC_ISR_EOS);
        ADC4->ISR |= (ADC_ISR_EOSMP | ADC_ISR_EOS);
        ADC5->ISR |= (ADC_ISR_EOSMP | ADC_ISR_EOS);

        // Read ADC4 (same every cycle)
        if (family0_rev4_and_older_) {
            status_.adc_motor_temp_raw = ADC4->DR;
        } else if (family0_) {
            status_.adc_voltage_sense_raw = ADC4->DR;
        } else if (family1or2or3or4_) {
            status_.adc_fet_temp_raw = ADC4->DR;
        }

        // Read ADC5 based on which phase we're in, then switch to other channel
        // ADC5 在两个辅助采样通道之间交替切换
        if (adc5_phase_ == 0) {
            // First channel: vsense (family0_rev4_and_older, family1or2or3) or
            //                fet_temp (family0)
            if (family0_rev4_and_older_) {
                status_.adc_voltage_sense_raw = ADC5->DR;
                ADC5->SQR1 = (0 << ADC_SQR1_L_Pos) | (tsense_sqr_ << ADC_SQR1_SQ1_Pos);
            } else if (family0_) {
                status_.adc_fet_temp_raw = ADC5->DR;
                ADC5->SQR1 = (0 << ADC_SQR1_L_Pos) | (msense_sqr_ << ADC_SQR1_SQ1_Pos);
            } else if (family1or2or3or4_) {
                status_.adc_voltage_sense_raw = ADC5->DR;
                ADC5->SQR1 = (0 << ADC_SQR1_L_Pos) | (msense_sqr_ << ADC_SQR1_SQ1_Pos);
            }
        } else {
            // Second channel: tsense (family0_rev4_and_older) or
            //                 msense (family0, family1or2or3)
            if (family0_rev4_and_older_) {
                status_.adc_fet_temp_raw = ADC5->DR;
                ADC5->SQR1 = (0 << ADC_SQR1_L_Pos) | (vsense_sqr_ << ADC_SQR1_SQ1_Pos);
            } else if (family0_) {
                status_.adc_motor_temp_raw = ADC5->DR;
                ADC5->SQR1 = (0 << ADC_SQR1_L_Pos) | (tsense_sqr_ << ADC_SQR1_SQ1_Pos);
            } else if (family1or2or3or4_) {
                status_.adc_motor_temp_raw = ADC5->DR;
                ADC5->SQR1 = (0 << ADC_SQR1_L_Pos) | (vsense_sqr_ << ADC_SQR1_SQ1_Pos);
            }
        }
        adc5_phase_ = 1 - adc5_phase_;

#ifdef MOTEUS_PERFORMANCE_MEASURE
        status_.dwt.start_pos_sample = DWT->CYCCNT;
#endif

        aux1_port_->ISR_MaybeFinishSample(); // 编码器原始数据采样
        aux2_port_->ISR_MaybeFinishSample();
        aux_adc_->ISR_StartSample();

#ifdef MOTEUS_PERFORMANCE_MEASURE
        status_.dwt.done_pos_sample = DWT->CYCCNT;
#endif
        motor_position_->ISR_Update(); // 编码器采样

        velocity_filter_(position_.velocity, &status_.velocity_filt); // 速度进行滤波

#ifdef MOTEUS_PERFORMANCE_MEASURE
        status_.dwt.done_temp_sample = DWT->CYCCNT;
#endif

        {
            status_.fet_temp_C = fet_thermistor_.Calculate(status_.adc_fet_temp_raw);
            temperature_filter_(status_.fet_temp_C, &status_.filt_fet_temp_C);

            if (config_.enable_motor_temperature) {
                status_.motor_temp_C = motor_thermistor_.Calculate(status_.adc_motor_temp_raw);
                temperature_filter_(status_.motor_temp_C, &status_.filt_motor_temp_C);
            } else {
                status_.motor_temp_C = status_.filt_motor_temp_C = 0.0f;
            }
        }

        status_.position = position_.position;
        status_.velocity = position_.velocity;

        aux_adc_->ISR_EndSample();
        aux1_port_->ISR_EndAnalogSample();
        aux2_port_->ISR_EndAnalogSample();
    }

    // This is called from the ISR.
    //
    // Returns the SinCos for use by ISR_DoControl.
    // ADC 原始值转换成实际的电机控制数据(电流采样后变换)
    // use_synthetic_theta：使用合成电角度
    SinCos ISR_CalculateCurrentState(bool use_synthetic_theta) MOTEUS_CCM_ATTRIBUTE
    {
        status_.cur1_A = (status_.adc_cur1_raw - status_.adc_cur1_offset) * adc_scale_;
        status_.cur2_A = (status_.adc_cur2_raw - status_.adc_cur2_offset) * adc_scale_;
        status_.cur3_A = (status_.adc_cur3_raw - status_.adc_cur3_offset) * adc_scale_;
        if (motor_.phase_invert) { // 相序调整
            std::swap(status_.cur2_A, status_.cur3_A);
        }
        status_.bus_V = status_.adc_voltage_sense_raw * vsense_adc_scale_; // 母线电压

        // 当前角度的正弦与余弦
        const SinCos sin_cos = ISR_CalculateDerivedQuantities(status_.cur1_A, status_.cur3_A, status_.cur2_A,
                                                              use_synthetic_theta); // 计算 SinCos

        // 最大功率限制(根据母线电压和板级功率限制计算当前允许的最大功率)
        status_.max_power_W = [&]() {
            if (config_.override_board_max_power && std::isfinite(config_.max_power_W)) {
                return config_.max_power_W;
            }

            // 电路板功率限值
            const float board_power_limit =
                Limit(Interpolate(status_.filt_bus_V, g_hw_pins.power_V_l, g_hw_pins.power_V_h, g_hw_pins.power_P_l_W, g_hw_pins.power_P_h_W),
                      g_hw_pins.power_P_h_W, g_hw_pins.power_P_l_W) *
                pwm_derate_;
            if (!std::isfinite(config_.max_power_W)) {
                return board_power_limit;
            }
            return std::min(config_.max_power_W, board_power_limit);
        }();
#ifdef MOTEUS_EMIT_CURRENT_TO_DAC
        DAC1->DHR12R1 = static_cast<uint32_t>(status_.d_A * 400.0f + 2048.0f);
#endif
        return sin_cos;
    }

    // 返回转矩导通
    bool torque_on() const
    {
        switch (status_.mode) {
        case kNumModes: {
            MJ_ASSERT(false);
            return false;
        }
        case kFault:
        case kCalibrating:
        case kCalibrationComplete:
        case kEnabling:
        case kStopped: {
            return false;
        }
        case kPwm:
        case kVoltage:
        case kVoltageFoc:
        case kVoltageDq:
        case kCurrent:
        case kPosition:
        case kZeroVelocity:
        case kStayWithinBounds:
        case kMeasureInductance:
        case kBrake: {
            return true;
        }
        case kPositionTimeout: {
            return config_.timeout_mode != 0;
        }
        }
        return false;
    }

    // 电流零点校准
    void ISR_DoCalibrating()
    {
        calibrate_adc1_ += status_.adc_cur1_raw;
        calibrate_adc2_ += status_.adc_cur2_raw;
        calibrate_adc3_ += status_.adc_cur3_raw;
        calibrate_count_++;

        if (calibrate_count_ < kCalibrateCount) {
            return;
        }

        const uint16_t new_adc1_offset = calibrate_adc1_ / kCalibrateCount; // 新 ADC1 偏移量
        const uint16_t new_adc2_offset = calibrate_adc2_ / kCalibrateCount; // 新 ADC2 偏移量
        const uint16_t new_adc3_offset = calibrate_adc3_ / kCalibrateCount; // 新 ADC3 偏移量

        if (std::abs(static_cast<int>(new_adc1_offset) - 2048) > 200 || std::abs(static_cast<int>(new_adc2_offset) - 2048) > 200 ||
            std::abs(static_cast<int>(new_adc3_offset) - 2048) > 200) {
            // Error calibrating.  Just fault out.
            status_.mode = kFault;
            status_.fault = errc::kCalibrationFault;
            return;
        }

        status_.adc_cur1_offset = new_adc1_offset;
        status_.adc_cur2_offset = new_adc2_offset;
        status_.adc_cur3_offset = new_adc3_offset;
        status_.mode = kCalibrationComplete;
    }

    // 在调试输出启用时发送本周期的数据
    void ISR_MaybeEmitDebug() MOTEUS_CCM_ATTRIBUTE
    {
        if (config_.emit_debug == 0 || !debug_uart_) {
            return;
        }

        debug_buf_[0] = 0x5a;

        int pos = 1; // 位置

        // 写入标量
        auto write_scalar =
            // value：处理中的数值
            [&](auto value) {
                if ((pos + sizeof(value)) > sizeof(debug_buf_)) {
                    return;
                }
                std::memcpy(&debug_buf_[pos], &value, sizeof(value));
                pos += sizeof(value);
            };

        if (config_.emit_debug & (1 << 0)) {
            write_scalar(static_cast<uint16_t>(aux1_port_->status()->spi.value * 4));
        }

        if (config_.emit_debug & (1 << 1)) {
            write_scalar(static_cast<int16_t>(32767.0f * status_.velocity / 100.0f));
        }

        if (config_.emit_debug & (1 << 2)) {
            write_scalar(static_cast<int16_t>(32767.0f * status_.d_A / 100.0f));
        }
        if (config_.emit_debug & (1 << 3)) {
            write_scalar(static_cast<int16_t>(32767.0f * status_.q_A / 100.0f));
        }
        if (config_.emit_debug & (1 << 4)) {
            write_scalar(status_.adc_cur1_raw);
        }
        if (config_.emit_debug & (1 << 5)) {
            write_scalar(status_.adc_cur2_raw);
        }
        if (config_.emit_debug & (1 << 6)) {
            write_scalar(status_.adc_cur3_raw);
        }

        if (config_.emit_debug & (1 << 7)) {
            write_scalar(static_cast<int16_t>(32767.0f * status_.cur1_A / 100.0f));
        }

        if (config_.emit_debug & (1 << 8)) {
            write_scalar(static_cast<int16_t>(32767.0f * status_.cur2_A / 100.0f));
        }

        if (config_.emit_debug & (1 << 9)) {
            write_scalar(static_cast<int16_t>(32767.0f * status_.cur3_A / 100.0f));
        }

        if (config_.emit_debug & (1 << 10)) {
            write_scalar(static_cast<int16_t>(32767.0f * control_.torque_Nm / 30.0f));
        }

        if (config_.emit_debug & (1 << 11)) {
            write_scalar(static_cast<uint16_t>(position_.sources[0].raw));
        }

        if (config_.emit_debug & (1 << 12)) {
            write_scalar(static_cast<uint16_t>(position_.sources[1].raw));
        }

        if (config_.emit_debug & (1 << 13)) {
            write_scalar(static_cast<uint16_t>(position_.sources[2].raw));
        }

        if (config_.emit_debug & (1 << 14)) {
            write_scalar(static_cast<uint16_t>(status_.final_timer));
        }

        if (config_.emit_debug & (1 << 15)) {
            write_scalar(static_cast<int16_t>(32767.0f * control_.d_V / 64.0f));
        }

        if (config_.emit_debug & (1 << 16)) {
            write_scalar(static_cast<int16_t>(32767.0f * control_.q_V / 64.0f));
        }

        if (config_.emit_debug & (1 << 17)) {
            write_scalar(static_cast<int16_t>(control_.pwm.a * 32767.0f));
        }

        if (config_.emit_debug & (1 << 18)) {
            write_scalar(static_cast<int16_t>(control_.pwm.b * 32767.0f));
        }

        if (config_.emit_debug & (1 << 19)) {
            write_scalar(static_cast<int16_t>(control_.pwm.c * 32767.0f));
        }

        if (config_.emit_debug & (1 << 20)) {
            write_scalar(static_cast<int16_t>(32767.0f * status_.torque_Nm / 30.0f));
        }

        if (config_.emit_debug & (1 << 21)) {
            write_scalar(static_cast<uint16_t>(32767.0f * status_.power_W / 3000.0f));
        }

        // Additional debug outputs for instability investigation
        if (config_.emit_debug & (1 << 22)) {
            // pid_d integral, scale ±100V range
            write_scalar(static_cast<int16_t>(32767.0f * status_.pid_d.integral / 100.0f));
        }
        if (config_.emit_debug & (1 << 23)) {
            // pid_q integral, scale ±100V range
            write_scalar(static_cast<int16_t>(32767.0f * status_.pid_q.integral / 100.0f));
        }
        if (config_.emit_debug & (1 << 24)) {
            // electrical_theta, scale 0-2pi to full int16 range
            write_scalar(static_cast<int16_t>(32767.0f * status_.electrical_theta / kPi));
        }
        if (config_.emit_debug & (1 << 25)) {
            // motor_base_velocity, scale ±200 rev/s
            write_scalar(static_cast<int16_t>(32767.0f * status_.motor_base_velocity / 200.0f));
        }
        if (config_.emit_debug & (1 << 26)) {
            // commanded d_A (i_d_A), scale ±100A range
            write_scalar(static_cast<int16_t>(32767.0f * control_.i_d_A / 100.0f));
        }
        if (config_.emit_debug & (1 << 27)) {
            // commanded q_A (i_q_A), scale ±100A range
            write_scalar(static_cast<int16_t>(32767.0f * control_.i_q_A / 100.0f));
        }
        if (config_.emit_debug & (1 << 28)) {
            write_scalar(static_cast<int16_t>(32767.0f * status_.control_velocity.value_or(0.0f) / 100.0f));
        }

        // We rely on the FIFO to queue these things up.
        // 当前遍历位置的索引
        for (int i = 0; i < pos; i++) {
            debug_uart_->TDR = debug_buf_[i];
        }
    }

    // Runs at 1kHz from the main loop, not the ISR.  Every field read
    // here that the ISR writes is a 32 bit aligned value, so each read
    // is atomic even if the set is not perfectly coherent.  That is
    // fine for a thermal model, whose fastest mode is several
    // milliseconds.
    // 温度模型与 PWM 输出
    // - FET 温度
    // - 母线电压
    // - 三相电流
    // - PWM 占空比
    // - 电机电频率
    // - MOSFET 驱动配置
    // - 采样电阻
    // 计算 FET 结温模型
    void UpdateFetThermalModel()
    {
        FetThermalModel::Inputs in;
        in.dt_s = 0.001f;
        in.thermistor_C = status_.filt_fet_temp_C; // 板载NTC温度
        in.bus_V = status_.filt_bus_V;
        in.pwm_rate_hz = static_cast<float>(rate_config_.pwm_rate_hz);

        const Vec3 &pwm = control_.pwm; // 上下桥臂 MOSFET 各自的导通时间及导通损耗
        const float electrical_hz = position_.velocity * inv_rotor_to_output_ratio_ * motor_.poles * 0.5f;
        in.SetPhases(torque_on(), motor_.phase_invert, status_.cur1_A, status_.cur2_A, status_.cur3_A, pwm.a, pwm.b, pwm.c, electrical_hz,
                     status_.d_A, status_.q_A); // 低速堵转和高速旋转采用不同的热模型(功率P计算方式)

        in.gate = motor_driver_->gate_drive(); // 栅极充电+放电电流(配置值)
        in.shunt_ohm = config_.current_sense_ohm;
        in.junction_fault_C = config_.fet_junction_fault_temperature; // MOSFET结温故障阈值
        in.junction_margin_C = config_.fet_junction_temperature_margin; // MOSFET结温降额区间
        in.hot_start = config_.fet_junction_hot_start; // 	热模型热启动配置

        // 热模型
        fet_thermal_model_.Update(g_hw_pins.fet_thermal, in, &fet_model_status_);

        // 降额系数
        UpdateFetDerate(status_.filt_fet_temp_C, fet_model_status_.junction_derate_fraction);
    }

    // PWM输出
    void DoPwmControl(const Vec3 &pwm) MOTEUS_CCM_ATTRIBUTE
    {
        const uint16_t pwm1 = static_cast<uint16_t>(pwm.a * pwm_counts_);
        const uint16_t pwm2 = static_cast<uint16_t>(pwm.b * pwm_counts_);
        const uint16_t pwm3 = static_cast<uint16_t>(pwm.c * pwm_counts_);

        *pwm1_ccr_ = pwm1;
        if (!motor_.phase_invert) {
            *pwm2_ccr_ = pwm3;
            *pwm3_ccr_ = pwm2;
        } else {
            *pwm2_ccr_ = pwm2;
            *pwm3_ccr_ = pwm3;
        }

        motor_driver_->PowerOn();
    }

    // 关闭驱动器，PWM 清零
    void DoHardStop() MOTEUS_CCM_ATTRIBUTE
    {
        const auto result = motor_driver_->StartEnable(false); // 不使能
        MJ_ASSERT(result == MotorDriver::kDisabled);
        motor_driver_->PowerOff();
        *pwm1_ccr_ = 0;
        *pwm2_ccr_ = 0;
        *pwm3_ccr_ = 0;
    }

    // 校准ADC
    void DoCalibrating() MOTEUS_CCM_ATTRIBUTE
    {
        ISR_DoCalibrating();
    }

    // PWM 比较值清零，驱动器保持上电
    void DoBrake() MOTEUS_CCM_ATTRIBUTE
    {
        *pwm1_ccr_ = 0;
        *pwm2_ccr_ = 0;
        *pwm3_ccr_ = 0;
        motor_driver_->PowerOn();
    }

    // 	PWM 清零，驱动器断电
    void DoHiz() MOTEUS_CCM_ATTRIBUTE
    {
        *pwm1_ccr_ = 0;
        *pwm2_ccr_ = 0;
        *pwm3_ccr_ = 0;
        motor_driver_->PowerOff();
    }

    // 校准
    void StartCalibrating() MOTEUS_CCM_ATTRIBUTE
    {
        (*pwm1_ccr_) = 0;
        (*pwm2_ccr_) = 0;
        (*pwm3_ccr_) = 0;
        motor_driver_->PowerOff();

        calibrate_adc1_ = 0;
        calibrate_adc2_ = 0;
        calibrate_adc3_ = 0;
        calibrate_count_ = 0;
    }

    // 返回电机驱动器故障
    bool motor_driver_fault() const MOTEUS_CCM_ATTRIBUTE
    {
        return motor_driver_->fault();
    }

    // 返回 CORDIC
    // radians_q31：弧度 q31
    SinCos cordic(int32_t radians_q31) const MOTEUS_CCM_ATTRIBUTE
    {
        return cordic_(radians_q31);
    }

    // 返回绝对相对差值
    int64_t absolute_relative_delta() const MOTEUS_CCM_ATTRIBUTE
    {
        return static_cast<int64_t>(motor_position_->absolute_relative_delta.load());
    }

    const Options options_; // 保留供后续操作使用的选项
    MillisecondTimer *const ms_timer_; // 毫秒定时器
    MotorDriver *const motor_driver_; // 电机驱动器
    AuxADC *const aux_adc_; // 辅助端口 ADC
    AuxPort *const aux1_port_; // 辅助端口 1 端口
    AuxPort *const aux2_port_; // 辅助端口 2 端口
    MotorPosition *const motor_position_; // 电机位置

    Motor &motor_ = *motor_position_->motor(); // 电机
    const MotorPosition::Status &position_ = motor_position_->status(); // 位置
    Config config_; // 本实例保留的运行配置
    PositionConfig position_config_; // 位置配置

    // Counterpart to isr_motor_position_epoch_ (inherited from
    // BldcServoControl), only accessed from the main loop.
    uint8_t main_motor_position_epoch_ = 0; // 主循环上一次观察到的位置配置代次

    TIM_TypeDef *timer_ = nullptr; // 提供计时服务的定时器
    volatile uint32_t *timer_sr_ = nullptr; // 定时器 sr
    volatile uint32_t *timer_cr1_ = nullptr; // 定时器 cr1
    ADC_TypeDef *const adc1_ = ADC1; // ADC1 的寄存器接口
    ADC_TypeDef *const adc2_ = ADC2; // ADC2 的寄存器接口
    ADC_TypeDef *const adc3_ = ADC3; // ADC3 的寄存器接口
#if defined(TARGET_STM32G4)
    ADC_TypeDef *const adc4_ = ADC4; // ADC4 的寄存器接口
    ADC_TypeDef *const adc5_ = ADC5; // ADC5 的寄存器接口
    ADC_Common_TypeDef *const adc12_common_ = ADC12_COMMON; // ADC12 公共
    ADC_Common_TypeDef *const adc345_common_ = ADC345_COMMON; // ADC345 公共
#endif
    DAC_TypeDef *const dac_ = DAC; // 数模转换器接口

    // We create these to initialize our pins as output and PWM mode,
    // but otherwise don't use them.
    PwmOut pwm1_; // 第一路 PWM 输出
    PwmOut pwm2_; // 第二路 PWM 输出
    PwmOut pwm3_; // 第三路 PWM 输出

    PhaseMonitors phase_monitors_; // 相位监测器

    volatile uint32_t *pwm1_ccr_ = nullptr; // PWM1 捕获比较寄存器
    volatile uint32_t *pwm2_ccr_ = nullptr; // PWM2 捕获比较寄存器
    volatile uint32_t *pwm3_ccr_ = nullptr; // PWM3 捕获比较寄存器

    AnalogIn current1_; // 电流 1
    AnalogIn current2_; // 电流 2
    AnalogIn current3_; // 电流 3
    AnalogIn vsense_; // 电压采样
    uint32_t vsense_sqr_ = {}; // 电压采样采样序列寄存器
    AnalogIn tsense_; // 功率级热敏电阻的采样输入
    uint32_t tsense_sqr_ = {}; // 温度采样采样序列寄存器
    AnalogIn msense_; // 电机热敏电阻的采样输入
    uint32_t msense_sqr_ = {}; // 电机温度采样采样序列寄存器

    AnalogOut debug_dac_; // 调试 dac

#ifdef MOTEUS_DEBUG_OUT
    // This is just for debugging.
    DigitalOut debug_out_; // 调试输出
#endif

    RateConfig rate_config_; // 速率配置

    int32_t phase_ = 0; // 相位

    // Tracks which ADC5 channel is being sampled (alternates each control cycle).
    // 0 = first channel (vsense/tsense/fet_temp depending on board)
    // 1 = second channel (tsense/msense depending on board)
    int32_t adc5_phase_ = 0; // 当前 ADC5 采样使用的阶段

    // Value transferred by DMA to LPTIM1->CR to trigger ADC sampling.
    // Must be in memory accessible by DMA (not CCM).
    uint32_t lptim1_sngstrt_value_ = 0; // lptim1sngstrt 数值

    // On family 4 (moteus-r5), the NTC thermistor is on the low side of
    // the voltage divider; on all prior families it is on the high side.
    // MOS 管热敏电阻
    Thermistor fet_thermistor_{g_measured_hw_family == 4 ? Thermistor::kLow : Thermistor::kHigh};
    // 电机热敏电阻
    Thermistor motor_thermistor_{g_measured_hw_family == 4 ? Thermistor::kLow : Thermistor::kHigh};

    CommandData data_buffers_[2] = {}; // 数据缓冲区组

    // CommandData has its data updated to the ISR by first writing the
    // new command into (*next_data_) and then swapping it with
    // current_data_.
    CommandData *volatile current_data_{&data_buffers_[0]}; // 本周期正在执行的控制指令缓冲区
    CommandData *volatile next_data_{&data_buffers_[1]}; // 供后续周期使用的指令缓冲区

    // This copy of CommandData exists solely for telemetry, and should
    // never be read by an ISR.
    CommandData telemetry_data_; // 遥测数据

    // These values should only be modified from within the ISR.
    Status status_; // 供模块维护和上报的状态
    Control control_; // 控制
    uint32_t calibrate_adc1_ = 0; // 校准 ADC1
    uint32_t calibrate_adc2_ = 0; // 校准 ADC2
    uint32_t calibrate_adc3_ = 0; // 校准 ADC3
    uint16_t calibrate_count_ = 0; // 校准计数

    SimplePI pid_d_{&pid_d_config_, &status_.pid_d}; // D轴电流环 PI 控制器
    SimplePI pid_q_{&pid_q_config_, &status_.pid_q}; // Q轴电流环 PI 控制器
    PID pid_position_{&config_.pid_position, &status_.pid_position}; // 位置环 PID 控制器

    USART_TypeDef *debug_uart_ = nullptr; // 调试 UART
    USART_TypeDef *onboard_debug_uart_ = nullptr; // 板载调试 UART

    // 7 bytes is the max that we can get out at 3Mbit running at
    // 40000Hz.
    uint8_t debug_buf_[7] = {}; // 调试缓冲区

    float adc_scale_ = 0.0f; // 将 ADC 计数换算成物理量的比例系数
    float pwm_derate_ = 1.0f; // PWM 降额

    float vsense_adc_scale_ = 0.0f; // 电压采样 ADC 比例系数

    uint32_t pwm_counts_ = 0; // 一个 PWM 周期使用的定时器计数范围
    Cordic cordic_; // 用于计算电角度正弦和余弦的接口

    uint32_t adc1_sqr_ = 0; // ADC1 采样序列寄存器
    uint32_t adc2_sqr_ = 0; // ADC2 采样序列寄存器
    uint32_t adc3_sqr_ = 0; // ADC3 采样序列寄存器
    uint32_t adc4_sqr_ = 0; // ADC4 采样序列寄存器

    IRQn_Type pwm_irqn_ = {}; // PWM 中断号

    ExponentialFilter velocity_filter_; // 速度滤波
    ExponentialFilter temperature_filter_; // 平滑温度采样值的低通滤波器
    FetThermalStatus fet_model_status_; // MOS 管模型状态
    FetThermalModel fet_thermal_model_; // MOS 管热模型

    // 硬件系列 0 硬件修订号 4 与更早版本
    const bool family0_rev4_and_older_ = (g_measured_hw_family == 0 && g_measured_hw_rev <= 4);
    const bool family0_ = (g_measured_hw_family == 0); // 硬件系列 0
    // 硬件系列 1or2or3or4
    const bool family1or2or3or4_ = (g_measured_hw_family == 1 || g_measured_hw_family == 2 || g_measured_hw_family == 3 || g_measured_hw_family == 4);
    // 硬件系列 2or3or4
    const bool family2or3or4_ = (g_measured_hw_family == 2 || g_measured_hw_family == 3 || g_measured_hw_family == 4);
    const bool family1_ = (g_measured_hw_family == 1); // 硬件系列 1

    static Impl *g_impl_; // g 实现对象
};

BldcServo::Impl *BldcServo::Impl::g_impl_ = nullptr; // g 实现对象

// 无刷电机伺服
// pool：为长生命周期对象分配存储的内存池
// persistent_config：负责注册和保存持久化参数
// telemetry_manager：注册可供上位机读取的遥测数据
// millisecond_timer：毫秒定时器
// motor_driver：电机驱动器
// aux_adc：辅助端口 ADC
// aux1_port：辅助端口 1 端口
// aux2_port：辅助端口 2 端口
// motor_position：电机位置
// options：初始化或执行本操作时采用的选项
BldcServo::BldcServo(micro::Pool *pool, micro::PersistentConfig *persistent_config, micro::TelemetryManager *telemetry_manager,
                     MillisecondTimer *millisecond_timer, MotorDriver *motor_driver, AuxADC *aux_adc, AuxPort *aux1_port, AuxPort *aux2_port,
                     MotorPosition *motor_position, const Options &options)
    : impl_(pool, persistent_config, telemetry_manager, millisecond_timer, motor_driver, aux_adc, aux1_port, aux2_port, motor_position, options)
{
} // 前向声明的持有对象如：class Impl impl_==>对外使用

// 结束 BldcServo 实例的生命周期
BldcServo::~BldcServo() {}

// 外部接口(实际调用void Start())
void BldcServo::Start()
{
    impl_->Start();
}

// 执行每毫秒调度一次的维护工作
void BldcServo::PollMillisecond()
{
    impl_->PollMillisecond();
}

// 指令
// data：供当前操作读取或更新的数据
void BldcServo::Command(const CommandData &data)
{
    impl_->Command(data);
}

// 电机运行状态数据->PC
const BldcServo::Status &BldcServo::status() const
{
    return impl_->status();
}

// 本模块使用的配置
const BldcServo::Config &BldcServo::config() const
{
    return impl_->config();
}

// 返回控制
const BldcServo::Control &BldcServo::control() const
{
    return impl_->control();
}

// 返回辅助端口 1
const AuxPort::Status &BldcServo::aux1() const
{
    return impl_->aux1();
}

// 返回辅助端口 2
const AuxPort::Status &BldcServo::aux2() const
{
    return impl_->aux2();
}

// 返回电机位置
const MotorPosition::Status &BldcServo::motor_position() const
{
    return impl_->motor_position();
}

// 电机位置配置
MotorPosition::Config *BldcServo::motor_position_config()
{
    return impl_->motor_position_config();
}

// 返回电机位置配置
const MotorPosition::Config *BldcServo::motor_position_config() const
{
    return impl_->motor_position_config();
}

// 将输出位置对齐到与给定位置最近的等效圈数
// position：位置
void BldcServo::SetOutputPositionNearest(float position)
{
    impl_->SetOutputPositionNearest(position);
}

// 以给定的位置重新标定输出坐标
// position：位置
void BldcServo::SetOutputPosition(float position)
{
    impl_->SetOutputPosition(position);
}

// 请求重新捕获编码器索引
void BldcServo::RequireReindex()
{
    impl_->RequireReindex();
}

// 将轨迹控制的初始位置和速度对齐到当前反馈
void BldcServo::RecapturePositionVelocity()
{
    impl_->RecapturePositionVelocity();
}

// 返回故障状态
// fault_code：故障代码
void BldcServo::Fault(moteus::errc fault_code)
{
    impl_->Fault(fault_code);
}

} // namespace moteus
