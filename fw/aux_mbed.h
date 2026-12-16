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

#include <atomic>

#include "mbed.h"

#include "fw/aux_common.h"
#include "fw/ccm.h"
#include "fw/mbed_util.h"
#include "fw/millisecond_timer.h"
#include "fw/stm32_dma.h"
#include "fw/stm32_gpio_interrupt_in.h"

namespace moteus
{
namespace aux
{

struct AuxPinConfig { /* 描述引脚对应的硬件资源 */
    int number = -1; // 编号
    PinName mbed = NC; // mbed 引脚
    int adc_num = -1; // ADC 数量
    int adc_sqr = -1; // ADC 采样序列寄存器
    I2C_TypeDef *i2c = nullptr; // i2c 接口或其配置
    SPI_TypeDef *spi = nullptr; // SPI 接口或其配置
    USART_TypeDef *uart = nullptr; // UART 接口或其配置
    TIM_TypeDef *timer = nullptr; // 提供时基的定时器
};

struct AuxExtraOptions { /* 额外的硬件选项 */
    PinName i2c_pullup = NC; // i2c 上拉
    // When >= 0, the I2C pullup for this port is controlled by the given
    // bit on the shared I/O expander.  The bit drives a PFET gate and is
    // active low: the output is driven low to enable the pullup and high
    // to disable it.  Only one of i2c_pullup or i2c_pullup_expander_bit
    // should be set per port.
    int i2c_pullup_expander_bit = -1; // i2c 上拉扩展器位
    // When >= 0, the hall input filter for this port is controlled by the
    // given bit on the shared I/O expander.  The bit is active high: the
    // output is driven high to enable the filter and low to disable it.
    int hall_filter_expander_bit = -1; // 霍尔滤波扩展器位
    PinName rs422_re = NC; // rs422re 引脚
    PinName rs422_de = NC; // rs422 驱动使能
};

struct AuxHardwareConfig { /* 引脚描述 */
    std::array<AuxPinConfig, 8> pins; // 引脚
    AuxExtraOptions options = {}; // 初始化或执行本操作时采用的选项
};

struct SpiPinOption {
    SPI_TypeDef *spi = nullptr; // SPI 接口或其配置
    PinName sck = NC; // SPI 时钟引脚
    PinName miso = NC; // SPI 主收从发引脚
    PinName mosi = NC; // SPI 主发从收引脚
    PinName cs = NC; // SPI 片选引脚
};

struct UartPinOption {
    USART_TypeDef *uart = nullptr; // UART 接口或其配置
    PinName tx = NC; // 串行发送引脚
    PinName rx = NC; // 串行接收引脚
};

class Stm32Quadrature
{ /* AB 相编码器读取 */
public:
    template <typename PinArray>
    // 初始化 Stm32Quadrature 实例
    // config：本模块使用的配置
    // status：供调用方读取或更新的运行状态
    // array：数组
    // array_size：数组大小
    // hw_config：硬件配置
    Stm32Quadrature(const Quadrature::Config &config, aux::Quadrature::Status *status, const PinArray &array, size_t array_size,
                    const AuxHardwareConfig &hw_config)
        : config_(config)
        , status_(status)
    {
        aux::AuxPinConfig pina = {}; // A 路引脚
        aux::Pin::Mode pina_mode = {}; // A 路引脚模式
        aux::AuxPinConfig pinb = {}; // B 路引脚
        aux::Pin::Mode pinb_mode = {}; // B 路引脚模式

        // 当前遍历位置的索引
        for (size_t i = 0; i < array_size; i++) {
            const auto &pin = array[i]; // 当前配置或访问的硬件引脚

            /* 软/硬中断解码：寻找配置为 AB 相编码器的引脚 */
            if (pin.mode != aux::Pin::Mode::kQuadratureSoftware && pin.mode != aux::Pin::Mode::kQuadratureHardware) {
                continue;
            }

            // 当前引脚
            const auto this_pin = [&]() {
                // 当前配置或访问的硬件引脚
                for (const auto &pin : hw_config.pins) {
                    if (pin.number == static_cast<int>(i)) {
                        return pin;
                    }
                }
                return aux::AuxPinConfig();
            }();
            if (this_pin.mbed == NC) {
                continue;
            }

            if (pina.mbed == NC) {
                pina = this_pin;
                pina_mode = pin.mode;
            } else if (pinb.mbed == NC) {
                pinb = this_pin;
                pinb_mode = pin.mode;
            } else {
                error_ = aux::AuxError::kQuadPinError;
                return;
            }
        }
        // If we have a mix of hardware and software, trigger an error.
        if (pinb.mbed == NC || pina_mode != pinb_mode) {
            error_ = aux::AuxError::kQuadPinError;
            return;
        }

        if (pina_mode == aux::Pin::Mode::kQuadratureSoftware) { /* 软件解码模式 */
            a_ = Stm32GpioInterruptIn::Make(pina.mbed, &Stm32Quadrature::ISR_CallbackDelegate, /* 当 A 或 B 任意一个引脚发生变化，就调用回调 */
                                            reinterpret_cast<uint32_t>(this));
            if (!a_) {
                error_ = aux::AuxError::kQuadPinError;
                return;
            }
            b_ = Stm32GpioInterruptIn::Make(pinb.mbed, &Stm32Quadrature::ISR_CallbackDelegate, reinterpret_cast<uint32_t>(this));
            if (!b_) {
                error_ = aux::AuxError::kQuadPinError;
                return;
            }
        } else if (pina_mode == aux::Pin::Mode::kQuadratureHardware) {
            // Check to see if the two pins are on the same timer.
            if (pina.timer != pinb.timer || pina.timer == nullptr) {
                // Either they aren't on the same timer, or they aren't
                // capable of hardware quadrature at all.
                error_ = aux::AuxError::kQuadPinError;
                return;
            }

            a_in_.emplace(pina.mbed);
            b_in_.emplace(pinb.mbed);

            const auto pina_alt = FindTimerAlt(pina.mbed, pina.timer); // A 路引脚复用功能
            const auto pinb_alt = FindTimerAlt(pinb.mbed, pinb.timer); // B 路引脚复用功能

            // Set the alternate function for each pin.
            pinmap_pinout(pina_alt, PinMap_PWM);
            pinmap_pinout(pinb_alt, PinMap_PWM);

            // Configure our timer.
            hwtimer_ = pina.timer;

            hwtimer_->CR1 = 0;

            hwtimer_->PSC = 0; // no prescaler
            hwtimer_->ARR = 0xffff;
            hwtimer_->SMCR = (0x03 << TIM_SMCR_SMS_Pos); /* 配置定时器 Encoder Mode 3s */
            hwtimer_->CCMR1 = (1 << TIM_CCMR1_CC1S_Pos) | // CC1 is from tim_ic1
                              (1 << TIM_CCMR1_CC2S_Pos); // CC2 is from tim_ic2
            hwtimer_->CCER = TIM_CCER_CC1E | // Enable capture channel 1
                             TIM_CCER_CC2E; // Enable capture channel 2

            hwtimer_->EGR = 1;
            hwtimer_->CR1 = (TIM_CR1_CEN);
            old_timer_cnt_ = hwtimer_->CNT;
        }

        status_->active = true;
    }

    // 记录本次操作的错误状态
    aux::AuxError error()
    {
        return error_;
    }

    /* 读取硬件计数 */
    // 在中断上下文更新本模块的运行状态
    // status：供调用方读取或更新的运行状态
    void ISR_Update(aux::Quadrature::Status *status) MOTEUS_CCM_ATTRIBUTE
    {
        if (!hwtimer_) {
            return;
        }

        status_->pins = (a_in_->read() ? 1 : 0) | (b_in_->read() ? 2 : 0);

        const uint32_t new_cnt = hwtimer_->CNT; // 新计数值
        // 差值
        const int16_t delta = static_cast<int16_t>(static_cast<uint16_t>((new_cnt - old_timer_cnt_) & 0xffff));

        old_timer_cnt_ = new_cnt;

        // 新数值
        const uint32_t new_value = static_cast<uint32_t>(status_->value) + delta + config_.cpr;
        status->value = new_value % config_.cpr;
        status->error = 0;
        return;
    }

    // 将底层中断回调转发给对应实例
    // my_this：my 当前
    static void ISR_CallbackDelegate(uint32_t my_this) MOTEUS_CCM_ATTRIBUTE
    {
        reinterpret_cast<Stm32Quadrature *>(my_this)->ISR_Callback();
    }

    /* 软件解码回调:正交编码器状态机查表解码方法 */
    // 在中断上下文中响应输入引脚的变化
    void ISR_Callback() MOTEUS_CCM_ATTRIBUTE
    {
        static constexpr int8_t kQuadUpdate[] = {
            /* 判断计数增加、减少还是不变 */
            0, // 00 00 => 0
            1, // 00 01 => 1
            -1, // 00 10 => -1
            0, // 00 11 => ?
            -1, // 01 00 => -1
            0, // 01 01 => 0
            0, // 01 10 => ?
            1, // 01 11 => 1
            1, // 10 00 => 1
            0, // 10 01 => ?
            0, // 10 10 => 0
            -1, // 10 11 => -1
            0, // 11 00 => ?
            -1, // 11 01 => -1
            1, // 11 10 => 1
            0, // 11 11 => 0
        };
        static constexpr int8_t kQuadError[] = {
            /* 判断是否发生非法状态跳变 */
            0, // 00 00 => 0
            0, // 00 01 => 1
            0, // 00 10 => -1
            1, // 00 11 => ?
            0, // 01 00 => -1
            0, // 01 01 => 0
            1, // 01 10 => ?
            0, // 01 11 => 1
            0, // 10 00 => 1
            1, // 10 01 => ?
            0, // 10 10 => 0
            0, // 10 11 => -1
            1, // 11 00 => ?
            0, // 11 01 => -1
            0, // 11 10 => 1
            0, // 11 11 => 0
        };
        const auto old_pins = status_->pins; // 更新前的引脚
        status_->pins = ((a_->read() ? 1 : 0) | (b_->read() ? 2 : 0));
        const uint8_t update = (old_pins << 2) | status_->pins; // 更新
        // 新数值
        const uint32_t new_value = static_cast<uint32_t>(status_->value) + kQuadUpdate[update] + config_.cpr;
        status_->value = new_value % config_.cpr;
        status_->error += kQuadError[update];
    }

    // 返回硬件定时器
    TIM_TypeDef *hwtimer() const
    {
        return hwtimer_;
    }

private:
    const Quadrature::Config config_; // 本实例保留的运行配置
    Quadrature::Status *const status_; // 供模块维护和上报的状态
    aux::AuxError error_ = aux::AuxError::kNone; // 记录本次操作的错误状态
    std::optional<Stm32GpioInterruptIn> a_; // 正交编码器 A 相中断输入
    std::optional<Stm32GpioInterruptIn> b_; // 正交编码器 B 相中断输入

    std::optional<DigitalIn> a_in_; // 正交编码器 A 相的数字输入
    std::optional<DigitalIn> b_in_; // 正交编码器 B 相的数字输入

    uint32_t old_timer_cnt_ = 0; // 更新前的定时器计数值

    TIM_TypeDef *hwtimer_ = nullptr; // 硬件定时器
};

class Stm32Index
{ /* Z 相索引信号读取 */
public:
    template <typename PinArray>
    // 初始化 Stm32Index 实例
    // config：本模块使用的配置
    // array：数组
    // array_size：数组大小
    // hw_config：硬件配置
    Stm32Index(const Index::Config &config, const PinArray &array, size_t array_size, const AuxHardwareConfig &hw_config)
        : invert_(config.invert)
    {
        // 当前遍历位置的索引
        for (size_t i = 0; i < array_size; i++) {
            const auto &cfg = array[i]; // 配置
            if (cfg.mode == Pin::Mode::kIndex) {
                if (index_) {
                    error_ = aux::AuxError::kIndexPinError;
                    return;
                }
                // mbed 对应的数据
                const auto mbed = [&]() {
                    // 当前配置或访问的硬件引脚
                    for (const auto &pin : hw_config.pins) {
                        if (pin.number == static_cast<int>(i)) {
                            return pin.mbed;
                        }
                    }
                    return NC;
                }();
                if (mbed == NC) {
                    continue;
                }
                index_.emplace(mbed, MbedMapPull(cfg.pull));
                index_isr_ = Stm32GpioInterruptIn::Make(mbed, &Stm32Index::ISR_CallbackDelegate, reinterpret_cast<uint32_t>(this));
                if (!index_isr_) {
                    error_ = aux::AuxError::kIndexPinError;
                    return;
                }
            }
        }
        if (!index_) {
            error_ = aux::AuxError::kIndexPinError;
            return;
        }
    }

    // 在中断上下文更新本模块的运行状态
    // status：供调用方读取或更新的运行状态
    void ISR_Update(aux::Index::Status *status) MOTEUS_CCM_ATTRIBUTE
    {
        if (error_ != aux::AuxError::kNone) {
            return;
        }

        const bool old_raw = status->raw; // 上一采样周期的原始编码器读数
        const bool observed = observed_.exchange(false); // 观测值
        status->raw = observed || (invert_ ^ index_isr_->read());
        status->value = status->raw && !old_raw;
        status->active = true;
    }

    // 记录本次操作的错误状态
    aux::AuxError error()
    {
        return error_;
    }

    /* 当 Z 相出现有效高电平时，中断回调执行 */
    // 在中断上下文中响应输入引脚的变化
    void ISR_Callback() MOTEUS_CCM_ATTRIBUTE
    {
        // The principle here is that we capture any high readings in the
        // ISR so that the minimum pulse width we can read is determined
        // by the ISR latency, not by the control period.
        if (invert_ ^ index_isr_->read()) {
            observed_.store(true);
        }
    }

    // 将底层中断回调转发给对应实例
    // my_this：my 当前
    static void ISR_CallbackDelegate(uint32_t my_this) MOTEUS_CCM_ATTRIBUTE
    {
        reinterpret_cast<Stm32Index *>(my_this)->ISR_Callback();
    }

private:
    bool invert_ = false; // 反向
    aux::AuxError error_ = aux::AuxError::kNone; // 记录本次操作的错误状态
    std::atomic<bool> observed_{false}; // 观测值
    std::optional<Stm32GpioInterruptIn> index_isr_; // 索引中断
    std::optional<DigitalIn> index_; // 索引
};

/// Measures the period (and optionally duty cycle) of an input PWM signal
/// using GPIO interrupts and system timestamps.
class Stm32PwmInput
{ /* GPIO的 PWM 输入测量 */
public:
    // ~3000 at 30kHz = ~100ms timeout for stale detection
    static constexpr uint16_t kStaleThreshold = 3000; // 过期阈值

    // 初始化 Stm32PwmInput 实例
    // pin：当前配置或访问的硬件引脚
    // pull：上下拉
    // timer：提供时基的定时器
    Stm32PwmInput(PinName pin, Pin::Pull pull, moteus::MillisecondTimer *timer)
        : timer_(timer)
    {
        // Stm32GpioInterruptIn configures the pin as input but with no pull.
        // We need to apply the pull configuration separately.
        isr_ = Stm32GpioInterruptIn::Make(pin, &Stm32PwmInput::ISR_CallbackDelegate, reinterpret_cast<uint32_t>(this));
        if (!isr_) {
            error_ = AuxError::kPwmPinError;
            return;
        }
        // Apply the pull configuration after the interrupt is set up.
        pin_mode(pin, MbedMapPull(pull));
    }

    // 记录本次操作的错误状态
    AuxError error() const
    {
        return error_;
    }

    // 在中断上下文更新本模块的运行状态
    // status：供调用方读取或更新的运行状态
    void ISR_Update(PwmInput::Status *status) MOTEUS_CCM_ATTRIBUTE
    {
        if (error_ != AuxError::kNone) {
            return;
        }

        const uint16_t last_rising = last_rising_us_.load(); // 最近捕获的上升沿时间戳
        const uint16_t prev_rising = prev_rising_us_.load(); // 前一个上升沿的时间戳，用于计算输入周期
        const uint16_t pulse_width = last_pulse_width_us_.load(); // 捕获到的高电平持续时间

        if (last_rising != last_rising_seen_) {
            // New edge detected
            last_rising_seen_ = last_rising;
            stale_count_ = 0;

            // Unsigned subtraction handles 16-bit wrap correctly
            status->period_us = static_cast<uint16_t>(last_rising - prev_rising); /* 脉宽 */
            status->pulse_width_us = pulse_width; /* 高电平占空比 */
            status->nonce++;
        } else {
            // No new edge
            if (stale_count_ < kStaleThreshold) {
                stale_count_++;
            } else {
                // Signal is stale/stopped
                status->period_us = 0;
                status->pulse_width_us = 0;
            }
        }
        status->active = true;
    }

    // 将底层中断回调转发给对应实例
    // my_this：my 当前
    static void ISR_CallbackDelegate(uint32_t my_this) MOTEUS_CCM_ATTRIBUTE
    {
        reinterpret_cast<Stm32PwmInput *>(my_this)->ISR_Callback();
    }

    // 在中断上下文中响应输入引脚的变化
    void ISR_Callback() MOTEUS_CCM_ATTRIBUTE
    {
        const bool pin_high = isr_->read(); // 引脚高
        const uint16_t now = static_cast<uint16_t>(timer_->read_us()); // 当前时刻

        if (pin_high) {
            // Rising edge
            prev_rising_us_.store(last_rising_us_.load());
            last_rising_us_.store(now);
        } else {
            // Falling edge - compute pulse width now while we know which
            // rising edge this corresponds to
            last_pulse_width_us_.store(static_cast<uint16_t>(now - last_rising_us_.load()));
        }
    }

private:
    moteus::MillisecondTimer *const timer_; // 提供计时服务的定时器
    AuxError error_ = AuxError::kNone; // 记录本次操作的错误状态
    std::optional<Stm32GpioInterruptIn> isr_; // 中断处理状态

    std::atomic<uint16_t> last_rising_us_{0}; // 最近一次上升沿的微秒时间戳
    std::atomic<uint16_t> prev_rising_us_{0}; // 上一次用于计算周期的上升沿时间戳
    std::atomic<uint16_t> last_pulse_width_us_{0}; // 最近测得的脉冲宽度，单位为微秒

    // For stale detection (non-atomic, only accessed in ISR_Update)
    uint16_t last_rising_seen_ = 0; // 上一次更新已处理的上升沿时间戳，用来识别新边沿
    uint16_t stale_count_ = 0; // 过期计数
};

/// This manages a single STM32 timer for PWM purposes, which may have
/// one or more pins operating on it at a time.
class Stm32PwmTimer
{ /* PWM 定时器配置 */
public:
    // 初始化 Stm32PwmTimer 实例
    // timer：提供时基的定时器
    // period_us：一个周期的微秒数
    Stm32PwmTimer(TIM_TypeDef *timer, int period_us)
        : hwtimer_(timer)
    {
        // Configure the prescaler to get maximum resolution within the
        // desired period.
        /* 计算定时器计数周期 */
        // 计时节拍每周期
        const auto ticks_per_period = static_cast<int64_t>(HAL_RCC_GetPCLK1Freq() * 2) * period_us / 1000000;
        const auto prescale_ratio = ticks_per_period / 65536 + 1; // 预分频比值

        hwtimer_->CR1 = 0;

        hwtimer_->PSC = prescale_ratio - 1;
        hwtimer_->ARR = ticks_per_period / prescale_ratio;
        counts_per_cycle_ = hwtimer_->ARR;

        hwtimer_->SMCR = 0;
        hwtimer_->CCMR1 = 0;
        hwtimer_->CCMR2 = 0;
        hwtimer_->CCER = 0;
        hwtimer_->EGR = 0;
    }

    // 启动 Stm32PwmTimer 的运行
    void Start()
    {
        hwtimer_->CR1 = (TIM_CR1_CEN);
    }

    // 停止 Stm32PwmTimer 的运行
    void Stop()
    {
        hwtimer_->CR1 = 0;
    }

    // 返回硬件定时器
    TIM_TypeDef *hwtimer() const
    {
        return hwtimer_;
    }

    // 返回计数每周期
    uint32_t counts_per_cycle() const
    {
        return counts_per_cycle_;
    }

private:
    TIM_TypeDef *const hwtimer_; // 硬件定时器
    uint32_t counts_per_cycle_ = 0; // 计数每周期
};

/// This keeps track of all timers currently active on a given aux
/// port that are used for PWM purposes.
class Stm32PwmTimerSet
{ /* 管理多个 PWM 定时器 */
public:
    // 初始化或复位 Stm32PwmTimerSet 的内部状态
    void reset()
    {
        // 条目
        for (auto &item : timers_) {
            if (!!item) {
                item->Stop();
            }
            item.reset();
        }
    }

    // 获取当前保存的值
    // timer：提供时基的定时器
    // period_us：一个周期的微秒数
    Stm32PwmTimer *get(TIM_TypeDef *timer, int period_us)
    {
        // 条目
        for (auto &item : timers_) {
            if (!!item && item->hwtimer() == timer) {
                return &*item;
            } else if (!item) {
                item.emplace(timer, period_us);
                return &*item;
            }
        }
        MJ_ASSERT(false);
        return nullptr;
    }

    // 启动 Stm32PwmTimerSet 的运行
    void Start()
    {
        // 条目
        for (auto &item : timers_) {
            if (!!item) {
                item->Start();
            }
        }
    }

private:
    std::array<std::optional<Stm32PwmTimer>, 2> timers_; // 定时器
};

/// This manages a single PWM pin.  Before construction, it assumes
/// that the only thing that has happened since the Stm32PwmTimer was
/// constructed is that other instances of non-conflicting Stm32Pwm
/// pins have been created.
class Stm32Pwm
{ /* PWM 输出控制 */
public:
    // 初始化 Stm32Pwm 实例
    // pin：当前配置或访问的硬件引脚
    // timer：提供时基的定时器
    Stm32Pwm(PinName pin, const Stm32PwmTimer *timer)
        : counts_per_cycle_(timer->counts_per_cycle())
    {

        const auto pin_alt = FindTimerAlt(pin, timer->hwtimer()); // 引脚复用功能

        pinmap_pinout(pin_alt, PinMap_PWM);

        const auto hwtimer = timer->hwtimer(); // 硬件定时器

        // Figure out which TIM_CHx we are
        const auto function = pinmap_function(pin_alt, PinMap_PWM); // 功能
        const auto channel = STM_PIN_CHANNEL(function); // 通道

        // 输出比较模式
        const auto output_compare_mode = 6; // PWM mode 1

        // Channels 2 and 4 are shifted in their ccmr register.
        // 定时器捕获比较模式寄存器
        const auto ccmr = (output_compare_mode << TIM_CCMR1_OC1M_Pos) << (((channel % 2) == 0) ? 8 : 0);

        if (channel == 1 || channel == 2) {
            hwtimer->CCMR1 |= ccmr;
        } else if (channel == 3 || channel == 4) {
            hwtimer->CCMR2 |= ccmr;
        }

        // Configure the output enable for the output comparator.
        hwtimer->CCER |= (1 << ((channel - 1) * 4));

        ocr_ = [&]() {
            switch (channel) {
            case 1: {
                return &hwtimer->CCR1;
            }
            case 2: {
                return &hwtimer->CCR2;
            }
            case 3: {
                return &hwtimer->CCR3;
            }
            case 4: {
                return &hwtimer->CCR4;
            }
            }
            MJ_ASSERT(false);
            return &hwtimer->CCR1;
        }();
    }

    // value：处理中的数值
    void write(float value)
    { /* 设置PWM占空比 */
        // For now, this is formulated as "truncate", so you have to have
        // exactly 1.0 as an output to get continuously on, whereas there
        // is a small range of values that give completely off.
        // 整数数值
        const uint16_t int_value = std::max(0, std::min(65535, static_cast<int>(value * (counts_per_cycle_ + 1))));
        *ocr_ = int_value;
    }

    const uint32_t counts_per_cycle_; // 计数每周期
    volatile uint32_t *ocr_ = nullptr; // 指向用于调整占空比的输出比较寄存器
};

enum RequireCs {
    kRequireCs,
    kDoNotRequireCs,
};

/* 查找可用 SPI 硬件资源 */
template <typename PinArray>
// 查找 SPI 选项
// pin_array：引脚数组
// array_size：数组大小
// hw_config：硬件配置
// require_cs：要求片选
std::optional<SpiPinOption> FindSpiOption(const PinArray &pin_array, size_t array_size, const AuxHardwareConfig &hw_config, RequireCs require_cs)
{
    SpiPinOption result; // 保存本次运算的结果

    /*
      1、是否配置了 SPI 引脚。
      2、SPI 引脚是否属于同一个 SPI 外设。
      3、是否找到了 SCK。
      4、是否找到了 MOSI。
      5、是否找到了 MISO。
      6、是否满足片选 CS 的要求
   */
    // Figure out if appropriate pins are configured.
    int cs_count = 0; // 片选计数
    // 当前遍历位置的索引
    for (size_t i = 0; i < array_size; i++) {
        const auto &cfg = pin_array[i]; // 配置
        if (cfg.mode == Pin::Mode::kSpiCs) {
            cs_count++;
            result.cs = [&]() {
                // 当前配置或访问的硬件引脚
                for (const auto &pin : hw_config.pins) {
                    if (pin.number == static_cast<int>(i)) {
                        return pin.mbed;
                    }
                }
                return NC;
            }();
        } else if (cfg.mode == Pin::Mode::kSpi || (require_cs == kDoNotRequireCs && cfg.mode == Pin::Mode::kNC)) {
            bool found = false; // 已找到
            // 当前配置或访问的硬件引脚
            for (const auto &pin : hw_config.pins) {
                if (pin.number != static_cast<int>(i)) {
                    continue;
                }
                if (pin.spi == nullptr) {
                    continue;
                }

                // This SPI peripheral isn't the one we're already aiming to
                // use.
                if (result.spi && result.spi != pin.spi) {
                    return {};
                }
                result.spi = pin.spi;

                const auto int_spi = reinterpret_cast<uint32_t>(result.spi); // 整数 SPI

                // 复用功能
                for (uint32_t alt : {0, 0x100, 0x200, 0x300, 0x400}) {
                    const PinName mbed_pin = static_cast<PinName>(pin.mbed | alt); // mbed 引脚
                    // Figure out which thing it should be for.
                    if (pinmap_find_peripheral(mbed_pin, PinMap_SPI_MOSI) == int_spi) {
                        result.mosi = mbed_pin;
                        found = true;
                        break;
                    } else if (pinmap_find_peripheral(mbed_pin, PinMap_SPI_MISO) == int_spi) {
                        result.miso = mbed_pin;
                        found = true;
                        break;
                    } else if (pinmap_find_peripheral(pin.mbed, PinMap_SPI_SCLK) == int_spi) {
                        result.sck = mbed_pin;
                        found = true;
                        break;
                    } else {
                        // Just keep looking.
                    }
                }
                if (found) {
                    break;
                }
            }
            if (cfg.mode == Pin::Mode::kSpi && !found) {
                return {};
            }
        }
    }

    if (require_cs == kRequireCs && result.cs == NC) {
        return {};
    }
    if (result.miso != NC && result.mosi != NC && result.sck != NC) {
        return result;
    }
    return {};
}

/* 	查找可用 UART 硬件资源 */
template <typename PinArray>
// 查找 UART 选项
// pin_array：引脚数组
// array_size：数组大小
// hw_config：硬件配置
std::optional<UartPinOption> FindUartOption(const PinArray &pin_array, size_t array_size, const AuxHardwareConfig &hw_config)
{
    UartPinOption result; // 保存本次运算的结果

    /*
      TX 和 RX 都存在。
      TX、RX 属于同一个 USART。
      不能出现重复的 TX 或 RX
   */
    // 当前遍历位置的索引
    for (size_t i = 0; i < array_size; i++) {
        const auto &cfg = pin_array[i]; // 配置
        if (cfg.mode == Pin::Mode::kUart) {
            // 当前配置或访问的硬件引脚
            const auto *pin = [&]() {
                // 当前配置或访问的硬件引脚
                for (const auto &pin : hw_config.pins) {
                    if (pin.number != static_cast<int>(i)) {
                        continue;
                    }
                    if (pin.uart) {
                        return &pin;
                    }
                }
                return static_cast<const AuxPinConfig *>(nullptr);
            }();
            if (pin == nullptr) {
                return {};
            }

            if (result.uart && result.uart != pin->uart) {
                return {};
            }

            if (result.uart == nullptr) {
                result.uart = pin->uart;
            }

            const auto int_uart = reinterpret_cast<uint32_t>(result.uart); // 整数 UART

            // 复用功能
            for (const auto alt : {0, 0x100, 0x200, 0x300, 0x400}) {
                const auto mbed_pin = static_cast<PinName>(pin->mbed | alt); // mbed 引脚
                if (pinmap_find_peripheral(mbed_pin, PinMap_UART_TX) == int_uart) {
                    if (result.tx != NC) {
                        return {};
                    }
                    result.tx = mbed_pin;
                    break;
                } else if (pinmap_find_peripheral(mbed_pin, PinMap_UART_RX) == int_uart) {
                    if (result.rx != NC) {
                        return {};
                    }

                    result.rx = pin->mbed;
                    break;
                }
            }
        }
    }

    if (result.uart && result.tx != NC && result.rx != NC) {
        return result;
    }

    return {};
}

} // namespace aux
} // namespace moteus
