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

#include <algorithm>
#include <cstdint>

namespace moteus
{

struct TimingResult {
    // Non-zero implies the remaining values are unusable.
    int error = 0; // 记录本次操作的错误状态

    int prescaler = 0; // 时钟预分频设置
    int scldel = 0; // SCLDEL 字段，用于设定数据建立时间
    int sdadel = 0; // SDADEL 字段，用于设定数据保持时间
    int sclh = 0; // 设定 SCL 高电平持续时间的计数值
    int scll = 0; // 设定 SCL 低电平持续时间的计数值

    int digital_noise_filter = 0; // 数字噪声滤波

    uint32_t timingr = 0; // 组合各时序字段后要写入 TIMINGR 的值
};

enum class I2cMode {
    kStandard,
    kFast,
    kFastPlus,
};

enum class AnalogFilter {
    kOff,
    kOn,
};

struct TimingInput {
    int peripheral_hz = 64000000; // 外设，单位为赫兹
    int i2c_hz = 100000; // I2C 总线时钟频率，单位为赫兹
    I2cMode i2c_mode = I2cMode::kStandard; // i2c 模式
    AnalogFilter analog_filter = AnalogFilter::kOff; // 模拟滤波
    int rise_time_ns = 100; // 温升时间，单位为纳秒
    int fall_time_ns = 10; // 下降沿时间，单位为纳秒
};

namespace detail
{
// 判断给定分频设置能否满足 I2C 时序
// i：外设时钟、总线频率及滤波时序约束
// prescaler：时钟预分频设置
inline TimingResult TryTimingWithPrescaler(const TimingInput &i, int prescaler)
{
    TimingResult result; // 保存本分频方案计算出的寄存器字段及实际总线频率
    result.prescaler = prescaler;
    // I2C 外设输入时钟的周期，单位为皮秒
    const int64_t t_i2cclk_ps = 1000000000000ll / static_cast<int64_t>(i.peripheral_hz);
    // 分频后供时序寄存器使用的计数周期，单位为皮秒
    const int64_t t_presc_ps = t_i2cclk_ps * (prescaler + 1);

    // constexpr int64_t max_input_filter_ps = 50;
    // SCL 最小低，单位为皮秒
    const int64_t scl_min_low_ps = [&]() {
        switch (i.i2c_mode) {
        case I2cMode::kStandard:
            return 4700000;
        case I2cMode::kFast:
            return 1300000;
        case I2cMode::kFastPlus:
            return 500000;
        }
        return 0;
    }();
    // SCL 最小高，单位为皮秒
    const int64_t scl_min_high_ps = [&]() {
        switch (i.i2c_mode) {
        case I2cMode::kStandard:
            return 4000000;
        case I2cMode::kFast:
            return 600000;
        case I2cMode::kFastPlus:
            return 260000;
        }
        return 0;
    }();
    // 数据最小保持，单位为皮秒
    const int64_t data_min_hold_ps = [&]() {
        switch (i.i2c_mode) {
        // The NXP I2C doc says 0, but then in the footnote says it
        // needs to be at least 300ns.
        case I2cMode::kStandard:
            return 300000;
        // The NXP I2C doc lists 0 for both fast and fast+.  One
        // device, an AS5048, lists 10ns.  We'll go with 10ns.
        case I2cMode::kFast:
            return 10000;
        case I2cMode::kFastPlus:
            return 10000;
        }
        return 0;
    }();
    // 数据最小设置，单位为皮秒
    const int64_t data_min_setup_ps = [&]() {
        switch (i.i2c_mode) {
        case I2cMode::kStandard:
            return 250000;
        case I2cMode::kFast:
            return 100000;
        case I2cMode::kFastPlus:
            return 50000;
        }
        return 0;
    }();
    // These values are the tVD;DAT maximums from the RM0440 section
    // 41.4.5 body text.  The text notes that the hold time need only be
    // met if the device does not stretch SCL.  Since we always stretch,
    // this is a sanity bound rather than a hard requirement.
    // 数据最大保持，单位为皮秒
    const int64_t data_max_hold_ps = [&]() {
        switch (i.i2c_mode) {
        case I2cMode::kStandard:
            return 3450000;
        case I2cMode::kFast:
            return 900000;
        case I2cMode::kFastPlus:
            return 450000;
        }
        return 0;
    }();

    // The I2C analog filter delay, from the STM32G474 datasheet
    // section 5.3.27, Table 88.  Per RM0440 section 41.4.5, the tAF
    // terms apply to the SDADEL constraints only when the analog
    // filter is enabled.
    // 模拟滤波最小，单位为皮秒
    const int64_t analog_filter_min_ps = (i.analog_filter == AnalogFilter::kOn) ? 50000 : 0;
    // 模拟滤波最大，单位为皮秒
    const int64_t analog_filter_max_ps = (i.analog_filter == AnalogFilter::kOn) ? 90000 : 0;

    // 当前总线模式支持的最高时钟频率，单位为赫兹
    const int64_t i2c_max_hz = [&]() {
        switch (i.i2c_mode) {
        case I2cMode::kStandard:
            return 100000;
        case I2cMode::kFast:
            return 400000;
        case I2cMode::kFastPlus:
            return 1000000;
        }
        return 1000000;
    }();
    // 实际 i2c，单位为赫兹
    const int64_t actual_i2c_hz = std::max<int64_t>(1ll, std::min<int64_t>(i.i2c_hz, i2c_max_hz));
    const int64_t total_cycle_ps = 1000000000000ll / actual_i2c_hz; // 总周期，单位为皮秒

    // 目标 SCL 低，单位为皮秒
    const int64_t desired_scl_low_ps = total_cycle_ps * [&]() {
        switch (i.i2c_mode) {
        case I2cMode::kStandard:
            return 54ll;
        case I2cMode::kFast:
            return 68ll;
        case I2cMode::kFastPlus:
            return 67ll;
        }
        return 0ll;
    }() / 100ll;

    result.scll = std::max(scl_min_low_ps, desired_scl_low_ps) / t_presc_ps;
    if (result.scll > 255) {
        // We can't achieve our rate with this prescaler.
        result.error = 2;
        return result;
    }

    // 此分频方案实际产生的 SCL 低电平时间，单位为皮秒
    const int64_t actual_scl_low_ps = (result.scll + 1) * t_presc_ps;

    // 目标 SCL 高，单位为皮秒
    const int64_t desired_scl_high_ps = total_cycle_ps - actual_scl_low_ps;
    result.sclh = std::max(scl_min_high_ps, desired_scl_high_ps) / t_presc_ps;
    if (result.sclh > 255) {
        result.error = 3;
        return result;
    }

    // const int64_t actual_scl_high_ps = (result.sclh + 1) * t_presc_ps;

    // Per RM0440 section 41.4.5: tSDADEL = SDADEL * tPRESC + tI2CCLK.
    // Unlike SCLL / SCLH / SCLDEL, there is no "+1" on the SDADEL
    // multiplier, so floor division here would underspecify the hold
    // time.  Use a ceiling, and credit the +tI2CCLK term the hardware
    // adds for free.  When enabled, the analog filter delays the
    // internally observed SCL falling edge by at least tAF(min), which
    // extends the effective hold time by the same amount.
    // sdadel 最小，单位为皮秒
    const int64_t sdadel_min_ps = std::max<int64_t>(0, data_min_hold_ps - analog_filter_min_ps - t_i2cclk_ps);
    result.sdadel = static_cast<int>((sdadel_min_ps + t_presc_ps - 1) / t_presc_ps);
    if (result.sdadel > 15) {
        result.error = 4;
        return result;
    }

    // Per RM0440 section 41.4.5: SDADEL <= {tHD;DAT(max) - tAF(max) -
    // [(DNF+4) x tI2CCLK]} / {(PRESC+1) x tI2CCLK}.
    // sdadel 最大，单位为皮秒
    const int64_t sdadel_max_ps = data_max_hold_ps - analog_filter_max_ps - 4 * t_i2cclk_ps;
    if (result.sdadel * t_presc_ps > sdadel_max_ps) {
        result.error = 6;
        return result;
    }

    result.scldel = data_min_setup_ps / t_presc_ps;
    if (result.scldel > 15) {
        result.error = 5;
        return result;
    }

    result.timingr = (result.scll << 0) | (result.sclh << 8) | (result.sdadel << 16) | (result.scldel << 20) | (result.prescaler << 28) | 0;

    return result;
}
} // namespace detail

// 根据总线速率及建立、保持时间计算 I2C 定时寄存器配置
// i：外设时钟、总线频率及滤波时序约束
inline TimingResult CalculateI2cTiming(const TimingInput &i)
{
    // We try to calculate things with progressively higher prescalers
    // until we find one that works.
    // 时钟预分频设置
    for (int prescaler = 0; prescaler < 16; prescaler++) {
        // 保存本分频方案计算出的寄存器字段及实际总线频率
        const auto result = detail::TryTimingWithPrescaler(i, prescaler);
        if (result.error) {
            continue;
        }

        return result;
    }

    // No solution was possible with any prescaler.
    TimingResult result; // 保存本分频方案计算出的寄存器字段及实际总线频率
    result.error = 1;
    return result;
}

} // namespace moteus
