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
#include <cmath>
#include <cstdint>
#include <utility>

#include "mjlib/base/assert.h"

#include "fw/bldc_servo_position.h"
#include "fw/bldc_servo_structs.h"
#include "fw/ccm.h"
#include "fw/error.h"
#include "fw/fet_thermal_model.h"
#include "fw/foc.h"
#include "fw/math.h"
#include "fw/motor_position.h"
#include "fw/pid.h"
#include "fw/simple_pi.h"
#include "fw/torque_model.h"

namespace moteus
{

/// A simple first-order exponential low-pass filter.
class ExponentialFilter
{
public:
    // 初始化 ExponentialFilter 实例
    ExponentialFilter() {}

    /// cutoff_hz - The rough bandwidth of the filter.  The actually 3dB
    ///   cutoff frequency will be cutoff_hz / (2*pi).
    // 一阶指数低通滤波
    // rate_hz：更新频率，单位为赫兹
    // cutoff_hz：滤波系数所用的频率参数，实际截止频率约为其除以 2π
    ExponentialFilter(float rate_hz, float cutoff_hz)
        : alpha_(cutoff_hz / rate_hz)
        , one_minus_alpha_(1.0f - alpha_)
    {
    }

    // 用输入样本更新滤波输出，首次有效采样直接初始化输出
    // input：输入
    // filtered：保存滤波结果，下一次采样时用作上一周期的输出
    void operator()(float input, float *filtered)
    {
        if (!std::isfinite(*filtered)) {
            *filtered = input;
        } else {
            *filtered = alpha_ * input + one_minus_alpha_ * *filtered;
        }
    }

private:
    float alpha_ = 1.0f; // 低通滤波器中新采样的权重
    float one_minus_alpha_ = 0.0f; // 低通滤波器中上一输出的权重
};

// 将输入钳位到给定范围
// a：待限制到上下界之间的输入值
// min：允许范围的下界
// max：允许范围的上界
inline float Limit(float a, float min, float max) MOTEUS_CCM_ATTRIBUTE;

// 将输入钳位到给定范围
// a：待限制到上下界之间的输入值
// min：允许范围的下界
// max：允许范围的上界
inline float Limit(float a, float min, float max)
{
    if (a < min) {
        return min;
    }
    if (a > max) {
        return max;
    }
    return a;
}

// 返回限幅结果及对应的限制原因
// a：待限制到上下界之间的输入值
// min：允许范围的下界
// max：允许范围的上界
// code_limit：触发限幅时使用的原因码
// code_nolimit：输入在允许范围内时保留的原因码
inline std::pair<float, errc> LimitCode(float a, float min, float max, errc code_limit, errc code_nolimit) MOTEUS_CCM_ATTRIBUTE;

// 返回限幅结果及对应的限制原因
// a：待限制到上下界之间的输入值
// min：允许范围的下界
// max：允许范围的上界
// code_limit：触发限幅时使用的原因码
// code_nolimit：输入在允许范围内时保留的原因码
inline std::pair<float, errc> LimitCode(float a, float min, float max, errc code_limit, errc code_nolimit)
{
    if (a < min) {
        return {min, code_limit};
    }
    if (a > max) {
        return {max, code_limit};
    }
    return {a, code_nolimit};
}

// 将开区间内的值置零，用作死区处理
// value：处理中的数值
// lower：允许区间的下界
// upper：允许区间的上界
inline float Threshold(float value, float lower, float upper) MOTEUS_CCM_ATTRIBUTE;

// 将开区间内的值置零，用作死区处理
// value：处理中的数值
// lower：允许区间的下界
// upper：允许区间的上界
inline float Threshold(float value, float lower, float upper)
{
    if (value > lower && value < upper) {
        return 0.0f;
    }
    return value;
}

// 根据两端点进行线性插值
// x：需要插值的横坐标
// xl：插值区间左端点的横坐标
// xh：插值区间右端点的横坐标
// vl：左端点对应的输出值
// vh：右端点对应的输出值
inline float Interpolate(float x, float xl, float xh, float vl, float vh) MOTEUS_CCM_ATTRIBUTE;

// 根据两端点进行线性插值
// x：需要插值的横坐标
// xl：插值区间左端点的横坐标
// xh：插值区间右端点的横坐标
// vl：左端点对应的输出值
// vh：右端点对应的输出值
inline float Interpolate(float x, float xl, float xh, float vl, float vh)
{
    return (x - xl) / (xh - xl) * (vh - vl) + vl;
}

template <typename Array>
// 查找能容纳目标值的第一个配置档位，超出范围时采用最后一档
// array：数组
// value：处理中的数值
int MapConfig(const Array &array, int value)
{
    static_assert(sizeof(array) > 0);
    int result = 0; // 保存本次运算的结果
    // 条目
    for (const auto &item : array) {
        if (value <= item) {
            return result;
        }
        result++;
    }
    // Never return past the end.
    return result - 1;
}

// The minimum interval between the center of the PWM cycle and the
// ADC sampling instant.  This constrained by the ISR + ADC chain
// overhead.  It was originally calibrated against a high-torque-pulse
// test (e.g., "d pos nan 0 1 p0 d0 f1") that saturates the current
// controller.
//
// As of 2026-01-21, 0.45 µs was the lowest value at which that test
// always passed; we keep 0.60 µs as a hard floor for margin against
// ISR/ADC timing variation.
//
// The actual sample time used by RateConfig is the max of this
// and the gate driver's CSA settling time.
constexpr float kIsrSampleTime = 0.60e-6f; // 中断采样时间

// When commutation is not performed from an encoder ("synthetic
// theta", i.e. fixed_voltage_mode or the fixed voltage/current
// overrides, as well as the kVoltageFoc theta_rate), the achievable
// electrical frequency is artificially limited to this value.
constexpr float kMaxSyntheticThetaElectricalHz = 299.0f; // 合成电角度允许的最高电频率，单位为赫兹

// The same limit expressed as the maximum permissible kVoltageFoc
// theta_rate, which is in electrical radians per second.
// 最大电压 Foc 电角度速率
constexpr float kMaxVoltageFocThetaRate = kMaxSyntheticThetaElectricalHz * k2Pi;

// All of these constants depend upon the pwm rate.
struct RateConfig { // 电机控制的运行频率(确定 PWM 频率、中断频率、ADC 采样窗口)
    int int_rate_hz = 0; // 整数速率，单位为赫兹
    int interrupt_divisor = 0; // 中断分频因子
    uint32_t interrupt_mask = 0; // 中断掩码
    int pwm_rate_hz = 0; // PWM 的开关频率，单位为赫兹
    float min_pwm = 0.0f; // 控制器允许的最小 PWM 占空比
    float max_pwm = 0.0f; // 控制器允许的最大 PWM 占空比
    float max_voltage_ratio = 0.0f; // 电压比值上限
    float rate_hz = 0.0f; // 更新频率，单位为赫兹
    float period_s = 0.0f; // 本次更新对应的周期，单位为秒
    int16_t max_position_delta = 0; // 位置差值上限

    // 初始化 RateConfig 实例
    RateConfig() {}

    // current_sample_time is the per-cycle low-side conduction
    // window the ADC needs before sampling the shunt amp.
    // 初始化 RateConfig 实例
    // pwm_rate_hz_in：请求的 PWM 开关频率，单位为赫兹
    // board_min_pwm_rate_hz：电路板最小 PWM 速率，单位为赫兹
    // current_sample_time：电流采样时间
    RateConfig(int pwm_rate_hz_in, int board_min_pwm_rate_hz, float current_sample_time)
    { // 范围是15～60kHz
        // Limit our PWM rate to even frequencies between 15kHz and 60kHz.
        pwm_rate_hz = ((std::max(board_min_pwm_rate_hz, std::min(60000, pwm_rate_hz_in))) / 2) * 2;

        interrupt_divisor = (pwm_rate_hz > 30000) ? 2 : 1;
        interrupt_mask = [&]() {
            switch (interrupt_divisor) {
            case 1:
                return 0u;
            case 2:
                return 1u;
            default:
                return 0u;
            }
        }();

        // The maximum interrupt rate is 30kHz, so if our PWM rate is
        // higher than that, then set up the interrupt at half rate.
        int_rate_hz = pwm_rate_hz / interrupt_divisor;

        // ADC 采样窗口
        min_pwm = current_sample_time / (0.5f / static_cast<float>(pwm_rate_hz));
        max_pwm = 1.0f - min_pwm;
        max_voltage_ratio = ((max_pwm - 0.5f) * 2.0f);

        rate_hz = int_rate_hz;
        period_s = 1.0f / rate_hz;

        // The maximum amount the absolute encoder can change in one cycle
        // without triggering a fault.  Measured as a fraction of a uint16_t
        // and corresponds to roughly 28krpm, which is the limit of the AS5047
        // encoder.
        //  28000 / 60 = 467 Hz
        //  467 Hz * 65536 / kIntRate ~= 763
        max_position_delta = 28000 / 60 * 65536 / int_rate_hz;
    }
};

constexpr float kDefaultTorqueConstant = 0.1f; // 默认转矩常数
constexpr float kMaxUnconfiguredCurrent = 5.0f; // 电机参数未配置时允许的电流幅值上限

/// Template class that encapsulates the BldcServo control logic,
/// parameterized on an Impl type that provides both hardware-touching
/// terminal operations and access to all state members.  On the
/// target, the Impl is BldcServo::Impl (zero overhead via inlining).
/// In tests, Impl is a mock context.
///
/// The Impl must provide a long list of things which it isn't
/// important to enumerate aside from that it must compile.
template <typename Impl> // 硬件操作实现
class BldcServoControl
{ // 通用的电机控制逻辑
public:
    using Control = BldcServoControl_Control;
    using CommandData = BldcServoCommandData;

    // State pulled from BldcServoConfig or the motor struct by the
    // Impl's config-update path.  Lives in the base because only
    // BldcServoControl reads it; derived Impls (production and test
    // fixtures) just write it during initialization / config changes.
    float torque_constant_ = 0.0f; // 从电流换算为电机转矩的转矩常数
    float flux_brake_min_voltage_ = 0.0f; // 开始磁通制动的电压阈值
    float derate_temperature_ = 0.0f; // 板载温度开始降额的阈值
    float motor_derate_temperature_ = 0.0f; // 电机降额温度

    // How far the FETs are through their derating band (0 at the
    // start of derating, 1 at the fault temperature), and the limit
    // and fault codes to report for it.  Written at 1kHz by
    // UpdateFetDerate() so that the control loop only reads a fraction
    // and a code.  The fraction is never negative, but may be NaN.
    float fet_derate_fraction_ = 0.0f; // 温度降额比例(0为正常，>1异常)
    errc fet_derate_limit_ = errc::kLimitFetTemperature; // MOSFET 温度降额对应的限制原因
    errc fet_derate_fault_ = errc::kOverTemperature; // MOS 管降额故障

    // ISR epoch counter — set by the Impl (or tests) and compared
    // against position_.epoch inside the control loop to detect new
    // position data.
    uint8_t isr_motor_position_epoch_ = 0; // 中断电机位置更新代次

    // 初始化 BldcServoControl 实例
    BldcServoControl() {}

    /// Select what the FET derating and over-temperature fault are
    /// applied to: the board thermistor against servo.fault_temperature
    /// and servo.temperature_margin, or the estimated junction
    /// temperature (see FetThermalStatus::junction_derate_fraction),
    /// whichever is further through its derating band.  A NaN junction
    /// fraction leaves the thermistor alone in effect.
    ///
    /// This runs outside the ISR, and the three values are written
    /// separately, so the ISR may pair a fraction with the other
    /// source's codes for one cycle.  If the fault trips in that cycle,
    /// the other code is latched; either one reports a FET over
    /// temperature.
    // 温度降额(PCB+MOS决策)
    // thermistor_C：NTC温度
    // junction_fraction：MOSFET 估算结温的降额比例
    void UpdateFetDerate(float thermistor_C, float junction_fraction)
    {
        const float margin = self().config_.temperature_margin; // 温度降额区间

        // 板载温度降额比例
        const float board_fraction = FetThermalModel::DerateFraction(thermistor_C, derate_temperature_ + margin, margin);

        float fraction = board_fraction;
        if (junction_fraction > board_fraction) {
            fraction = junction_fraction;
            fet_derate_limit_ = errc::kLimitFetJunctionTemperature;
            fet_derate_fault_ = errc::kFetJunctionOverTemperature;
        } else {
            fet_derate_limit_ = errc::kLimitFetTemperature; // 限流码
            fet_derate_fault_ = errc::kOverTemperature; // 故障码
        }

        // With a margin of 0 or less, the fraction is -infinity while
        // below the fault temperature, and the ISR's interpolation would
        // give 0 * infinity or -infinity.  Below the start of derating
        // the fraction has no effect anyway, so clamp it here rather than
        // spend cycles in the ISR.  A NaN is left alone, so that it still
        // limits the current to zero.
        if (fraction < 0.0f) {
            fraction = 0.0f;
        }
        fet_derate_fraction_ = fraction; // 降额比例
    }

    /// Process a command, applying defaults and transforming positions.
    /// This mirrors the logic in BldcServo::Impl::Command but without
    /// double-buffering.  Returns an error code if the command is invalid.
    // 控制指令预处理
    errc PrepareCommand(CommandData *data)
    {
        // 设置默认参数
        // 位置数据转换
        // 指令合法性检查
        if (data->mode == kFault || data->mode == kEnabling || data->mode == kCalibrating || data->mode == kCalibrationComplete) {
            // These are not valid states to command.
            return errc::kSuccess;
        }

        if (data->timeout_s == 0.0f) {
            data->timeout_s = self().config_.default_timeout_s;
        }
        if (std::isnan(data->velocity_limit)) {
            data->velocity_limit = self().config_.default_velocity_limit;
        } else if (data->velocity_limit < 0.0f) {
            data->velocity_limit = std::numeric_limits<float>::quiet_NaN();
        }
        if (std::isnan(data->accel_limit)) {
            data->accel_limit = self().config_.default_accel_limit;
        } else if (data->accel_limit < 0.0f) {
            data->accel_limit = std::numeric_limits<float>::quiet_NaN();
        }

        // If we are going to limit at all, ensure that we have a velocity
        // limit, and that it is no more than the configured maximum velocity.
        if (!std::isnan(data->velocity_limit) || !std::isnan(data->accel_limit)) {
            if (std::isnan(data->velocity_limit)) {
                data->velocity_limit = self().config_.max_velocity;
            } else {
                data->velocity_limit = std::min(data->velocity_limit, self().config_.max_velocity);
            }
        }

        // If we have a velocity command and velocity_limit, ensure that
        // the command does not violate the limit.
        if (!std::isnan(data->velocity_limit) && !std::isnan(data->velocity)) {
            data->velocity = Limit(data->velocity, -data->velocity_limit, data->velocity_limit);
        }

        // Transform any position and stop_position command into the
        // relative raw space.
        const auto delta = static_cast<int64_t>(self().absolute_relative_delta()) << 32ll; // 差值
        if (!std::isnan(data->position)) {
            data->position_relative_raw = MotorPosition::WrappingSub(MotorPosition::FloatToInt(data->position), delta);
        } else {
            data->position_relative_raw.reset();
        }

        if (!std::isnan(data->stop_position)) {
            data->stop_position_relative_raw = MotorPosition::WrappingSub(MotorPosition::FloatToInt(data->stop_position), delta);
        }

        // If we have a case where the position is left unspecified, but
        // we have a velocity and stop condition, then we pick the sign of
        // the velocity so that we actually move.
        if (!data->position_relative_raw && !!data->stop_position_relative_raw && !std::isnan(data->velocity) && data->velocity != 0.0f) {
            data->velocity =
                std::abs(data->velocity) *
                ((MotorPosition::WrappingSub(*data->stop_position_relative_raw, self().position_.position_relative_raw) > 0) ? 1.0f : -1.0f);
        }

        if (!!data->stop_position_relative_raw && (std::isfinite(data->accel_limit) || std::isfinite(data->velocity_limit))) {
            // There is no valid use case for using a stop position along
            // with an acceleration or velocity limit.
            return errc::kStopPositionDeprecated;
        }

        if (self().config_.bemf_feedforward != 0.0f && !std::isfinite(data->accel_limit) && !self().config_.bemf_feedforward_override) {
            // We normally don't allow bemf feedforward if an acceleration
            // limit is not applied, as that can easily result in output
            // currents exceeding any configured limits.
            return errc::kBemfFeedforwardNoAccelLimit;
        }

        // Pre-compute this to save time in the ISR.
        data->synthetic_theta =
            self().config_.fixed_voltage_mode || !std::isnan(data->fixed_voltage_override) || !std::isnan(data->fixed_current_override);

        return errc::kSuccess;
    }

    // 检查转矩常数已配置
    bool is_torque_constant_configured() const MOTEUS_CCM_ATTRIBUTE
    {
        return self().motor_.Kv != 0.0f;
    }

    // Id->更新有效电感参数Ld_eff->动态Kp参数、弱磁电流
    void UpdateEffectiveInductance(float i_d_A) MOTEUS_CCM_ATTRIBUTE
    {
        const float effective_L =
            self().motor_.inductance_d_H + self().motor_.inductance_d_scale * std::min(i_d_A, 0.0f); // 只在负 D 轴电流区域执行电感修正
        self().status_.inductance_d_H = effective_L;
        pid_d_config_.kp = pid_dq_w_ * effective_L; // 根据有效电感动态更新 D 轴电流环比例增益
        // id_char = lambda_m / effective_L
        // See also: mpat Motor.getCharacteristicCurrent()
        // 弱磁特征电流 = 永磁磁链 / 有效 D 轴电感
        self().status_.fw.id_char = (effective_L > 0.0f && self().lambda_m_ > 0.0f) ? self().lambda_m_ / effective_L : 0.0f;
    }

    // 最大弱磁工作点的特征电流
    void UpdateFieldWeakeningIdChar()
    {
        const float L_at_max = self().motor_.inductance_d_H + self().motor_.inductance_d_scale * (-fw_max_current_A_); // 最大弱磁电流下的有效电感
        fw_id_char_at_max_current_ = (L_at_max > 0.0f && lambda_m_ > 0.0f) ? lambda_m_ / L_at_max : 0.0f; // 最大弱磁特征电流
    }

    // 计算 Kv、磁链、电阻、电感、PI 参数
    void UpdateDerivedMotorConstants()
    {
        // 1 / sqrt(3) = 0.57735  60/(sqrt(3)*Kv)  转子机械频率到反电动势的换算系数（V/Hz）
        v_per_hz_ = self().motor_.Kv == 0.0f ? 0.0f : 0.57735f * 60.0f / self().motor_.Kv;

        // See also: mpat Motor.getLambdaM()
        lambda_m_ = (v_per_hz_ > 0.0f && self().motor_.poles > 0) ? v_per_hz_ / (kPi * self().motor_.poles) : 0.0f; // λm=v_per_hz_/(pi*P)

        // Precomputed constants for the FW base velocity quadratic.  See
        // ISR_CalculateDerivedQuantities.
        v_per_hz_squared_ = v_per_hz_ * v_per_hz_; // 反电动势系数平方
        pi_poles_Lq_ = kPi * self().motor_.poles * self().motor_.inductance_q_H; // Q 轴电感交叉耦合系数
        two_R_v_per_hz_ = 2.0f * self().motor_.resistance_ohm * v_per_hz_; // 电阻与反电动势交叉项系数
        R_squared_ = self().motor_.resistance_ohm * self().motor_.resistance_ohm; // 电机电阻平方
        fw_V_eff_factor_ =
            self().rate_config_.max_voltage_ratio * (1.0f - self().config_.fw.modulation_margin) * 0.5f; // 	考虑调制裕量的弱磁有效电压系数
        // When v_per_hz_ is 0 (motor not yet calibrated), there is no
        // back-EMF model and no voltage-derived velocity limit applies.
        // Return infinity so motor_max_velocity does not clamp the
        // velocity command to 0 during encoder calibration.
        half_max_voltage_ratio_over_v_per_hz_ = (v_per_hz_ > 0.0f)
                                                    ? (self().rate_config_.max_voltage_ratio * 0.5f / v_per_hz_)
                                                    : std::numeric_limits<float>::infinity(); // 非弱磁模式下母线电压到转子基速的换算系数
        max_V_factor_ = self().rate_config_.max_voltage_ratio * kSvpwmRatio * 0.5f; // 母线电压到最大 DQ 电压的换算系数
        fw_max_current_A_ = self().config_.fw.max_current_ratio * self().config_.max_current_A; // 配置允许的最大弱磁电流幅值
        half_over_R_ = (self().motor_.resistance_ohm > 0.0f) ? (0.5f / self().motor_.resistance_ohm) : 0.0f; // 电阻倒数的一半，用于弱磁电流限制
        {
            constexpr float kBoardVoltageMargin = 6.0f; // 电路板电压裕量
            board_max_velocity_factor_ = (v_per_hz_ > 0.0f) ? (0.5f * (self().config_.max_voltage - kBoardVoltageMargin) / v_per_hz_)
                                                            : 0.0f; // 	根据板级最大电压计算的转子速度上限（Hz）
        }
        {
            const auto *pos_config = self().motor_position_config(); // 电机位置配置指针
            const auto cs = pos_config->commutation_source; // 用于换相的编码器源索引
            const float cpr = static_cast<float>(pos_config->sources[cs].cpr); // 编码器每圈计数值
            commutation_inv_cpr_ = (cpr > 0.0f) ? (1.0f / cpr) : 0.0f; // 编码器 CPR 的倒数
        }

        // The rotor mechanical frequency corresponding to
        // kMaxSyntheticThetaElectricalHz.  With poles unset (motor not
        // yet calibrated), no synthetic theta can be generated at all, so
        // no limit need apply.
        max_synthetic_theta_rotor_hz_ = (self().motor_.poles > 0) ? (kMaxSyntheticThetaElectricalHz * 2.0f / static_cast<float>(self().motor_.poles))
                                                                  : std::numeric_limits<float>::infinity(); // 合成电角度模式允许的最大转子机械频率

        // Cache a TorqueModel with precomputed reciprocals so the ISR
        // can use multiplications instead of divisions.
        torque_model_ = TorqueModel(torque_constant_, self().motor_.rotation_current_cutoff_A, self().motor_.rotation_current_scale,
                                    self().motor_.rotation_torque_scale);

        pid_dq_w_ = k2Pi * self().config_.pid_dq_hz; // 电流环目标角频率
        pid_d_config_.ki = pid_dq_w_ * self().motor_.resistance_ohm;
        pid_d_config_.max_desired_rate = self().config_.max_current_desired_rate;
        pid_q_config_.kp = pid_dq_w_ * self().motor_.inductance_q_H;
        pid_q_config_.ki = pid_dq_w_ * self().motor_.resistance_ohm;
        pid_q_config_.max_desired_rate = self().config_.max_current_desired_rate;
        UpdateEffectiveInductance(0.0f);
    }

    // I->T
    float current_to_torque(float current) const MOTEUS_CCM_ATTRIBUTE
    {
        return torque_model_.current_to_torque(current);
    }

    // T->I
    float torque_to_current(float torque) const MOTEUS_CCM_ATTRIBUTE
    {
        return torque_model_.torque_to_current(torque);
    }

    // 返回电流控制
    bool current_control() const MOTEUS_CCM_ATTRIBUTE
    {
        switch (self().status_.mode) {
        case kNumModes:
            return false;
        case kFault:
        case kCalibrating:
        case kCalibrationComplete:
        case kEnabling:
        case kStopped:
        case kPwm:
        case kVoltage:
        case kVoltageFoc:
        case kVoltageDq:
        case kMeasureInductance:
        case kBrake:
            return false;
        case kCurrent:
        case kPosition:
        case kZeroVelocity:
        case kStayWithinBounds:
            return true;
        case kPositionTimeout:
            return (self().config_.timeout_mode == BldcServoMode::kZeroVelocity || self().config_.timeout_mode == BldcServoMode::kPosition);
        }
        return false;
    }

    // 返回转矩导通
    bool torque_on() const MOTEUS_CCM_ATTRIBUTE
    {
        switch (self().status_.mode) {
        case kNumModes:
            return false;
        case kFault:
        case kCalibrating:
        case kCalibrationComplete:
        case kEnabling:
        case kStopped:
            return false;
        case kPwm:
        case kVoltage:
        case kVoltageFoc:
        case kVoltageDq:
        case kCurrent:
        case kPosition:
        case kZeroVelocity:
        case kStayWithinBounds:
        case kMeasureInductance:
        case kBrake:
            return true;
        case kPositionTimeout:
            return self().config_.timeout_mode != 0;
        }
        return false;
    }

    // 位置越界
    bool ISR_IsOutsideLimits() const MOTEUS_CCM_ATTRIBUTE
    {
        return ((!std::isnan(self().position_config_.position_min) && self().position_.position < self().position_config_.position_min) ||
                (!std::isnan(self().position_config_.position_max) && self().position_.position > self().position_config_.position_max));
    }

    // 中断检查限制范围
    bool ISR_InvalidLimits() const MOTEUS_CCM_ATTRIBUTE
    {
        return ((!std::isnan(self().position_config_.position_min) && (std::abs(self().position_config_.position_min) > 32768.0f)) ||
                (!std::isnan(self().position_config_.position_max) && (std::abs(self().position_config_.position_max) > 32768.0f)));
    }

    // 将占空比限制在当前 PWM 定时配置允许的范围内
    float LimitPwm(float in) const MOTEUS_CCM_ATTRIBUTE
    {
        return Limit(in, self().rate_config_.min_pwm, self().rate_config_.max_pwm);
    }

    /// Compute electrical theta, perform DQ transform, and calculate derived
    /// quantities.
    ///
    /// If use_synthetic_theta is true, computes electrical theta from
    /// control_position_raw (for fixed voltage mode, etc.).  Otherwise uses
    /// position_.electrical_theta from the encoder.
    ///
    /// Sets: status_.electrical_theta, status_.sin, status_.cos,
    ///       status_.d_A, status_.q_A, status_.torque_Nm, status_.motor_max_velocity
    ///
    /// Returns: SinCos for use by ISR_DoControl
    // 计算电角度、SinCos、Id、Iq、转矩和速度限制
    SinCos ISR_CalculateDerivedQuantities(float cur_a, float cur_b, float cur_c, bool use_synthetic_theta) MOTEUS_CCM_ATTRIBUTE
    { // FOC算法
        // Filter bus voltage (matches real firmware ADC filtering).
        slow_bus_v_filter_(self().status_.bus_V, &self().status_.filt_bus_V); // 慢速滤波值
        fast_bus_v_filter_(self().status_.bus_V, &self().status_.filt_1ms_bus_V); // 快速滤波值

        // Compute electrical theta.
        const float electrical_theta = !use_synthetic_theta ? self().position_.electrical_theta
                                                            : WrapZeroToTwoPi(self().motor_position_config()->output.sign *
                                                                              MotorPosition::IntToFloat(*self().status_.control_position_raw) /
                                                                              self().motor_position_config()->rotor_to_output_ratio *
                                                                              self().motor_.poles * 0.5f * k2Pi); // 编码器 或 结合输出轴的合成电角度
        self().status_.electrical_theta = electrical_theta;

        // Compute sin/cos for transforms.
        const SinCos sin_cos = self().cordic(RadiansToQ31(electrical_theta)); // 当前角度的正弦与余弦
        self().status_.sin = sin_cos.s;
        self().status_.cos = sin_cos.c;

        // DQ transform from phase currents.
        DqTransform dq{sin_cos, cur_a, cur_b, cur_c};
        self().status_.d_A = dq.d;
        self().status_.q_A = self().motor_position_config()->output.sign * dq.q;

        // Calculate output torque from q-axis current.
        const float rotor_to_output_ratio = self().motor_position_config()->rotor_to_output_ratio; // 传动比r=转子旋转/输出轴旋转
        // Cache the reciprocal for reuse by later ISR stages.  This runs
        // before ISR_DoControl so any downstream use sees a current value.
        inv_rotor_to_output_ratio_ = (rotor_to_output_ratio != 0.0f) ? (1.0f / rotor_to_output_ratio) : 0.0f;

        // 转子力矩
        const bool is_torque_on = torque_on(); // 电流环判断
        self().status_.torque_Nm = is_torque_on ? (current_to_torque(self().status_.q_A) * inv_rotor_to_output_ratio_) : 0.0f; // 输出力矩
        if (!is_torque_on) {
            self().status_.torque_error_Nm = 0.0f;
        }

        // Calculate maximum achievable motor velocity based on bus voltage.
        const float unfiltered_base_velocity = [&]() { // 根据母线电压计算最大转速
            if (self().config_.fw.enable && self().v_per_hz_ > 0.0f) { // 弱磁已启用且 BEMF 模型有效
                // Current-dependent base speed for MTPA on SPMSM (Ld ≈ Lq).
                // With id = 0 below base speed, the voltage magnitude is:
                //   V² = (R·iq + vel·v_per_hz)² + (π·poles·L·vel·iq)²
                // Solving for vel gives a quadratic: a·vel² + b·vel + c = 0.
                //
                // The sign of iq matters: when regenerating (iq < 0), the
                // resistive drop opposes back-EMF, raising the base velocity.
                //
                // Base velocity includes target_modulation (1 - modulation_margin)
                // for field weakening q-axis voltage headroom. This ensures that
                // id = 0 exactly at base_velocity with no discontinuity.
                // Note: no kSvpwmRatio here to match the non-FW path formula.
                // 有效电压 Veff=C_fw*U_bus,fw_V_eff_factor_=V_ratio*(1-M)/2
                const float V_eff = self().fw_V_eff_factor_ * self().status_.filt_bus_V;
                const float iq = self().status_.q_A;
                const float omega_L_iq = self().pi_poles_Lq_ * iq; // C_wL=pi*P*Lq*Iq=>计算交叉耦合项

                // 电压约束方程 V² => 解即最大基速
                const float qa = self().v_per_hz_squared_ + omega_L_iq * omega_L_iq;
                const float qb = self().two_R_v_per_hz_ * iq;
                const float qc = self().R_squared_ * iq * iq - V_eff * V_eff;

                const float disc = qb * qb - 4.0f * qa * qc; // b^2-4ac实数根判定
                if (disc >= 0.0f && qa > 0.0f) { // 正向旋转速度的上限
                    const float vel_rotor_hz = (-qb + std::sqrt(disc)) / (2.0f * qa);
                    return std::max(0.0f, vel_rotor_hz * rotor_to_output_ratio);
                } else {
                    return 0.0f;
                }
            } else { // 不启用弱磁时的基速
                return rotor_to_output_ratio * self().half_max_voltage_ratio_over_v_per_hz_ * self().status_.filt_bus_V;
            }
        }();
        base_velocity_filter_(unfiltered_base_velocity, &self().status_.motor_base_velocity); // 基速V_base滤波

        // Calculate motor_max_velocity based on field weakening state.
        //
        // Uses the previous cycle's effective_max_current_A (set by
        // ISR_DoCurrentControl) which already accounts for all sources
        // of current derating (temperature, etc.).
        const float max_velocity = [&]() { // 弱磁扩速后的最大速度V_max
            if (!self().config_.fw.enable || fw_id_char_at_max_current_ <= 0.0f) { // 启用弱磁
                return self().status_.motor_base_velocity; // V_max=V_base
            }
            // CPSR (Constant Power Speed Ratio):
            // At max speed, id = -Imax = -id_char × (1 - 1 / speed_ratio)
            // Solving: speed_ratio_max = 1 / (1 - Imax/id_char)
            // So: max_velocity = base_velocity / (1 - id_ratio)
            // Note: target_modulation is already incorporated in base_velocity.

            // effective_max_current_A is already <= max_current_A by
            // construction in ISR_DoCurrentControl, so no need to re-min.
            // 有效弱磁电流上限
            const float fw_max_A =
                self().status_.effective_max_current_A * self().config_.fw.max_current_ratio; // 前一个控制周期计算得到的有效最大电流

            // Compute id_char at the effective max FW current (inductance
            // varies with current due to saturation).
            // 弱磁电流下的有效 D 轴电感 Ld+K(-I_fwmax)
            const float L_at_fw_max =
                self().motor_.inductance_d_H + self().motor_.inductance_d_scale * (-fw_max_A); // 电感不是始终固定的，而是允许随 D 轴电流变化

            // 弱磁特征电流 = λm/Ld_eff
            const float id_char_at_fw_max = (L_at_fw_max > 0.0f && self().lambda_m_ > 0.0f) ? self().lambda_m_ / L_at_fw_max : 0.0f;
            if (id_char_at_fw_max <= 0.0f) {
                return self().status_.motor_base_velocity;
            }

            // 最大弱磁电流=min(母线电压和电阻,有效电流)
            constexpr float kMaxCpsr = 3.0f;
            const float Imax = std::min(self().half_over_R_ * self().status_.filt_bus_V, fw_max_A);

            // 弱磁电流比例(弱磁扩速能力)
            // 恒功率调速比cpsr(弱磁扩速后，最高速度相对于基速的倍数)=1/(1-id_ratio)
            const float id_ratio = Imax / id_char_at_fw_max;
            const float cpsr = (id_ratio >= 1.0f) ? kMaxCpsr : std::min(kMaxCpsr, 1.0f / (1.0f - id_ratio));
            const float cpsr_velocity = cpsr * self().status_.motor_base_velocity; // 弱磁扩速后的速度 = cpsr*V_base

            // 电压限制速度
            const float board_max_velocity = self().board_max_velocity_factor_ * rotor_to_output_ratio;

            // 最终速度=min(电机弱磁能力,电路板电压能力)
            return std::min(cpsr_velocity, board_max_velocity);
        }();
        max_velocity_filter_(max_velocity, &self().status_.motor_max_velocity);

        if (use_synthetic_theta) { // 合成电角度模式的速度限制
            // Modes which commutate without an encoder are limited to
            // kMaxSyntheticThetaElectricalHz in the electrical frame.
            // BldcServoPosition::UpdateCommand clamps control_velocity, and
            // thus the rate of synthetic theta advance, to
            // +-motor_max_velocity.  Clamp after the filters so the limit
            // takes effect immediately upon entering a synthetic theta
            // mode.
            const float synthetic_limit = max_synthetic_theta_rotor_hz_ * rotor_to_output_ratio;
            self().status_.motor_base_velocity = std::min(self().status_.motor_base_velocity, synthetic_limit); // 基速
            self().status_.motor_max_velocity = std::min(self().status_.motor_max_velocity, synthetic_limit); // 弱磁扩速后的最大允许速度
        }

        return sin_cos;
    }

    enum ClearMode {
        kClearIfMode,
        kAlwaysClear,
    };

    // 在中断中清除 PID
    void ISR_ClearPid(ClearMode force_clear) MOTEUS_CCM_ATTRIBUTE
    {
        const bool current_pid_active = [&]() MOTEUS_CCM_ATTRIBUTE {
            switch (self().status_.mode) {
            case kNumModes:
            case kFault:
            case kEnabling:
            case kCalibrating:
            case kCalibrationComplete:
            case kPwm:
            case kVoltage:
            case kVoltageFoc:
            case kVoltageDq:
            case kMeasureInductance:
            case kBrake:
                return false;
            case kCurrent:
            case kPosition:
            case kPositionTimeout:
            case kZeroVelocity:
            case kStayWithinBounds:
                return true;
            case kStopped:
                return self().status_.cooldown_count != 0;
            }
            return false;
        }();

        if (!current_pid_active || force_clear == kAlwaysClear) {
            self().status_.pid_d.Clear();
            self().status_.pid_q.Clear();

            self().status_.pid_d.desired = 0.0f;
            self().status_.pid_q.desired = 0.0f;
        }

        // 位置 PID 有效
        const bool position_pid_active = [&]() MOTEUS_CCM_ATTRIBUTE {
            switch (self().status_.mode) {
            case kNumModes:
            case kStopped:
            case kFault:
            case kEnabling:
            case kCalibrating:
            case kCalibrationComplete:
            case kPwm:
            case kVoltage:
            case kVoltageFoc:
            case kVoltageDq:
            case kCurrent:
            case kMeasureInductance:
            case kBrake:
                return false;
            case kPosition:
            case kPositionTimeout:
            case kZeroVelocity:
            case kStayWithinBounds:
                return true;
            }
            return false;
        }();

        if (!position_pid_active || force_clear == kAlwaysClear) {
            self().status_.pid_position.Clear();
            self().status_.control_position_raw = {};
            self().status_.control_position = std::numeric_limits<float>::quiet_NaN();
            self().status_.control_velocity = {};
            self().status_.control_acceleration = {};
        }
    }

    // Ensure that the Q axis PID controller starts out with a
    // reasonable value when initiating current mode control.  This
    // avoids a discontinuity if the system is already spinning when
    // control is first initiated.
    //
    // This is only needed if `servo.bemf_feedforward<1`.  Scale the
    // correction accordingly.
    // BEMF计算电流环PID积分值
    void ISR_InitializePidForBemf() MOTEUS_CCM_ATTRIBUTE
    {
        switch (self().status_.mode) {
        case kCurrent:
        case kPosition:
        case kPositionTimeout:
        case kZeroVelocity:
        case kStayWithinBounds:
            // We aren't switching to current mode.
            break;
        default:
            return;
        }

        if (self().config_.voltage_mode_control) {
            // If "voltage mode control" is used, then we also don't use the
            // actual current loop.
            return;
        }

        // 电机反电动势与转速之间的换算系数
        if (self().v_per_hz_ <= 0.0f) {
            return;
        }

        // 转子速度
        const float velocity_rotor = self().status_.velocity_filt * self().inv_rotor_to_output_ratio_;

        // q 轴控制环BEMF的积分
        const float pid_q_share = std::max(0.0f, 1.0f - self().config_.bemf_feedforward);

        // Wm*K
        self().status_.pid_q.integral = -velocity_rotor * self().v_per_hz_ * pid_q_share;
    }

    __attribute__((always_inline)) void ISR_DoPwmControlInline(const Vec3 &pwm) MOTEUS_CCM_ATTRIBUTE
    {
        self().control_.pwm.a = LimitPwm(pwm.a);
        self().control_.pwm.b = LimitPwm(pwm.b);
        self().control_.pwm.c = LimitPwm(pwm.c);

        self().DoPwmControl(self().control_.pwm);
    }

    // Out of line to conserve CCM.  ISR_DoVoltageDQ, which every
    // current and position mode cycle passes through, uses
    // ISR_DoPwmControlInline instead, since the call costs ~15 cycles
    // there.
    // 将占空比指令提交到三相 PWM 输出
    void ISR_DoPwmControl(const Vec3 &pwm) MOTEUS_CCM_NOINLINE_ATTRIBUTE
    {
        ISR_DoPwmControlInline(pwm);
    }

    /// Assume that the voltages are intended to be balanced around the
    /// midpoint and can be shifted accordingly.  Return the PWM values
    /// to apply.
    __attribute__((always_inline))
    // 零序注入法
    Vec3 ISR_CalculateBalancedPwm(const Vec3 &voltage) MOTEUS_CCM_ATTRIBUTE
    {
        self().control_.voltage = voltage;

        const float inv_bus_V = 1.0f / self().status_.filt_bus_V;
        const Vec3 pwm_in = {voltage.a * inv_bus_V, voltage.b * inv_bus_V, voltage.c * inv_bus_V}; // 将三相电压归一化 Ua/Udc

        // 获取三相归一化电压的最值
        const float pwmmin = std::min(pwm_in.a, std::min(pwm_in.b, pwm_in.c));
        const float pwmmax = std::max(pwm_in.a, std::max(pwm_in.b, pwm_in.c));

        // 零序注入的偏移
        const float offset = 0.5f * (pwmmin + pwmmax) - 0.5f;

        return Vec3{pwm_in.a - offset, pwm_in.b - offset, pwm_in.c - offset};
    }

    // 零序注入后输出
    __attribute__((always_inline)) void ISR_DoBalancedVoltageControl(const Vec3 &voltage) MOTEUS_CCM_ATTRIBUTE
    {
        ISR_DoPwmControl(ISR_CalculateBalancedPwm(voltage));
    }

    // 在中断中计算相位电压
    Vec3 ISR_CalculatePhaseVoltage(const SinCos &sin_cos, float d_V, float q_V) MOTEUS_CCM_ATTRIBUTE
    {
        if (self().position_.epoch != isr_motor_position_epoch_) {
            self().status_.mode = kFault;
            self().status_.fault = errc::kConfigChanged;

            return Vec3{0.f, 0.f, 0.f};
        }

        self().control_.d_V = d_V;
        self().control_.q_V = q_V;

        // 从 d、q 轴电压反变换得到的三相分量
        InverseDqTransform idt(sin_cos, self().control_.d_V, self().motor_position_config()->output.sign * self().control_.q_V);

        return Vec3{idt.a, idt.b, idt.c};
    }

    // 根据 d、q 轴电压指令计算三相输出
    void ISR_DoVoltageDQ(const SinCos &sin_cos, float d_V, float q_V) MOTEUS_CCM_NOINLINE_ATTRIBUTE
    {
        ISR_DoPwmControlInline(ISR_CalculateBalancedPwm(ISR_CalculatePhaseVoltage(sin_cos, d_V, q_V))); // 零序注入
    }

    // 执行当前命令给定的 d、q 轴电压设定
    void ISR_DoVoltageDQCommand(const SinCos &sin_cos, float d_V, float q_V) MOTEUS_CCM_ATTRIBUTE
    {
        if (self().motor_.poles == 0) {
            self().status_.mode = kFault;
            self().status_.fault = errc::kMotorNotConfigured;
            return;
        }
        if (!self().position_.theta_valid) {
            self().status_.mode = kFault;
            self().status_.fault = errc::kThetaInvalid;
            return;
        }

        const float max_V = self().max_V_factor_ * self().status_.filt_bus_V; // 本周期可用的电压幅值上限

        ISR_DoBalancedVoltageControl(ISR_CalculatePhaseVoltage(sin_cos, Limit(d_V, -max_V, max_V), Limit(q_V, -max_V, max_V)));
    }

    // D/Q 电流环(电流限幅、弱磁、D/Q PI、前馈、抗积分饱和)
    void ISR_DoCurrent(const SinCos &sin_cos, float i_d_A_in, float i_q_A_in, float feedforward_velocity_rotor,
                       bool ignore_position_bounds) MOTEUS_CCM_ATTRIBUTE
    {
        if (self().motor_.poles == 0) {
            self().status_.mode = kFault;
            self().status_.fault = errc::kMotorNotConfigured;
            return;
        }
        if (!self().position_.theta_valid) {
            self().status_.mode = kFault;
            self().status_.fault = errc::kThetaInvalid;
            return;
        }

        // q 轴电流降额(限幅值及原因): 位置限幅
        auto limit_q_current = [&](std::pair<float, errc> in_pair) -> std::pair<float, errc> MOTEUS_CCM_ATTRIBUTE {
            const auto in = in_pair.first;
            if (ignore_position_bounds) {
                return {in, in_pair.second};
            } // 判断是否忽略位置限制

            // 正方向位置越界限制
            if (!std::isnan(self().position_config_.position_max) && self().position_.position > self().position_config_.position_max &&
                in > 0.0f) { // 电机已经超过最大位置，并且仍然请求向正方向输出转矩
                // 电流降额系数 * Iq
                return std::make_pair(
                    in * std::max(0.0f, 1.0f - (self().position_.position - self().position_config_.position_max) / self().config_.position_derate),
                    errc::kLimitPositionBounds);
            }

            // 负方向位置越界限制
            if (!std::isnan(self().position_config_.position_min) && self().position_.position < self().position_config_.position_min && in < 0.0f) {
                return std::make_pair(
                    in * std::max(0.0f, 1.0f - (self().position_config_.position_min - self().position_.position) / self().config_.position_derate),
                    errc::kLimitPositionBounds);
            }

            return in_pair;
        };

        // q 轴电流降额(限幅值及原因): 速度限幅
        auto limit_q_velocity = [&](std::pair<float, errc> in_pair) -> std::pair<float, errc> MOTEUS_CCM_ATTRIBUTE {
            const auto in = in_pair.first;
            const float abs_velocity = std::abs(self().position_.velocity); // 速度的绝对值
            if (abs_velocity < self().config_.max_velocity || self().position_.velocity * in < 0.0f) { // 速度正常或者反转，不限
                return in_pair;
            }

            // 降额比例 1- (|V|-Vmax)/ΔV
            const float derate_fraction = 1.0f - ((abs_velocity - self().config_.max_velocity) / self().config_.max_velocity_derate);

            // 允许输出的电流幅值
            const float current_limit = std::max(0.0f, derate_fraction * self().config_.max_current_A);
            // 解析或查找得到的可选故障
            const errc maybe_fault = derate_fraction < 1.0f ? errc::kLimitMaxVelocity : errc::kLimitMaxCurrent;

            return LimitCode(in, -current_limit, current_limit, maybe_fault, in_pair.second);
        };

        float derate_fraction = fet_derate_fraction_; // 降额比例
        errc derate_fault = errc::kLimitMaxCurrent; // 当前温度或电流限制状态码
        if (derate_fraction > 0.0f) { // 降额过大
            derate_fault = fet_derate_limit_;
        }

        // 温度电流限幅
        if (std::isfinite(self().config_.motor_fault_temperature)) {
            // 电机降额
            const float motor_derate = ((self().status_.filt_motor_temp_C - motor_derate_temperature_) / self().config_.motor_temperature_margin);
            if (motor_derate > derate_fraction) {
                derate_fraction = motor_derate;
                derate_fault = errc::kLimitMotorTemperature;
            }
        }

        // derate_fraction is already 0 or more here, since
        // fet_derate_fraction_ is (see UpdateFetDerate()) and the motor
        // derate only ever raises it.
        // 降额电流
        const float derate_current_A =
            std::max<float>(0.0f, derate_fraction * (self().config_.derate_current_A - self().config_.max_current_A) + self().config_.max_current_A);

        // 温度取小Iq
        const float temp_limit_A = std::min<float>(self().config_.max_current_A, derate_current_A);
        self().status_.effective_max_current_A = temp_limit_A;

        // D/Q 轴通用电流限制(表决法)
        auto limit_either_current = [&](std::pair<float, errc> in_pair) MOTEUS_CCM_ATTRIBUTE {
            return LimitCode(in_pair.first, -temp_limit_A, temp_limit_A, derate_fault, in_pair.second);
        };

        // Calculate the field weakening D axis current if enabled.
        //
        // We use a Constant Voltage Constant Power (CVCP) method with a
        // low-pass filter on the output to prevent oscillation at the
        // base velocity boundary.
        const auto [i_d_fw, fw_errc_val] = [&]() -> std::pair<float, errc> {
            // The exponential filter only asymptotically approaches zero, so
            // snap any sub-milliamp residual to exactly 0.  Otherwise a
            // lingering ~1e-30 value would keep kLimitFieldWeakening set
            // long after the motor has stopped.
            constexpr float kIdDeadband = 1e-3f; // 标识死区

            // 关闭弱磁功能时，并不是直接将弱磁电流清零，而是将零电流送入低通滤波器，使原来的弱磁电流平滑衰减
            if (!self().config_.fw.enable) {
                // Feed 0 through the filter for smooth decay when FW is disabled.
                fw_id_filter_(0.0f, &self().status_.fw.id_A);
                self().status_.fw.id_A = Threshold(self().status_.fw.id_A, -kIdDeadband, kIdDeadband);
                return {self().status_.fw.id_A, errc::kSuccess};
            }

            // 最大弱磁电流
            const float abs_max_current = self().config_.fw.max_current_ratio * self().status_.effective_max_current_A;

            // 弱磁基准速度
            const float base_speed = self().status_.motor_base_velocity;

            // We use control_velocity rather than the measured speed by
            // default, as it eliminates one possible source of feedback
            // instability.
            const float velocity_for_fw = self().status_.control_velocity.value_or(self().position_.velocity);
            const float current_speed = std::abs(velocity_for_fw); // 用于弱磁计算的转速幅值

            // CVCP: id = -id_char * (1 - 1/speed_ratio)
            //         = -id_char * (current_speed - base_speed) / current_speed
            //
            // Note: target_modulation is incorporated in base_velocity, so
            // the formula simplifies to this form.  At current_speed =
            // base_speed, id = 0 with no discontinuity.
            // 弱磁公式
            const float id_cvcp =
                (current_speed > base_speed) ? -self().status_.fw.id_char * (current_speed - base_speed) / current_speed : 0.0f; // 弱磁控制
            const float id_raw = Limit(id_cvcp, -abs_max_current, 0.0f); // 平滑处理前的弱磁直轴电流目标

            // Low-pass filter the id command to prevent oscillation at
            // the base velocity boundary.
            fw_id_filter_(id_raw, &self().status_.fw.id_A); // 低通滤波
            self().status_.fw.id_A = Threshold(self().status_.fw.id_A, -kIdDeadband, kIdDeadband); // 死区处理

            const float result = self().status_.fw.id_A; // 保存本次运算的结果
            return {result, result != 0.0f ? errc::kLimitFieldWeakening : errc::kSuccess};
        }();

        // iq 多表决
        const auto almost_i_q_A_pair = limit_either_current(limit_q_velocity(limit_q_current(std::make_pair(i_q_A_in, errc::kSuccess))));
        // id 多表决
        const auto almost_i_d_A_pair = limit_either_current(std::make_pair(i_d_A_in + i_d_fw, fw_errc_val));

        const auto almost_i_q_A = almost_i_q_A_pair.first;
        const auto almost_i_d_A = almost_i_d_A_pair.first;

        // 限幅原因优先级
        const auto almost_fault = (almost_i_q_A_pair.second == errc::kSuccess) ? almost_i_d_A_pair.second : almost_i_q_A_pair.second;

        // Apply our power limits by limiting the maximum current command.
        // 功率预测
        const float used_d_power_W = 1.5f * old_d_V_ * almost_i_d_A;
        const float used_q_power_W = 1.5f * old_q_V_ * almost_i_q_A;
        const float used_power = used_q_power_W + used_d_power_W;

        const auto [i_d_A, i_q_A, limit_code] = [&]() {
            if (std::abs(used_power) < self().status_.max_power_W) { // 功率是否超限
                return std::make_tuple(almost_i_d_A, almost_i_q_A, almost_fault);
            }

            const float scale = self().status_.max_power_W / std::abs(used_power); // 功率降额比例

            // The power formula is P = 1.5 * V * I, so scaling power by 'scale'
            // and back-calculating current gives: I_new = (P * scale) / (1.5 * V)
            // = (1.5 * V * I * scale) / (1.5 * V) = I * scale.
            const float i_d_limited = almost_i_d_A * scale; // 按功率同时缩放两个轴的目标电流
            const float i_q_limited = almost_i_q_A * scale;

            return std::make_tuple(i_d_limited, i_q_limited, errc::kLimitMaxPower);
        }();

        self().control_.i_d_A = i_d_A;
        self().control_.i_q_A = i_q_A;

        // 更新有效电感参数
        UpdateEffectiveInductance(i_d_A);

        // 最大可用电压 Umax=Ubus/sqrt(3)
        const float max_V = self().max_V_factor_ * self().status_.filt_bus_V;

        // 判断电压是否饱和 Us = sqrt(Ud^2+Uq^2)
        const auto limit_to_max_voltage = [max_V](float denorm_d_V, float denorm_q_V, errc inlimit) {
            const float max_V_sq = max_V * max_V;
            const float denorm_len = denorm_d_V * denorm_d_V + denorm_q_V * denorm_q_V;
            if (denorm_len < max_V_sq) {
                return std::make_tuple(denorm_d_V, denorm_q_V, inlimit);
            }

            // D-axis priority: clamp Vd first, then limit Vq to remaining headroom
            // D 轴电压优先
            const float d_V = Limit(denorm_d_V, -max_V, max_V);
            const float q_max = sqrtf(std::max(0.0f, max_V_sq - d_V * d_V));
            const float q_V = Limit(denorm_q_V, -q_max, q_max);
            return std::make_tuple(d_V, q_V, errc::kLimitMaxVoltage);
        };

        // D/Q 电流 PI 与前馈补偿
        if (!self().config_.voltage_mode_control) {
            // Use the control velocity for improved stability.
            const float control_velocity_rotor = self().status_.control_velocity.value_or(self().position_.velocity) *
                                                 self().inv_rotor_to_output_ratio_; // 减速器传动比 G=n_rotor/n_output

            const float omega_electrical = control_velocity_rotor * k2Pi * (self().motor_.poles * 0.5f); // We

            // Cross-coupling feedforward using the commanded currents.  The
            // measured currents include the sensor noise floor which, after
            // multiplication by ω_e×L, injects that noise directly into the
            // voltage command at high speed.  Commanded currents also avoid
            // the unit-delay algebraic loop between the PID output and the
            // current it commands back through the cross-coupling term.
            // D轴前馈交叉耦合：-We*Lq*Iq(目标电流)
            const float cross_coupling_d_ff = -omega_electrical * self().motor_.inductance_q_H * i_q_A * self().config_.cross_coupling_feedforward;

            // D 轴 PI 控制器(含前馈)
            const float denorm_d_V = self().pid_d_.Apply(self().status_.d_A, i_d_A, self().rate_config_.period_s) +
                                     i_d_A * self().config_.current_feedforward * self().motor_.resistance_ohm + cross_coupling_d_ff;

            // Q轴前馈交叉耦合:Kc*We*Ld*Id(目标电流)
            const float cross_coupling_q_ff = omega_electrical * self().status_.inductance_d_H * i_d_A * self().config_.cross_coupling_feedforward;

            // Q 轴 PI 控制器(含前馈)
            const float denorm_q_V = self().pid_q_.Apply(self().status_.q_A, i_q_A, self().rate_config_.period_s) +
                                     i_q_A * self().config_.current_feedforward * self().motor_.resistance_ohm + cross_coupling_q_ff +
                                     (feedforward_velocity_rotor * self().config_.bemf_feedforward * self().v_per_hz_);

            // Anti-Windup 抗积分饱和
            auto [d_V, q_V, final_limit_code] = limit_to_max_voltage(denorm_d_V, denorm_q_V, limit_code);

            if (final_limit_code != errc::kSuccess && self().status_.mode != kFault) {
                self().status_.fault = final_limit_code;
            }

            // Back-calculation anti-windup.
            // Ud = Ud_pi - U前馈
            const float d_feedforward = i_d_A * self().config_.current_feedforward * self().motor_.resistance_ohm + cross_coupling_d_ff;

            const float q_feedforward = i_q_A * self().config_.current_feedforward * self().motor_.resistance_ohm + cross_coupling_q_ff +
                                        (feedforward_velocity_rotor * self().config_.bemf_feedforward * self().v_per_hz_);

            if (d_V != denorm_d_V) { // 电压饱和
                const float target_pid_d = d_V - d_feedforward;
                self().status_.pid_d.integral = -target_pid_d - pid_d_config_.kp * self().status_.pid_d.error; // 抗积分饱和的积分项幅值
            }

            if (q_V != denorm_q_V) {
                const float target_pid_q = q_V - q_feedforward;
                self().status_.pid_q.integral = -target_pid_q - pid_q_config_.kp * self().status_.pid_q.error;
            }

            // 积分项幅值
            self().status_.pid_d.integral = Limit(self().status_.pid_d.integral, -max_V, max_V);

            self().status_.pid_q.integral = Limit(self().status_.pid_q.integral, -max_V, max_V);

            // 计算电机实际电功率 3/2(Ud*Id+Uq*Iq)
            self().status_.power_W = 1.5f * (self().status_.d_A * d_V + self().status_.q_A * q_V);

            ISR_DoVoltageDQ(sin_cos, d_V, q_V);
        } else { // 电压控制模式
            // Pcu= 3/2Rs(Id*^2+Iq*^2)
            self().status_.power_W = 1.5f * (i_d_A * i_d_A * self().motor_.resistance_ohm + i_q_A * i_q_A * self().motor_.resistance_ohm);

            // Ud Uq计算
            auto [d_V, q_V, final_limit_code] = limit_to_max_voltage(
                i_d_A * self().motor_.resistance_ohm,
                i_q_A * self().motor_.resistance_ohm + (feedforward_velocity_rotor * self().config_.bemf_feedforward * self().v_per_hz_), limit_code);

            if (final_limit_code != errc::kSuccess && self().status_.mode != kFault) {
                self().status_.fault = final_limit_code;
            }

            ISR_DoVoltageDQ(sin_cos, d_V, q_V);
        }
    }

    // 位置环(位置 PID → 目标力矩 → 目标 Iq)
    void ISR_DoPosition(const SinCos &sin_cos, CommandData *data) MOTEUS_CCM_ATTRIBUTE
    {
        PID::ApplyOptions apply_options;
        apply_options.kp_scale = data->kp_scale;
        apply_options.kd_scale = data->kd_scale;
        apply_options.ilimit_scale = data->ilimit_scale;

        ISR_DoPositionCommon(sin_cos, data, apply_options, data->max_torque_Nm, data->feedforward_Nm, data->velocity);
    }

    // 零速度为目标的规划控制
    void ISR_DoZeroVelocity(const SinCos &sin_cos, CommandData *data) MOTEUS_CCM_ATTRIBUTE
    {
        CommandData zero_velocity; // 选择以零速为目标的控制方式

        zero_velocity.mode = kPosition;
        zero_velocity.position = std::numeric_limits<float>::quiet_NaN();
        zero_velocity.velocity = 0.0f;
        zero_velocity.timeout_s = std::numeric_limits<float>::quiet_NaN();

        PID::ApplyOptions apply_options;
        apply_options.kp_scale = 0.0f;
        apply_options.kd_scale = data->kd_scale;
        apply_options.ilimit_scale = 0.0f;

        ISR_DoPositionCommon(sin_cos, &zero_velocity, apply_options, self().config_.timeout_max_torque_Nm, 0.0f, 0.0f);
    }

    // 位置环
    void ISR_DoPositionCommon(const SinCos &sin_cos, CommandData *data, const PID::ApplyOptions &pid_options, float max_torque_Nm,
                              float feedforward_Nm, // 前馈力矩
                              float velocity) MOTEUS_CCM_ATTRIBUTE
    { // 位置、速度通常以圈数和圈每秒表示
        const int64_t absolute_relative_delta = self().absolute_relative_delta() << 32ll; // 绝对位置坐标与相对位置坐标之间的偏移量

        // 运动参数轨迹规划
        const float velocity_command = BldcServoPosition::UpdateCommand(&self().status_, &self().config_, &self().position_config_, &self().position_,
                                                                        absolute_relative_delta, self().rate_config_.period_s, data,
                                                                        velocity); // 目标速度

        // At this point, our control position and velocity are known.
        if (self().config_.fixed_voltage_mode || !std::isnan(data->fixed_voltage_override) ||
            !std::isnan(data->fixed_current_override)) { // 固定电压模式
            self().status_.position = static_cast<float>(static_cast<int32_t>(*self().status_.control_position_raw >> 32)) / 65536.0f;
            self().status_.velocity = velocity_command;

            if (!std::isnan(data->fixed_current_override)) { // 固定 D 轴电流控制
                ISR_DoCurrent(sin_cos, data->fixed_current_override, 0.0f, 0.0f, data->ignore_position_bounds);
            } else { // 固定 D 轴电压控制(类似V/F)
                const float fixed_voltage = std::isnan(data->fixed_voltage_override)
                                                ? self().config_.fixed_voltage_control_V +
                                                      (std::abs(self().status_.velocity) * self().v_per_hz_ * self().config_.bemf_feedforward)
                                                : data->fixed_voltage_override;
                ISR_DoVoltageDQ(sin_cos, fixed_voltage, 0.0f);
            }
            return;
        }

        // From this point, we require actual valid position.
        // 位置与编码器有效性检查
        if (!self().position_.position_relative_valid) {
            self().status_.mode = kFault;
            self().status_.fault = errc::kPositionInvalid;
            return;
        }
        if (self().position_.error != MotorPosition::Status::kNone) {
            self().status_.mode = kFault;
            self().status_.fault = errc::kEncoderFault;
            return;
        }

        // 速度误差死区(速度死区有助于降低低速抖动、静止噪声及高刚度关节的细微振荡)
        const float measured_velocity = velocity_command + Threshold(self().position_.velocity - velocity_command, -self().config_.velocity_threshold,
                                                                     self().config_.velocity_threshold);

        // 惯量前馈 T=Ja,加速度单位rev/s^2,T=2pi*Ja*
        const float inertia_feedforward_Nm = 2.0f * kPi * self().status_.control_acceleration * self().config_.inertia_feedforward;

        // 位置 PID 计算力矩
        const float unlimited_torque_Nm =
            (self().pid_position_.Apply(
                 (static_cast<int32_t>((self().position_.position_relative_raw - *self().status_.control_position_raw) >> 32) / 65536.0f), 0.0,
                 measured_velocity, velocity_command, self().rate_config_.period_s, pid_options) +
             feedforward_Nm + inertia_feedforward_Nm);

        // 位置误差和速度误差保护
        if (std::isfinite(self().config_.fault_position_error) && std::abs(self().status_.pid_position.error) > self().config_.fault_position_error) {
            self().status_.mode = kFault;
            self().status_.fault = errc::kPositionControlError;
            return;
        }
        if (std::isfinite(self().config_.fault_velocity_error) &&
            std::abs(self().status_.pid_position.error_rate) > self().config_.fault_velocity_error) {
            self().status_.mode = kFault;
            self().status_.fault = errc::kVelocityControlError;
            return;
        }

        // 最大力矩限幅
        const auto limited_torque_Nm_pair = LimitCode(unlimited_torque_Nm, -max_torque_Nm, max_torque_Nm, errc::kLimitMaxTorque, errc::kSuccess);
        const auto limited_torque_Nm = limited_torque_Nm_pair.first;

        // 记录力矩受限制
        if (limited_torque_Nm_pair.second != errc::kSuccess && self().status_.mode != kFault) {
            self().status_.fault = limited_torque_Nm_pair.second;
        }

        // 保存控制力矩及力矩误差
        self().control_.torque_Nm = limited_torque_Nm;
        self().status_.torque_error_Nm = self().status_.torque_Nm - self().control_.torque_Nm;

        // 力矩->Iq  G=T_out/T_rotor
        const float limited_q_A = torque_to_current(limited_torque_Nm * self().motor_position_config()->rotor_to_output_ratio); // 减速比

        // 齿槽补偿表线性插值(Ld-Lq不为0，存在磁阻力矩)
        { // 获取换相位置
            const auto *pos_config = self().motor_position_config();
            const auto commutation_source = pos_config->commutation_source;
            const float commutation_position = self().position_.sources[commutation_source].filtered_value * self().commutation_inv_cpr_;

            // 插值补偿位置电流
            auto sample = [&](const auto &table, float scale) {
                const int left_index = std::min<int>(table.size() - 1, static_cast<int>(table.size() * commutation_position));
                const int right_index = (left_index + 1) % table.size();
                const float comp_fraction =
                    (commutation_position - static_cast<float>(left_index) / table.size()) * static_cast<float>(table.size()); // 插值比例
                const float left_comp = table[left_index] * scale;
                const float right_comp = table[right_index] * scale;

                return (right_comp - left_comp) * comp_fraction + left_comp; // 线性插值
            };

            // q 补偿 Icomp=(1-f)C_L+f*C_R
            const float q_comp_A = sample(self().motor_.cogging_dq_comp, self().motor_.cogging_dq_scale);

            self().control_.q_comp_A = q_comp_A;
        }

        const float compensated_q_A = limited_q_A + self().control_.q_comp_A; // 补偿后 q

        // 未配置力矩常数时的电流保护
        const float q_A =
            is_torque_constant_configured() ? compensated_q_A : Limit(compensated_q_A, -kMaxUnconfiguredCurrent, kMaxUnconfiguredCurrent);

        // Pre-emptive regen d-axis injection.
        //
        // When regenerating and the estimated regen power exceeds
        // max_regen_power_W, inject d-axis current to dissipate the
        // excess as I^2*R in the windings.  This acts before bus voltage
        // rises, unlike voltage-feedback flux braking.
        // 再生制动->-Id
        const float preemptive_d_A = [&]() MOTEUS_CCM_ATTRIBUTE {
            if (!std::isfinite(self().config_.max_regen_power_W)) {
                return 0.0f;
            }

            const float velocity = self().position_.velocity;
            // Only active during regeneration (braking opposes motion).
            if (velocity * q_A >= 0.0f) {
                return 0.0f;
            } // 速度v 电流Iq=>四象限

            // P_regen = |q_A| * Kt * |ω_rotor|
            // velocity is in output frame; convert to rotor frame.
            // (Kt already includes the 3/2 factor for 3-phase torque.)
            // 输出轴速度->转子速度
            const float rotor_velocity = velocity * self().inv_rotor_to_output_ratio_;

            // 回馈功率 P=T*Wm
            const float regen_power = std::abs(q_A) * torque_constant_ * std::abs(rotor_velocity) * k2Pi;

            // 超出的再生功率
            const float excess = regen_power - self().config_.max_regen_power_W;
            if (excess <= 0.0f) {
                return 0.0f;
            }

            // P_dissipated = 1.5 * d² * R  →  d = sqrt(P / (1.5 * R))
            return -std::sqrt(excess / (1.5f * self().motor_.resistance_ohm)); // Id
        }();

        // Voltage-feedback flux braking
        //
        // Alway use negative d-axis current.  The I^2*R dissipation is
        // the same regardless of sign, but negative d_A weakens the field
        // rather than strengthening it, which avoids consuming voltage
        // headroom at any speed and composes naturally with field
        // weakening.  Both are negative, and there is no discontinuity at
        // the base-speed crossing.
        // 母线电压磁通制动->-Id
        const float fb_d_A = [&]() MOTEUS_CCM_ATTRIBUTE {
            const auto error = (self().status_.filt_1ms_bus_V - flux_brake_min_voltage_);

            if (error <= 0.0f) {
                return 0.0f;
            }

            return -(error / self().config_.flux_brake_resistance_ohm); // 反馈电流Id
        }();

        // Use whichever is more negative (stronger).
        const float d_A = std::min(preemptive_d_A, fb_d_A); // 再生制动、母线磁通制动

        if (d_A != 0.0f && self().status_.mode != kFault) {
            self().status_.fault = errc::kLimitFluxBraking;
        }

        // 电流环
        ISR_DoCurrent(sin_cos, d_A, q_A, velocity_command * self().inv_rotor_to_output_ratio_, data->ignore_position_bounds);
    }

    // 超位置边界处理
    void ISR_DoStayWithinBounds(const SinCos &sin_cos, CommandData *data) MOTEUS_CCM_ATTRIBUTE
    {
        // 当前位置是否越界
        const auto target_position = [&]() MOTEUS_CCM_ATTRIBUTE -> std::optional<float> {
            if (!std::isnan(data->bounds_min) && self().position_.position < data->bounds_min) {
                return data->bounds_min;
            }
            if (!std::isnan(data->bounds_max) && self().position_.position > data->bounds_max) {
                return data->bounds_max;
            }
            return {};
        }();

        if (!target_position) { // 未越界
            self().status_.pid_position.Clear();
            self().status_.control_position_raw = {};
            self().status_.control_position = std::numeric_limits<float>::quiet_NaN();
            self().status_.control_velocity = {};
            self().status_.control_acceleration = {};

            PID::ApplyOptions apply_options;
            apply_options.kp_scale = 0.0;
            apply_options.kd_scale = 0.0;
            apply_options.ilimit_scale = 0.0;

            ISR_DoPositionCommon(sin_cos, data, apply_options, data->max_torque_Nm, data->feedforward_Nm, 0.0f); // 未越界不等于电机完全停止输出力矩
            return;
        }

        // Control position to whichever bound we are currently violating.
        // 将电机位置控制到当前正在违反的边界位置
        PID::ApplyOptions apply_options;
        apply_options.kp_scale = data->kp_scale;
        apply_options.kd_scale = data->kd_scale;
        apply_options.ilimit_scale = data->ilimit_scale;

        // 绝对位置与相对位置的偏移
        const int64_t absolute_relative_delta = self().absolute_relative_delta() << 32ll;

        // 边界位置转换为相对位置
        data->position_relative_raw = MotorPosition::FloatToInt(*target_position) - absolute_relative_delta;
        data->velocity = 0.0; // 产生使电机返回边界的控制力矩
        self().status_.control_position_raw = data->position_relative_raw;
        self().status_.control_position = *target_position;
        self().status_.control_velocity = 0.0f;
        self().status_.control_acceleration = 0.0f;

        // 位置控制函数
        ISR_DoPositionCommon(sin_cos, data, apply_options, data->max_torque_Nm, data->feedforward_Nm, 0.0f);
    }

    // 开环拖动 虚拟电角度
    void ISR_DoVoltageFOC(BldcServoCommandData *data) MOTEUS_CCM_ATTRIBUTE
    {
        // kVoltageFoc commutates from a host commanded theta_rate rather
        // than an encoder, so it is subject to the
        // kMaxSyntheticThetaElectricalHz limit.
        data->theta_rate = Limit(data->theta_rate, -kMaxVoltageFocThetaRate, kMaxVoltageFocThetaRate);
        data->theta += data->theta_rate * self().rate_config_.period_s;
        SinCos sc = self().cordic(RadiansToQ31(data->theta)); // 电角度的正弦与余弦值

        const float max_voltage = (0.5f - self().rate_config_.min_pwm) * self().status_.filt_bus_V * kSvpwmRatio;

        InverseDqTransform idt(sc, Limit(data->voltage, -max_voltage, max_voltage), 0);
        ISR_DoBalancedVoltageControl(Vec3{idt.a, idt.b, idt.c}); // 零序注入
    }

    // 分阶段停止
    void ISR_DoStopped(const SinCos &sin_cos) MOTEUS_CCM_NOINLINE_ATTRIBUTE
    {
        if (self().status_.cooldown_count) {
            if (self().status_.cooldown_count > self().config_.cooldown_brake) {
                ISR_DoCurrent(sin_cos, 0.0f, 0.0f, 0.0f, false); // 零电流闭环控制
            } else {
                self().DoHiz(); // 功率桥进入高阻态
            }
            self().status_.cooldown_count--;
            return;
        }

        self().DoHardStop(); // 执行硬停止

        self().status_.power_W = 0.0f;
        self().status_.fw.id_A = 0.0f;
    }

    // 位置超时处理
    void ISR_DoPositionTimeout(const SinCos &sin_cos, CommandData *data) MOTEUS_CCM_ATTRIBUTE
    {
        if (self().config_.timeout_mode == kStopped) {
            ISR_DoStopped(sin_cos);
        } else if (self().config_.timeout_mode == kPosition) {
            CommandData timeout_data;
            timeout_data.mode = kPosition;
            timeout_data.position = std::numeric_limits<float>::quiet_NaN();
            timeout_data.velocity_limit = self().config_.default_velocity_limit;
            timeout_data.accel_limit = self().config_.default_accel_limit;
            timeout_data.timeout_s = std::numeric_limits<float>::quiet_NaN();

            PID::ApplyOptions apply_options;
            ISR_DoPositionCommon(sin_cos, &timeout_data, apply_options, timeout_data.max_torque_Nm, 0.0f, 0.0f);
        } else if (self().config_.timeout_mode == kZeroVelocity) {
            ISR_DoZeroVelocity(sin_cos, data);
        } else if (self().config_.timeout_mode == kBrake) {
            self().DoBrake(); // 上桥全关，下桥全开
        } else {
            ISR_DoStopped(sin_cos);
        }
    }

    // 电感测量
    void ISR_DoMeasureInductance(const SinCos &sin_cos, CommandData *data) MOTEUS_CCM_ATTRIBUTE
    {
        const int8_t old_sign = self().status_.meas_ind_phase > 0 ? 1 : -1; // 记录上一次激励方向
        const float old_sign_float = old_sign > 0 ? 1.0f : -1.0f; // 电流方向

        // 更新激励相位及方向计数：方波式激励
        self().status_.meas_ind_phase += -old_sign;
        if (self().status_.meas_ind_phase == 0) {
            self().status_.meas_ind_phase = -old_sign * data->meas_ind_period;
        }

        // 电压偏移量(正负激励不再完全对称)
        const float offset = std::isfinite(data->fixed_voltage_override) ? data->fixed_voltage_override : 0.0f;

        // 本周期可用的最大电压
        const float max_V = (0.5f - self().rate_config_.min_pwm) * self().status_.filt_bus_V * kSvpwmRatio;

        // 方波激励
        const float excitation = data->d_V * (self().status_.meas_ind_phase > 0 ? 1.0f : -1.0f);

        if (data->meas_ind_axis == 0) { // D 轴激励
            // D-axis excitation (default behavior).
            const float d_V = Limit(offset + excitation, -max_V, max_V);

            // 累积 D 轴电流变化量
            self().status_.meas_ind_integrator += (self().status_.d_A - self().status_.meas_ind_old_d_A) * old_sign_float;
            self().status_.meas_ind_old_d_A = self().status_.d_A;

            // 零序注入
            ISR_DoBalancedVoltageControl(ISR_CalculatePhaseVoltage(sin_cos, d_V, 0.0f));
        } else { // Q 轴激励
            // Q-axis excitation: apply excitation on q-axis, keep d-axis
            // offset to hold rotor position.
            const float d_V = Limit(offset, -max_V, max_V);
            const float q_V = Limit(excitation, -max_V, max_V);

            // 累积 Q 轴电流变化量
            self().status_.meas_ind_integrator += (self().status_.q_A - self().status_.meas_ind_old_q_A) * old_sign_float;
            self().status_.meas_ind_old_q_A = self().status_.q_A;

            ISR_DoBalancedVoltageControl(ISR_CalculatePhaseVoltage(sin_cos, d_V, q_V));
        }
    }

    // 校准
    void ISR_StartCalibrating() MOTEUS_CCM_ATTRIBUTE
    {
        isr_motor_position_epoch_ = self().position_.epoch;
        self().status_.mode = kEnabling;
        self().StartCalibrating();
    }

    // 运行模式切换管理函数
    void ISR_MaybeChangeMode(CommandData *data) MOTEUS_CCM_ATTRIBUTE
    {
        switch (data->mode) { // 上层请求进入的目标模式
        case kNumModes:
        case kFault:
        case kCalibrating:
        case kCalibrationComplete: {
            MJ_ASSERT(false);
            return;
        }
        case kStopped: {
            self().status_.mode = kStopped; // 电机当前实际运行模式
            return;
        }
        case kEnabling: {
            return;
        }
        case kPwm:
        case kVoltage:
        case kVoltageFoc:
        case kVoltageDq:
        case kCurrent:
        case kPosition:
        case kPositionTimeout:
        case kZeroVelocity:
        case kStayWithinBounds:
        case kMeasureInductance:
        case kBrake: {
            switch (self().status_.mode) {
            case kNumModes: {
                MJ_ASSERT(false);
                return;
            }
            case kFault: {
                return;
            }
            case kStopped: {
                ISR_StartCalibrating();
                return;
            }
            case kEnabling: // 仍处于使能过渡阶段
            case kCalibrating: { // 仍处于启动校准阶段
                return;
            }
            case kCalibrationComplete: {
                // We only care if the epoch changes while we are actively
                // controlling.  By definition, if we are just exiting the
                // pre-startup calibration phase, we are not yet actively
                // controlling.  Thus any epoch changes that happen before
                // then are "not our problem".
                isr_motor_position_epoch_ = self().position_.epoch;
                [[fallthrough]];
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
                if ((data->mode == kPosition || data->mode == kStayWithinBounds) && !data->ignore_position_bounds &&
                    ISR_IsOutsideLimits()) { // 请求位置控制 或 请求边界约束控制
                    self().status_.mode = kFault;
                    self().status_.fault = errc::kStartOutsideLimit;
                } else if ((data->mode == kPosition || data->mode == kStayWithinBounds) && !data->ignore_position_bounds && ISR_InvalidLimits()) {
                    self().status_.mode = kFault;
                    self().status_.fault = errc::kInvalidLimits;
                } else { // 通过检查后，切换模式
                    self().status_.mode = data->mode;
                    ISR_ClearPid(kAlwaysClear);
                    ISR_InitializePidForBemf();
                }

                if (data->mode == kMeasureInductance) {
                    self().status_.meas_ind_phase = 0;
                    self().status_.meas_ind_integrator = 0.0f;
                    self().status_.meas_ind_old_d_A = self().status_.d_A;
                    self().status_.meas_ind_old_q_A = self().status_.q_A;
                }

                return;
            }
            case kPositionTimeout: {
                return;
            }
            }
        }
        }
    }

    // FOC算法
    void ISR_DoControl(const SinCos &sin_cos, CommandData *data) MOTEUS_CCM_ATTRIBUTE
    {
        old_d_V_ = self().control_.d_V; // 1、保存上一个周期的 D/Q 电压
        old_q_V_ = self().control_.q_V;

        self().control_.Clear();

        // 2、更新指令超时时间
        if (!std::isnan(self().status_.timeout_s) && self().status_.timeout_s > 0.0f) {
            self().status_.timeout_s = std::max(0.0f, self().status_.timeout_s - self().rate_config_.period_s);
        }

        // See if we need to update our current mode.
        if (data->mode != self().status_.mode) { // 3、处理模式切换
            ISR_MaybeChangeMode(data);
        }

        // Handle our persistent fault conditions.
        // 4、检查故障
        if (self().status_.mode != kStopped && self().status_.mode != kFault) {
            if (self().motor_driver_fault()) {
                self().status_.mode = kFault;
                self().status_.fault = errc::kMotorDriverFault;
            }
            if (self().status_.bus_V > self().config_.max_voltage) {
                self().status_.mode = kFault;
                self().status_.fault = errc::kOverVoltage;
            }
            if (self().status_.bus_V < 4.0f) {
                self().status_.mode = kFault;
                self().status_.fault = errc::kUnderVoltage;
            }
            if (fet_derate_fraction_ > 1.0f) { // 降额比例>1
                self().status_.mode = kFault;
                self().status_.fault = fet_derate_fault_;
            }
            if (std::isfinite(self().config_.motor_fault_temperature) && self().status_.filt_motor_temp_C > self().config_.motor_fault_temperature) {
                self().status_.mode = kFault;
                self().status_.fault = errc::kMotorOverTemperature;
            }
        }

        if ((self().status_.mode == kPosition || self().status_.mode == kStayWithinBounds) && !std::isnan(self().status_.timeout_s) &&
            self().status_.timeout_s <= 0.0f) {
            self().status_.mode = kPositionTimeout;
        }

        // Ensure unused PID controllers have zeroed state.
        ISR_ClearPid(kClearIfMode);

        if (self().status_.mode != kFault) {
            self().status_.fault = errc::kSuccess;
        }

        if (current_control()) {
            self().status_.cooldown_count = self().config_.cooldown_cycles;
        } else if (torque_on()) {
            self().status_.cooldown_count = self().config_.cooldown_brake;
        }

        switch (self().status_.mode) { // 5、根据模式执行控制
        case kNumModes:
        case kStopped: {
            ISR_DoStopped(sin_cos);
            break;
        }
        case kFault: {
            ISR_DoStopped(sin_cos);
            break;
        }
        case kEnabling: {
            break;
        }
        case kCalibrating: {
            self().DoCalibrating();
            break;
        }
        case kCalibrationComplete: {
            break;
        }
        case kPwm: {
            ISR_DoPwmControl(data->pwm);
            break;
        }
        case kVoltage: {
            ISR_DoBalancedVoltageControl(data->phase_v);
            break;
        }
        case kVoltageFoc: {
            ISR_DoVoltageFOC(data);
            break;
        }
        case kVoltageDq: {
            ISR_DoVoltageDQCommand(sin_cos, data->d_V, data->q_V);
            break;
        }
        case kCurrent: {
            ISR_DoCurrent(sin_cos, data->i_d_A, data->i_q_A, 0.0f, data->ignore_position_bounds);
            break;
        }
        case kPosition: {
            ISR_DoPosition(sin_cos, data);
            break;
        }
        case kPositionTimeout: {
            ISR_DoPositionTimeout(sin_cos, data);
            break;
        }
        case kZeroVelocity: {
            ISR_DoZeroVelocity(sin_cos, data);
            break;
        }
        case kStayWithinBounds: {
            ISR_DoStayWithinBounds(sin_cos, data);
            break;
        }
        case kMeasureInductance: {
            ISR_DoMeasureInductance(sin_cos, data);
            break;
        }
        case kBrake: {
            self().DoBrake();
            break;
        }
        }
    }

protected:
    // 返回派生类实例，供控制算法访问其状态
    Impl &self()
    {
        return static_cast<Impl &>(*this);
    }
    // 返回派生类实例，供控制算法访问其状态
    const Impl &self() const
    {
        return static_cast<const Impl &>(*this);
    }

    // 按当前控制频率初始化滤波器系数
    // pwm_rate_hz：PWM 的开关频率，单位为赫兹
    void InitControlFilters(float pwm_rate_hz)
    {
        max_velocity_filter_ = ExponentialFilter(pwm_rate_hz, 10.0f);
        base_velocity_filter_ = ExponentialFilter(pwm_rate_hz, 5.0f);
        fw_id_filter_ = ExponentialFilter(pwm_rate_hz, self().config_.fw.bandwidth_hz);
        slow_bus_v_filter_ = ExponentialFilter(pwm_rate_hz, 2.0f);
        fast_bus_v_filter_ = ExponentialFilter(pwm_rate_hz, 1000.0f);
    }

    float v_per_hz_ = 0.0f; // 与每赫兹转速对应的反电动势系数
    float lambda_m_ = 0.0f; // 用于电压模型的永磁体磁链

    // Precomputed constants used by the FW base velocity quadratic in
    // ISR_CalculateDerivedQuantities.
    // 反电动势与速度之比的平方，供速度边界计算复用
    float v_per_hz_squared_ = 0.0f; // v_per_hz^2
    // pi 磁极数 Lq
    float pi_poles_Lq_ = 0.0f; // kPi * poles * inductance_q_H
    // 两倍 Rv 每，单位为赫兹
    float two_R_v_per_hz_ = 0.0f; // 2 * R * v_per_hz
    // R 平方
    float R_squared_ = 0.0f; // R^2
    // 将可用母线电压折算为弱磁模型有效电压的系数
    float fw_V_eff_factor_ = 0.0f; // max_voltage_ratio * target_modulation * 0.5
    // 半最大电压比值除以 v 每，单位为赫兹
    float half_max_voltage_ratio_over_v_per_hz_ = 0.0f; // max_voltage_ratio * 0.5 / v_per_hz
    // 将母线电压折算为可用电压幅值的系数
    float max_V_factor_ = 0.0f; // max_voltage_ratio * kSvpwmRatio * 0.5 (multiplied by filt_bus_V for max_V)
    // 弱磁最大电流
    float fw_max_current_A_ = 0.0f; // fw.max_current_ratio * max_current_A
    // 在弱磁电流上限处预先计算的特征电流
    float fw_id_char_at_max_current_ = 0.0f; // lambda_m / L_d(-fw_max_current_A_)
    // 半除以 R
    float half_over_R_ = 0.0f; // 0.5 / resistance_ohm (multiplied by filt_bus_V for Imax voltage limit)
    // 电路板最大速度系数
    float board_max_velocity_factor_ =
        0.0f; // 0.5 * (max_voltage - kBoardVoltageMargin) / v_per_hz (multiplied by rotor_to_output_ratio for board_max_velocity)
    // 合成电角度转子上限，单位为赫兹
    float max_synthetic_theta_rotor_hz_ =
        0.0f; // kMaxSyntheticThetaElectricalHz * 2 / poles (multiplied by rotor_to_output_ratio for the synthetic theta velocity limit)
    // 换相倒数每圈计数
    float commutation_inv_cpr_ = 0.0f; // 1 / commutation source cpr (avoids u32->float convert and divide every ISR)
    // Cached torque model — reconstructed in UpdateDerivedMotorConstants
    // so the per-call setup (including reciprocals) stays out of the
    // ISR hot path.
    TorqueModel torque_model_; // 转矩模型

    // 1 / rotor_to_output_ratio — computed once per ISR in
    // ISR_CalculateDerivedQuantities and reused by later stages that
    // would otherwise divide by rotor_to_output_ratio repeatedly.
    // Not precomputed at config time because motor_position config
    // changes do not trigger UpdateDerivedMotorConstants.
    float inv_rotor_to_output_ratio_ = 0.0f; // 输出轴转数与转子转数之比的倒数

    SimplePI::Config pid_d_config_; // d 轴电流控制器的增益配置
    SimplePI::Config pid_q_config_; // q 轴电流控制器的增益配置
    float pid_dq_w_ = 0.0f; // 电流环带宽对应的角频率，单位为弧度每秒

    ExponentialFilter max_velocity_filter_; // 速度滤波上限
    ExponentialFilter base_velocity_filter_; // 基准速度滤波
    ExponentialFilter fw_id_filter_; // 平滑弱磁直轴电流设定值的滤波器
    ExponentialFilter slow_bus_v_filter_; // 慢速母线 v 滤波
    ExponentialFilter fast_bus_v_filter_; // 快速母线 v 滤波

    // Previous ISR's applied d/q voltages, used for the power
    // accounting that runs one step behind the current command.
    float old_d_V_ = 0.0f; // 更新前的 d，单位为伏特
    float old_q_V_ = 0.0f; // 更新前的 q，单位为伏特
};

} // namespace moteus
