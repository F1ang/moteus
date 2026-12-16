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
#include <optional>

#include "mjlib/base/visitor.h"

#include "fw/error.h"
#include "fw/measured_hw_rev.h"
#include "fw/pid.h"
#include "fw/simple_pi.h"

namespace moteus
{

struct Vec3 { // 三相数据结构
    float a = 0.0f; // A 相分量
    float b = 0.0f; // B 相分量
    float c = 0.0f; // C 相分量

    template <typename Archive>
    // 通过归档器 ar 逐项访问可序列化的字段
    void Serialize(Archive *ar)
    {
        ar->Visit(MJ_NVP(a));
        ar->Visit(MJ_NVP(b));
        ar->Visit(MJ_NVP(c));
    }
};

struct FieldWeakeningConfig { // 弱磁控制
    bool enable = false; // 使能
    float modulation_margin = 0.15f; // 调制电压预留裕量

    // The cutoff frequency for the low-pass filter on the FW Id
    // command.  This limits how fast the field weakening current can
    // change.
    float bandwidth_hz = 100.0f; // 弱磁电流指令低通滤波带宽

    float max_current_ratio = 0.5f; // 最大弱磁电流比例

    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(enable));
        a->Visit(MJ_NVP(modulation_margin));
        a->Visit(MJ_NVP(bandwidth_hz));
        a->Visit(MJ_NVP(max_current_ratio));
    }
};

struct FieldWeakeningStatus { // 弱磁状态
    float id_A = 0.0f; // 标识，单位为安培
    // Characteristic current psi_m / L_d, computed per-cycle from the
    // dynamic D-axis inductance.
    float id_char = 0.0f; // 用磁链除以有效电感得到的特征电流

    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(id_A));
        a->Visit(MJ_NVP(id_char));
    }
};

enum BldcServoMode { // 电机状态机
    // In this mode, the entire motor driver will be disabled.
    //
    // When exiting this state, the current offset will be
    // recalibrated.
    kStopped = 0,

    // This stage cannot be commanded directly, but will be entered
    // upon any fault.  Here, the motor driver remains enabled, but
    // the output stage power is removed.  The only valid transition
    // from this state is to kStopped.
    kFault = 1,

    // This mode may not be commanded directly.  It is used when
    // transitioning from kStopped to another mode.
    kEnabling = 2,

    // This mode may not be commanded directly, but is used when
    // transitioning from kStopped to another mode.
    kCalibrating = 3,

    // This mode may not be commanded directly, but is used when
    // transitioning from kStopped to another mode.
    kCalibrationComplete = 4,

    // Directly control the PWM of all 3 phases.
    kPwm = 5,

    // Control the voltage of all three phases
    kVoltage = 6,

    // Control the phase and voltage magnitude
    kVoltageFoc = 7,

    // Control d and q voltage
    kVoltageDq = 8,

    // Control d and q current
    kCurrent = 9,

    // Control absolute position
    kPosition = 10,

    // This state can be commanded directly, and will also be entered
    // automatically upon a watchdog timeout from kPosition.  When in
    // this state, the controller will apply the selected fallback
    // control mode.
    //
    // The only way to exit this state is through a stop command.
    kPositionTimeout = 11,

    // Control to zero velocity through a derivative only version of
    // the position mode.
    kZeroVelocity = 12,

    // This applies the PID controller only to stay within a
    // particular position region, and applies 0 torque when within
    // that region.
    kStayWithinBounds = 13,

    // This mode applies a fixed voltage square waveform to measure
    // inductance.  The meas_ind_axis field selects whether the D or Q
    // axis is excited.
    kMeasureInductance = 14,

    // All phases are pulled to ground.
    kBrake = 15,

    kNumModes,
};

struct BldcServoStatus { // 电机运行数据检测
    BldcServoMode mode = kStopped; // 模式
    errc fault = errc::kSuccess; // 故障

    // ADC 原始采样数据
    uint16_t adc_cur1_raw = 0;
    uint16_t adc_cur2_raw = 0; // ADC 电流 2 原始
    uint16_t adc_cur3_raw = 0; // ADC 电流 3 原始
    uint16_t adc_voltage_sense_raw = 0; // ADC 电压检测原始
    uint16_t adc_fet_temp_raw = 0; // ADCMOS 管温度原始
    uint16_t adc_motor_temp_raw = 0; // ADC 电机温度原始

    // 三相电流及偏置
    uint16_t adc_cur1_offset = 2048;
    uint16_t adc_cur2_offset = 2048; // ADC 电流 2 偏移量
    uint16_t adc_cur3_offset = 2048; // ADC 电流 3 偏移量

    float cur1_A = 0.0f; // 电流 1，单位为安培
    float cur2_A = 0.0f; // 电流 2，单位为安培
    float cur3_A = 0.0f; // 电流 3，单位为安培

    float electrical_theta = 0.0f; // 电气电角度

    float bus_V = 0.0f; // 母线电压，单位为伏特
    float filt_bus_V = std::numeric_limits<float>::quiet_NaN(); // 滤波后母线，单位为伏特
    float filt_1ms_bus_V = std::numeric_limits<float>::quiet_NaN(); // 滤波后 1 毫秒母线，单位为伏特
    float fet_temp_C = 0.0f; // 功率级温度，单位为摄氏度
    // 滤波后 MOS 管温度，单位为摄氏度
    float filt_fet_temp_C = std::numeric_limits<float>::quiet_NaN();
    float motor_temp_C = 0.0f; // 电机温度，单位为摄氏度
    float filt_motor_temp_C = std::numeric_limits<float>::quiet_NaN(); // 滤波后电机温度，单位为摄氏度

    float inductance_d_H = 0.0f; // 电感 d，单位为亨利

    float d_A = 0.0f; // d 轴电流，单位为安培
    float q_A = 0.0f; // q 轴电流，单位为安培

    // 机械运动状态
    float position = 0.0f;
    float velocity = 0.0f; // 速度
    float torque_Nm = 0.0f; // 转矩，单位为牛米
    float power_W = 0.0f; // 电功率，单位为瓦特

    float velocity_filt = 0.0f; // 速度滤波后

    // PID 状态
    SimplePI::State pid_d;
    SimplePI::State pid_q; // q 轴电流控制器的状态
    PID::State pid_position; // PID 位置

    // This is measured in the same units as MotorPosition's integral
    // units, which is 48 bits to represent 1.0 unit of output
    // revolution.
    std::optional<int64_t> control_position_raw; // 轨迹位置
    float control_position = std::numeric_limits<float>::quiet_NaN(); // 轨迹规划器当前的位置设定值
    std::optional<float> control_velocity; // 轨迹规划器当前的速度设定值
    float control_acceleration = 0.0f; // 控制加速度
    float timeout_s = 0.0; // 超时，单位为秒
    bool trajectory_done = false; // 轨迹完成

    float motor_max_velocity = 0.0f; // 电机模型计算出的速度上限
    float motor_base_velocity = 0.0f; // 电机基准速度
    float max_power_W = 0.0f; // 功率上限，单位为瓦特
    float effective_max_current_A = 0.0f; // 有效最大电流，单位为安培

    FieldWeakeningStatus fw; // 弱磁控制所用的数据

    float torque_error_Nm = 0.0f; // 转矩误差，单位为牛米

    float sin = 0.0f; // 正弦
    float cos = 0.0f; // 余弦
    uint16_t cooldown_count = 0; // 冷却计数
    uint32_t final_timer = 0; // 最终定时器
    uint32_t total_timer = 0; // 总定时器

    float meas_ind_old_d_A = 0.0f; // 测量电感先前 d，单位为安培
    float meas_ind_old_q_A = 0.0f; // 测量电感先前 q，单位为安培
    int8_t meas_ind_phase = 0; // 测量电感相位
    float meas_ind_integrator = 0.0f; // 测量电感积分器

#ifdef MOTEUS_PERFORMANCE_MEASURE
    struct Dwt { // 性能测量(如:ps -a)
        uint32_t adc_done = 0; // ADC 完成
        uint32_t start_pos_sample = 0; // 编码器采样处理耗时
        uint32_t done_pos_sample = 0; // 完成位置采样
        uint32_t done_temp_sample = 0; // 完成温度采样
        uint32_t sense = 0; // 检测
        uint32_t curstate = 0; // 标记计算电流状态时刻的周期计数
        uint32_t control_sel_mode = 0; // 控制选择模式
        uint32_t control_done_pos = 0; // 控制完成位置
        uint32_t control_done_cur = 0; // 控制完成电流
        uint32_t control = 0; // 控制
        uint32_t done = 0; // 完成

        template <typename Archive>
        // 通过归档器 a 逐项访问可序列化的字段
        void Serialize(Archive *a)
        {
            a->Visit(MJ_NVP(adc_done));
            a->Visit(MJ_NVP(start_pos_sample));
            a->Visit(MJ_NVP(done_pos_sample));
            a->Visit(MJ_NVP(done_temp_sample));
            a->Visit(MJ_NVP(sense));
            a->Visit(MJ_NVP(curstate));
            a->Visit(MJ_NVP(control_sel_mode));
            a->Visit(MJ_NVP(control_done_pos));
            a->Visit(MJ_NVP(control_done_cur));
            a->Visit(MJ_NVP(control));
            a->Visit(MJ_NVP(done));
        }
    };

    Dwt dwt; // 用于测量控制循环各阶段耗时的周期计数数据
#endif

    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(mode));
        a->Visit(MJ_NVP(fault));

        a->Visit(MJ_NVP(adc_cur1_raw));
        a->Visit(MJ_NVP(adc_cur2_raw));
        a->Visit(MJ_NVP(adc_cur3_raw));
        a->Visit(MJ_NVP(adc_voltage_sense_raw));
        a->Visit(MJ_NVP(adc_fet_temp_raw));
        a->Visit(MJ_NVP(adc_motor_temp_raw));

        a->Visit(MJ_NVP(adc_cur1_offset));
        a->Visit(MJ_NVP(adc_cur2_offset));
        a->Visit(MJ_NVP(adc_cur3_offset));

        a->Visit(MJ_NVP(cur1_A));
        a->Visit(MJ_NVP(cur2_A));
        a->Visit(MJ_NVP(cur3_A));
        a->Visit(MJ_NVP(electrical_theta));

        a->Visit(MJ_NVP(bus_V));
        a->Visit(MJ_NVP(filt_bus_V));
        a->Visit(MJ_NVP(filt_1ms_bus_V));
        a->Visit(MJ_NVP(fet_temp_C));
        a->Visit(MJ_NVP(filt_fet_temp_C));
        a->Visit(MJ_NVP(motor_temp_C));
        a->Visit(MJ_NVP(filt_motor_temp_C));

        a->Visit(MJ_NVP(inductance_d_H));

        a->Visit(MJ_NVP(d_A));
        a->Visit(MJ_NVP(q_A));

        a->Visit(MJ_NVP(position));
        a->Visit(MJ_NVP(velocity));
        a->Visit(MJ_NVP(torque_Nm));
        a->Visit(MJ_NVP(power_W));

        a->Visit(MJ_NVP(velocity_filt));

        a->Visit(MJ_NVP(pid_d));
        a->Visit(MJ_NVP(pid_q));
        a->Visit(MJ_NVP(pid_position));

        a->Visit(MJ_NVP(control_position_raw));
        a->Visit(MJ_NVP(control_position));
        a->Visit(MJ_NVP(control_velocity));
        a->Visit(MJ_NVP(control_acceleration));
        a->Visit(MJ_NVP(timeout_s));
        a->Visit(MJ_NVP(trajectory_done));

        a->Visit(MJ_NVP(motor_max_velocity));
        a->Visit(MJ_NVP(motor_base_velocity));
        a->Visit(MJ_NVP(max_power_W));
        a->Visit(MJ_NVP(effective_max_current_A));
        a->Visit(MJ_NVP(fw));
        a->Visit(MJ_NVP(torque_error_Nm));

        a->Visit(MJ_NVP(sin));
        a->Visit(MJ_NVP(cos));
        a->Visit(MJ_NVP(cooldown_count));
        a->Visit(MJ_NVP(final_timer));
        a->Visit(MJ_NVP(total_timer));

        a->Visit(MJ_NVP(meas_ind_old_d_A));
        a->Visit(MJ_NVP(meas_ind_old_q_A));
        a->Visit(MJ_NVP(meas_ind_phase));
        a->Visit(MJ_NVP(meas_ind_integrator));

#ifdef MOTEUS_PERFORMANCE_MEASURE
        a->Visit(MJ_NVP(dwt));
#endif
    }
};

// ->ISR_DoControl()
struct BldcServoCommandData {
    BldcServoMode mode = kStopped; // 模式

    // For kPwm mode.
    // PWM 接口或其配置
    Vec3 pwm; // 0-1.0

    // For kVoltage mode
    Vec3 phase_v; // 三相电压

    // For kVoltageFoc
    float theta = 0.0f; // 电角度
    float voltage = 0.0f; // 电压
    float theta_rate = 0.0f; // 电角度速率

    // For kVoltageDq and kMeasureInductance
    float d_V = 0.0f; // d 轴电压，单位为伏特
    float q_V = 0.0f; // q 轴电压，单位为伏特

    // For kFoc mode.
    float i_d_A = 0.0f; // d 轴电流，单位为安培
    float i_q_A = 0.0f; // q 轴电流，单位为安培

    // For kPosition mode
    // 位置
    float position = 0.0f; // kNaN means start at the current position.
    float velocity = 0.0f; // 速度

    // This should not be set by callers, but is used internally.
    // data->position_relative_raw 目标位置, position->position_relative_raw 实际位置
    // control_position_raw 规划位置  (实际位置闭环跟踪规划位置)
    std::optional<int64_t> position_relative_raw;

    float max_torque_Nm = 100.0f; // 最大转矩
    float stop_position = std::numeric_limits<float>::quiet_NaN(); // 停止位置

    // This should not be set by callers, but is used internally.
    std::optional<int64_t> stop_position_relative_raw; // 停止位置相对原始

    float feedforward_Nm = 0.0f; // 转矩前馈

    float kp_scale = 1.0f; // 位置比例增益缩放
    float kd_scale = 1.0f; // 位置微分增益缩放
    float ilimit_scale = 1.0f; // 积分限幅缩放

    float velocity_limit = std::numeric_limits<float>::quiet_NaN(); // 速度限制
    float accel_limit = std::numeric_limits<float>::quiet_NaN(); // 加速度限制

    // If not NaN, temporarily operate in fixed voltage mode.
    // 覆盖正常控制计算得到的电压目标
    float fixed_voltage_override = std::numeric_limits<float>::quiet_NaN();
    // 覆盖正常控制计算得到的电流目标
    float fixed_current_override = std::numeric_limits<float>::quiet_NaN();
    bool ignore_position_bounds = false; // 忽略位置边界

    float timeout_s = 0.0f; // 超时，单位为秒

    // For kStayWithinBounds
    float bounds_min = 0.0f; // 边界最小
    float bounds_max = 0.0f; // 边界最大

    // For kMeasureInductance
    int8_t meas_ind_period = 4; // 测量电感周期
    // 0 = d-axis (default), 1 = q-axis
    int8_t meas_ind_axis = 0; // 测量电感轴

    /////// NOT SERIALIZED
    bool synthetic_theta = false; // 合成电角度

    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(mode));

        a->Visit(MJ_NVP(pwm));

        a->Visit(MJ_NVP(phase_v));

        a->Visit(MJ_NVP(theta));
        a->Visit(MJ_NVP(voltage));
        a->Visit(MJ_NVP(theta_rate));

        a->Visit(MJ_NVP(d_V));
        a->Visit(MJ_NVP(q_V));

        a->Visit(MJ_NVP(i_d_A));
        a->Visit(MJ_NVP(i_q_A));

        a->Visit(MJ_NVP(position));
        a->Visit(MJ_NVP(velocity));
        a->Visit(MJ_NVP(position_relative_raw));
        a->Visit(MJ_NVP(max_torque_Nm));
        a->Visit(MJ_NVP(stop_position));
        a->Visit(MJ_NVP(stop_position_relative_raw));
        a->Visit(MJ_NVP(feedforward_Nm));
        a->Visit(MJ_NVP(kp_scale));
        a->Visit(MJ_NVP(kd_scale));
        a->Visit(MJ_NVP(ilimit_scale));
        a->Visit(MJ_NVP(velocity_limit));
        a->Visit(MJ_NVP(accel_limit));
        a->Visit(MJ_NVP(fixed_voltage_override));
        a->Visit(MJ_NVP(fixed_current_override));
        a->Visit(MJ_NVP(ignore_position_bounds));
        a->Visit(MJ_NVP(timeout_s));
        a->Visit(MJ_NVP(bounds_min));
        a->Visit(MJ_NVP(bounds_max));
        a->Visit(MJ_NVP(meas_ind_period));
        a->Visit(MJ_NVP(meas_ind_axis));
    }
};

struct BldcServoMotor { // 电机本体参数
    uint8_t poles = 0; // 极对数

    // Invert the order of phase movement.
    uint8_t phase_invert = 0; // 电机相序

    // Phase-to-center resistance in ohms.
    float resistance_ohm = 0.0f; // 相电阻

    // D-axis phase-to-center inductance in henries.
    float inductance_d_H = 0.0f; // D 轴电感 Ld
    // Q-axis phase-to-center inductance in henries.
    // 电感 q，单位为亨利
    float inductance_q_H = 0.0f; // Lq

    // D-axis inductance linear scale factor (H/A).
    // Effective L_d = inductance_d_H + inductance_d_scale * min(i_d, 0)
    float inductance_d_scale = 0.0f; // D 轴电感随电流变化的比例系数

    // 电机的速度常数
    float Kv = 0.0f; // KV

    // Electrical phase offset in radians as a function of encoder
    // position.
    std::array<float, 64> offset = {}; // 偏移表->电角度

    // These control the higher order motor torque model.
    //
    // When above the cutoff current, the torque is calculated as:
    //
    //   cutoff * torque_constant + tscale * log2(1 + (I - cutoff) * iscale)
    //
    // This models the "rotation" region of magnetic permeability.  By
    // default, the cutoff current is set unreasonably large, so that
    // the controller will not use this region to estimate torque.
    float rotation_current_cutoff_A = 10000.0; // 旋转电流截止，单位为安培
    float rotation_current_scale = 0.05; // 旋转电流比例系数
    float rotation_torque_scale = 14.7; // 旋转转矩比例系数

    // When in position mode, the cogging DQ table provides an
    // additional Q current to apply based on the commutation encoder.
    // Each of the values in cogging_dq_comp is multiplied by
    // cogging_dq_scale to arrive at the final correction current.
    float cogging_dq_scale = 0.0f; // 齿槽转矩 dq 比例系数
    std::array<int8_t, 1024> cogging_dq_comp = {{}}; // 齿槽转矩 dq 补偿

    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(poles));
        a->Visit(MJ_NVP(phase_invert));
        a->Visit(MJ_NVP(resistance_ohm));
        a->Visit(MJ_NVP(inductance_d_H));
        a->Visit(MJ_NVP(inductance_q_H));
        a->Visit(MJ_NVP(inductance_d_scale));
        a->Visit(MJ_NVP(Kv));
        a->Visit(MJ_NVP(offset));
        a->Visit(MJ_NVP(rotation_current_cutoff_A));
        a->Visit(MJ_NVP(rotation_current_scale));
        a->Visit(MJ_NVP(rotation_torque_scale));
        a->Visit(MJ_NVP(cogging_dq_scale));
        a->Visit(MJ_NVP(cogging_dq_comp));
    }
};

struct BldcServoConfig { // 电机底层配置
    // PWM 的开关频率，单位为赫兹
    uint16_t pwm_rate_hz = (g_measured_hw_family == 0 && g_measured_hw_rev <= 2) ? 60000
                           : g_measured_hw_family == 1                           ? 20000
                           : g_measured_hw_family == 3                           ? 15000
                           : g_measured_hw_family == 4                           ? 20000
                                                                                 : 30000; // PWM 频率

    // 电流检测，单位为欧姆
    float current_sense_ohm = (g_measured_hw_family == 2 ? 0.002f : 0.0005f); // 电流采样电阻

    // We pick a default maximum voltage based on the board revision.
    // 电压上限
    float max_voltage = g_measured_hw_family == 0   ? ((g_measured_hw_rev <= 5) ? 37.0f : 46.0f)
                        : g_measured_hw_family == 1 ? 56.0f
                        : g_measured_hw_family == 2 ? 54.0f
                        : g_measured_hw_family == 3 ? 56.0f
                        : g_measured_hw_family == 4 ? 36.0f
                                                    : invalid_float(); // 最大电压

    // If set, the power limit used will be the lower of this value and
    // the built-in board limit.
    float max_power_W = std::numeric_limits<float>::quiet_NaN(); // 最大功率限制

    // If set, then the user power maximum will always take effect,
    // overriding the factory set limit profile for the board.  Enabling
    // this can easily cause damage.
    bool override_board_max_power = false; // 覆盖值电路板最大功率

    // If we are within this many degrees C of the `fault_temperature`,
    // begin limiting current.
    // 温度裕量
    float temperature_margin = (g_measured_hw_family == 3 || g_measured_hw_family == 4) ? 15.0f : 25.0f;
    // 故障温度
    float fault_temperature = (g_measured_hw_family == 3) ? 105.0f : (g_measured_hw_family == 4) ? 85.0f : 75.0f;

    // The FET junction temperature is estimated from the phase
    // currents and the board thermistor, and derating begins when the
    // hottest estimated junction is within
    // `fet_junction_temperature_margin` of
    // `fet_junction_fault_temperature`.  The estimate is available in
    // the `fet_model` telemetry.  The estimate's constants for each
    // board keep the true junction, under this derating, 10 C or more
    // below its FETs' absolute maximum: 175 C on the moteus-r4,
    // moteus-r5, moteus-n1 and moteus-c1, 150 C on the moteus-x1.
    float fet_junction_temperature_margin = 25.0f; // MOS 管结温温度裕量
    // MOS 管结温故障温度
    float fet_junction_fault_temperature = (g_measured_hw_family == 3) ? 140.0f : 165.0f;

    // If true, the junction estimate starts at power up at the start of
    // derating, since a board restarted while hot may have hot FETs.
    // If false, it starts at the board thermistor's first reading.
    bool fet_junction_hot_start = true; // MOS 管结温高温起始

    // If enabled, slightly more instructions are used per cycle, but
    // the motor temperature will be available for throttling in
    // addition to the FET temperature.
    bool enable_motor_temperature = false; // 使能电机温度
    float motor_thermistor_ohm = 10000.0f; // 电机热敏电阻，单位为欧姆
    float motor_temperature_margin = 20.0f; // 电机温度裕量
    float motor_fault_temperature = std::numeric_limits<float>::quiet_NaN(); // 电机故障温度

    float fault_position_error = std::numeric_limits<float>::quiet_NaN(); // 故障位置误差
    float fault_velocity_error = std::numeric_limits<float>::quiet_NaN(); // 故障速度误差

    float velocity_threshold = 0.0f; // 速度误差死区阈值
    float position_derate = 0.02f; // 位置降额

    // The current ADCs are driven by the drv8323's op-amp, which is
    // very low impedance.  They thus don't need a lot of sampling
    // time.  (They are on "slow" pins though, which means we can't
    // get away with minimal sampling).
    // ADC 电流周期数
    uint16_t adc_cur_cycles = 2; // 2, 6, 12, 24, 47, 92, 247, 640

    // However, the aux channels, (voltage and temperature), are just
    // driven by resistor networks (relatively high impedance).  They
    // need a larger sampling time.
    uint16_t adc_aux_cycles = 47; // ADC 辅助端口周期数

    // Current control loop bandwidth in Hz.  The firmware computes the
    // actual PI gains from this and the motor inductance/resistance at
    // config update time.
    float pid_dq_hz = 100.0f; // DQ 电流环带宽->Kp、Ki

    // Maximum rate of change of desired current in A/s.  0 is unlimited.
    float max_current_desired_rate = 10000.0f; // 电流目标速率上限

    PID::Config pid_position; // PID 位置

    // Use the configured motor resistance to apply a feedforward phase
    // voltage based on the desired current.
    float current_feedforward = 1.0f; // 电阻压降前馈系数

    // Use the configured motor Kv rating to apply a feedforward voltage
    // based on the desired angular velocity.  This can be problematic
    // if non-physical velocity profiles are commanded, as it can result
    // in the maximum current limit being exceeded.
    float bemf_feedforward = 0.0f; // 反电动势前馈系数

    // Set to true to disable bemf feedforward sanity checks.
    bool bemf_feedforward_override = false; // 反电动势前馈覆盖值

    // Scale factor for d-axis to q-axis cross-coupling feedforward.
    float cross_coupling_feedforward = 1.0; // DQ 轴交叉耦合前馈系数

    // If non-zero, apply a feedforward torque of the desired angular
    // acceleration multiplied by this.
    float inertia_feedforward = 0.0f; // 惯量前馈系数

    // Default values for the position mode velocity and acceleration
    // limits.
    float default_velocity_limit = std::numeric_limits<float>::quiet_NaN(); // 默认速度限值
    float default_accel_limit = 50.0f; // 默认加速度限制

    // If true, then the currents in A that are calculated for the D
    // and Q phase are instead directly commanded as voltages on the
    // phase terminals.  This is primarily useful for high resistance
    // motors like gimbal motors when the sense resistors are
    // configured for a low resistance motor.
    bool voltage_mode_control = false; // 电压模式控制

    // If true, then the controller acts as a cheap gimbal controller
    // and does not use the encoder at all.  Instead, the desired
    // position is used to command an open loop fixed voltage.
    bool fixed_voltage_mode = false; // 固定电压模式
    float fixed_voltage_control_V = 0.0f; // 固定电压控制，单位为伏特

    float max_position_slip = std::numeric_limits<float>::quiet_NaN(); // 位置滑差上限
    float max_velocity_slip = std::numeric_limits<float>::quiet_NaN(); // 速度滑差上限

    float default_timeout_s = 0.1f; // 默认超时，单位为秒
    float timeout_max_torque_Nm = 5.0f; // 超时最大转矩，单位为牛米

    // Selects the behavior when in the timeout mode.  The available
    // options map to top level modes, although only the following are
    // valid:
    //  0 - "stopped" - motor driver disengaged
    //  10 - "decelerate to 0 and hold position"
    //  12 - "zero velocity" - derivative only position control
    //  15 - "brake" - all motor phases shorted to ground
    uint8_t timeout_mode = 12; // 超时模式

    // If positive, configure flux braking to occur this many volts
    // below 'max_voltage'.
    // 磁通制动裕量电压
    float flux_brake_margin_voltage = (g_measured_hw_family == 4) ? 2.5f : 3.0f;
    float flux_brake_resistance_ohm = 0.025f; // 决定电压偏差到制动电流转换增益的参数

    // Maximum power (watts) allowed to regenerate back to the bus.
    // When the motor is braking and the estimated regen power exceeds
    // this limit, d-axis current is injected to dissipate the excess as
    // I²R in the windings until a limit is reached, such as maximum
    // current, motor temperature, or back emf.  The q-axis (braking)
    // current is not modified.  NaN disables (default).
    float max_regen_power_W = std::numeric_limits<float>::quiet_NaN(); // 再生功率上限，单位为瓦特

    FieldWeakeningConfig fw; // 弱磁控制所用的数据

    // 最大电流
    float max_current_A = (g_measured_hw_family == 0 || g_measured_hw_family == 1 || g_measured_hw_family == 4) ? 100.0f
                          : g_measured_hw_family == 2                                                           ? 20.0f
                          : g_measured_hw_family == 3                                                           ? 120.0f
                                                                                                                : invalid_float();

    // 降额电流，单位为安培
    float derate_current_A = (g_measured_hw_family == 0 || g_measured_hw_family == 1 || g_measured_hw_family == 3 || g_measured_hw_family == 4)
                                 ? -20.0f
                             : g_measured_hw_family == 2 ? -3.0f
                                                         : invalid_float();

    // When the maximum velocity exceeds this value, a current limit
    // will begin to be applied.  When it reaches max_velocity +
    // max_velocity_derate, the maximum allowed current will be 0.
    float max_velocity = 500.0; // 	开始速度降额的速度阈值
    float max_velocity_derate = 2.0; // 速度降额区间宽度

    uint16_t cooldown_cycles = 256; // 冷却周期数
    uint16_t cooldown_brake = 64; // 冷却制动

    // When starting position control from the "stopped" state, the
    // control velocity will be initialized from 'velocity_filt'.  If
    // the absolute value is less than this, then it will be treated as
    // exactly 0.0.
    float velocity_zero_capture_threshold = 0.05f; // 速度零捕获阈值

    // Trigger a fault if timing violations are found.
    bool timing_fault = false; // 时序故障

    // A bitfield that selects one of several things to emit from the
    // debug UART at full control rate.
    uint32_t emit_debug = 0; // 输出调试

    // 初始化 BldcServoConfig 实例
    BldcServoConfig()
    {
        pid_position.kp = 4.0f;
        pid_position.ki = 1.0f;
        pid_position.ilimit = 0.0f;
        pid_position.kd = 0.05f;
        pid_position.sign = -1.0f;
    }

    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(pwm_rate_hz));
        a->Visit(MJ_NVP(current_sense_ohm));
        a->Visit(MJ_NVP(max_voltage));
        a->Visit(MJ_NVP(max_power_W));
        a->Visit(MJ_NVP(override_board_max_power));
        a->Visit(MJ_NVP(temperature_margin));
        a->Visit(MJ_NVP(fault_temperature));
        a->Visit(MJ_NVP(fet_junction_temperature_margin));
        a->Visit(MJ_NVP(fet_junction_fault_temperature));
        a->Visit(MJ_NVP(fet_junction_hot_start));
        a->Visit(MJ_NVP(enable_motor_temperature));
        a->Visit(MJ_NVP(motor_thermistor_ohm));
        a->Visit(MJ_NVP(motor_temperature_margin));
        a->Visit(MJ_NVP(motor_fault_temperature));
        a->Visit(MJ_NVP(fault_position_error));
        a->Visit(MJ_NVP(fault_velocity_error));
        a->Visit(MJ_NVP(velocity_threshold));
        a->Visit(MJ_NVP(position_derate));
        a->Visit(MJ_NVP(adc_cur_cycles));
        a->Visit(MJ_NVP(adc_aux_cycles));
        a->Visit(MJ_NVP(pid_dq_hz));
        a->Visit(MJ_NVP(max_current_desired_rate));
        a->Visit(MJ_NVP(pid_position));
        a->Visit(MJ_NVP(current_feedforward));
        a->Visit(MJ_NVP(bemf_feedforward));
        a->Visit(MJ_NVP(bemf_feedforward_override));
        a->Visit(MJ_NVP(cross_coupling_feedforward));
        a->Visit(MJ_NVP(inertia_feedforward));
        a->Visit(MJ_NVP(default_velocity_limit));
        a->Visit(MJ_NVP(default_accel_limit));
        a->Visit(MJ_NVP(voltage_mode_control));
        a->Visit(MJ_NVP(fixed_voltage_mode));
        a->Visit(MJ_NVP(fixed_voltage_control_V));
        a->Visit(MJ_NVP(max_position_slip));
        a->Visit(MJ_NVP(max_velocity_slip));
        a->Visit(MJ_NVP(default_timeout_s));
        a->Visit(MJ_NVP(timeout_max_torque_Nm));
        a->Visit(MJ_NVP(timeout_mode));
        a->Visit(MJ_NVP(flux_brake_margin_voltage));
        a->Visit(MJ_NVP(flux_brake_resistance_ohm));
        a->Visit(MJ_NVP(max_regen_power_W));
        a->Visit(MJ_NVP(fw));
        a->Visit(MJ_NVP(max_current_A));
        a->Visit(MJ_NVP(derate_current_A));
        a->Visit(MJ_NVP(max_velocity));
        a->Visit(MJ_NVP(max_velocity_derate));
        a->Visit(MJ_NVP(cooldown_cycles));
        a->Visit(MJ_NVP(cooldown_brake));
        a->Visit(MJ_NVP(velocity_zero_capture_threshold));
        a->Visit(MJ_NVP(timing_fault));
        a->Visit(MJ_NVP(emit_debug));
    }

    // 无效浮点
    static float invalid_float()
    {
        MJ_ASSERT(false);
        return 0.0f;
    }
};

// This will commonly be different across every device, so it is
// separate to minimize resets due to schemas changing during
// development.
struct BldcServoPositionConfig {
    float position_min = -0.01f; // 位置最小
    float position_max = 0.01f; // 位置最大

    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(position_min));
        a->Visit(MJ_NVP(position_max));
    }
};

/// Intermediate control outputs used by BldcServoControl.
struct BldcServoControl_Control { // 控制量
    Vec3 pwm; // PWM 接口或其配置
    Vec3 voltage; // 电压

    float d_V = 0.0f; // d 轴电压，单位为伏特
    float q_V = 0.0f; // q 轴电压，单位为伏特

    float i_d_A = 0.0f; // d 轴电流，单位为安培
    float i_q_A = 0.0f; // q 轴电流，单位为安培

    float q_comp_A = 0.0f; // Q 轴电流补偿量
    float torque_Nm = 0.0f; // 计算得到的转矩

    // 清除本周期记录的伺服控制输出
    void Clear()
    {
        // We implement this manually merely because it is faster than
        // using the constructor which delegates to memset.  It is
        // definitely more brittle.
        pwm.a = 0.0f;
        pwm.b = 0.0f;
        pwm.c = 0.0f;

        voltage.a = 0.0f;
        voltage.b = 0.0f;
        voltage.c = 0.0f;

        d_V = 0.0f;
        q_V = 0.0f;
        i_d_A = 0.0f;
        i_q_A = 0.0f;
        q_comp_A = 0.0f;
        torque_Nm = 0.0f;
    }

    // 序列化接口(将配置参数保存、读取;将控制状态转换成遥测数据;
    // 将控制命令进行协议传输;让上位机能够读取和修改相应参数)
    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(pwm));
        a->Visit(MJ_NVP(voltage));
        a->Visit(MJ_NVP(d_V));
        a->Visit(MJ_NVP(q_V));
        a->Visit(MJ_NVP(i_d_A));
        a->Visit(MJ_NVP(i_q_A));
        a->Visit(MJ_NVP(q_comp_A));
        a->Visit(MJ_NVP(torque_Nm));
    }
};

} // namespace moteus

namespace mjlib
{
namespace base
{

template <> struct IsEnum<moteus::BldcServoMode> {
    static constexpr bool value = true; // 标记该类型满足当前编译期特征

    using M = moteus::BldcServoMode;
    // 返回映射
    static constexpr std::array<std::pair<M, const char *>, M::kNumModes> map()
    {
        return {{
            {M::kStopped, "stopped"},
            {M::kFault, "fault"},
            {M::kEnabling, "enabling"},
            {M::kCalibrating, "calibrating"},
            {M::kCalibrationComplete, "calib_complete"},
            {M::kPwm, "pwm"},
            {M::kVoltage, "voltage"},
            {M::kVoltageFoc, "voltage_foc"},
            {M::kVoltageDq, "voltage_dq"},
            {M::kCurrent, "current"},
            {M::kPosition, "position"},
            {M::kPositionTimeout, "pos_timeout"},
            {M::kZeroVelocity, "zero_vel"},
            {M::kStayWithinBounds, "within"},
            {M::kMeasureInductance, "meas_ind"},
            {M::kBrake, "brake"},
        }};
    }
};

} // namespace base
} // namespace mjlib
