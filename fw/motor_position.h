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

// TODO: Fault for absolute encoders which change too quickly.

#pragma once

#include <array>
#include <atomic>
#include <cmath>

#include "mjlib/base/inplace_function.h"
#include "mjlib/base/visitor.h"
#include "mjlib/micro/persistent_config.h"
#include "mjlib/micro/telemetry_manager.h"

#include "fw/aux_common.h"
#include "fw/bldc_servo_structs.h"
#include "fw/ccm.h"
#include "fw/math.h"

namespace moteus
{

class MotorPosition
{
public:
    static constexpr int kNumSources = 3; // 最多三个传感器物理接口
    static constexpr int kHallCounts = 6; // 霍尔传感器每个电周期的有效扇区数
    static constexpr int kCompensationSize = 256; // 校正编码器非线性角度误差

    struct SourceConfig { // 单个编码器的配置
        uint8_t aux_number = 1; // 辅助端口编号
        enum Type {
            kNone,
            kSpi,
            kUart,
            kQuadrature,
            kHall,
            kIndex,
            kSineCosine,
            kI2C,
            kSensorless,
            kBissC,

            kNumTypes,
        };
        Type type = kNone; // 编码器类型
        uint8_t i2c_device = 0; // i2c 设备

        // If 1 or 2, which aux port an index should be sourced from.
        // Only valid for incremental sources.
        int8_t incremental_index = -1; // 增量索引

        uint32_t cpr = 16384; // 每圈编码计数
        float offset = 0.0f; // 原始位置偏移量
        int8_t sign = 1; // 决定输出方向的符号
        int32_t debug_override = -1; // 调试覆盖值
        float timeout_s = 0.2f; // 编码器数据超时阈值

        enum Reference {
            kRotor,
            kOutput,
        };
        Reference reference = kRotor; // 编码器安装在转子还是输出端

        float pll_filter_hz = 400.0; // 位置 PLL 的目标带宽参数

        // For hall sources only: lost-tracking recovery.  When in slow
        // mode, if the time since the most recent hall transition
        // exceeds (hall_lost_tracking_scale * prev_inter_sample_time),
        // capped at hall_lost_tracking_max_s, the estimator slews
        // filtered_value exponentially toward the centre of the current
        // sector (compensated + 0.5 ticks) with time constant
        // hall_lost_tracking_tau_s.
        //
        // This bounds the commutation angle error at +/-
        // (sector_width / 2) regardless of how stale the inter-sample
        // velocity estimate has become, guaranteeing the motor always
        // has at least cos(60°) = 0.5 of its commanded torque available
        // to break free of a stall caused by misaligned hall sensors.
        //
        // The scaled timeout adapts to the motor's actual speed: a
        // fast motor at 100 ticks/s recovers in ~30 ms, a slow motor
        // at 1 tick/s waits proportionally longer (capped).  A real
        // hall-effect motor never operates so slowly that transitions
        // are more than ~1/s apart, hence the conservative default
        // cap.  Set hall_lost_tracking_scale or
        // hall_lost_tracking_tau_s to 0 to disable.
        float hall_lost_tracking_scale = 5.0f; // 以此前跳变间隔的倍数判定霍尔反馈是否逾期
        float hall_lost_tracking_max_s = 0.5f; // 判定霍尔跳变逾期所用的最长等待时间，单位为秒
        float hall_lost_tracking_tau_s = 0.05f; // 霍尔反馈逾期时，估计值向当前扇区中心收敛的时间常数

        // The CPR for this source is subdivided into N equal segments.
        // This table specifies a fraction of CPR that should be applied
        // when at the *center* of that offset region.  Other counts will
        // be interpolated.
        //
        // For example, with a CPR of 256, the bins are:
        //
        //  Bin   Count Range    Center
        //  0     0-7            4
        //  1     8-15           12
        //  2     16-23          20
        //  3     24-31          28
        //  ... etc ...
        //  31    248-255        252
        std::array<int8_t, kCompensationSize> compensation_table = {}; // 校正编码器非线性角度误差
        float compensation_scale = 0.0f; // 补偿比例系数

        // This is not serialized, but is calculated during configuration.
        bool cached_any_compensation_enabled = false; // 配置生效时记下是否启用编码器误差补偿

        // 1.0f / cpr.  Computed during configuration so that the ISR can
        // avoid an f32 division in WrapCpr.
        float cached_inv_cpr = 0.0f; // 预先计算的每圈计数倒数，用于避免在中断中做除法

        template <typename Archive>
        // a：逐项访问字段的归档器
        void Serialize(Archive *a)
        { // 将配置或状态交给序列化框架
            a->Visit(MJ_NVP(aux_number));
            a->Visit(MJ_NVP(type));
            a->Visit(MJ_NVP(i2c_device));
            a->Visit(MJ_NVP(incremental_index));
            a->Visit(MJ_NVP(cpr));
            a->Visit(MJ_NVP(offset));
            a->Visit(MJ_NVP(sign));
            a->Visit(MJ_NVP(debug_override));
            a->Visit(MJ_NVP(timeout_s));
            a->Visit(MJ_NVP(reference));
            a->Visit(MJ_NVP(pll_filter_hz));
            a->Visit(MJ_NVP(hall_lost_tracking_scale));
            a->Visit(MJ_NVP(hall_lost_tracking_max_s));
            a->Visit(MJ_NVP(hall_lost_tracking_tau_s));
            a->Visit(MJ_NVP(compensation_table));
            a->Visit(MJ_NVP(compensation_scale));
        }
    };

    struct Config { // 整个电机位置系统配置
        // We store the sources in an array here so that the resulting
        // schema only has the enumeration names replicated once.
        std::array<SourceConfig, kNumSources> sources; // 数据源

        // This source is used to determine what electrical phase the
        // motor is in.
        int8_t commutation_source = 0; // 换相来源

        struct Output {
            // This source is used to determine the velocity and position of
            // the output.
            int8_t source = 0; // 来源

            // An offset and sign applied to the selected source when
            // determining position and velocity.
            float offset = 0.0f; // 偏移量
            int8_t sign = 1; // 决定输出方向的符号

            // This can be used to provide a reference for the output
            // position.  It may be any source that can generate an absolute
            // position, or an index source, in which case the offset is used
            // with the cpr to determine the position when the index is first
            // crossed.
            int8_t reference_source = -1; // 参考来源

            template <typename Archive>
            // 通过归档器 a 逐项访问可序列化的字段
            void Serialize(Archive *a)
            {
                a->Visit(MJ_NVP(source));
                a->Visit(MJ_NVP(offset));
                a->Visit(MJ_NVP(sign));
                a->Visit(MJ_NVP(reference_source));
            }
        };
        Output output; // 输出

        // If a gear reducer is between the rotor and the output, this
        // should be less than 1.0f, otherwise greater.
        float rotor_to_output_ratio = 1.0f; // 减速比

        // Set if you want to enable ratios greater than 1.0, which should
        // be extremely rare as most motors use a reducer.
        bool rotor_to_output_override = false; // 转子转为输出覆盖值

        // 初始化 Config 实例
        Config()
        {
            // The factory default is to get rotor position directly from
            // the onboard SPI encoder (attached to aux1).
            sources[0].aux_number = 1;
            sources[0].type = SourceConfig::kSpi;
            sources[0].reference = SourceConfig::kRotor;
        }

        template <typename Archive>
        // 通过归档器 a 逐项访问可序列化的字段
        void Serialize(Archive *a)
        {
            a->Visit(MJ_NVP(sources));
            a->Visit(MJ_NVP(commutation_source));
            a->Visit(MJ_NVP(output));
            a->Visit(MJ_NVP(rotor_to_output_ratio));
            a->Visit(MJ_NVP(rotor_to_output_override));
        }
    };

    struct SourceStatus { // 单个编码器运行状态
        bool active_velocity = false; // 有效速度
        bool active_theta = false; // 有效电角度
        bool active_absolute = false; // 有效绝对位置
        uint32_t raw = 0; // 原始
        float time_since_update = 0.0f; // 时间自更新
        float old_delta = 0.0f; // 更新前的差值
        // For hall sources: the inter-sample time of the previous
        // hall transition while in slow mode.  Used to scale the
        // lost-tracking recovery timeout to the motor's current speed.
        float prev_time_since_update = 0.0f; // 上一次的时间自更新
        uint8_t slow_count = std::numeric_limits<uint8_t>::max(); // 慢速计数

        // For hall sources only.  hall_prev_dt is the previous inter-edge
        // interval; hall_v2 is the two-edge (rise+fall averaged, hence
        // rise/fall-asymmetry-free) velocity computed from it, with no
        // rise-time calibration.  hall_v2 is the unbiased reference that
        // the PLL-band DC bias correction adapts toward; it is NOT the
        // slow-mode velocity (slow mode computes its own two-edge velocity
        // inline, from prev_time_since_update and without the read-delay
        // term).  hall_v2 is exactly 0.0f when no valid two-edge
        // measurement is available (a real measurement always has a nonzero
        // count delta, so 0.0f is unambiguous).
        float hall_prev_dt = 0.0f; // 霍尔上一次时间步长
        float hall_v2 = 0.0f; // 霍尔 v2

        // Slowly-adapted estimate of the PLL velocity's DC bias (raw PLL
        // velocity minus the unbiased two-edge velocity).  Subtracted from
        // the reported velocity to remove the rise/fall bias without
        // disturbing the loop.  Forced to zero in slow mode, where the
        // reported velocity is already the unbiased two-edge measurement.
        float hall_bias_est = 0.0f; // 霍尔扇区位置偏差的估计值

        // This will increment every time a new value is provided.
        uint8_t nonce = 0; // 每收到新样本时递增，用于区分连续两次读数

        // This value is the raw value plus any internal offset or index.
        uint32_t offset_value = 0.0; // 偏移量数值

        // This value is offset_value + compensation
        float compensated_value = 0.0f; //  角度非线性误差补偿

        // This value is compensated_value + pll_filter
        float filtered_value = 0.0f; // PLL 滤波及位置预测

        // The velocity integral.  This is the reported, smoothed value.
        float integral = 0.0f; // PLL 中的速度积分状态

        // The instantaneous velocity.  This is used to propagate
        // filtered_value in time.
        float velocity = 0.0f; // 用于预测位置的瞬时速度估计

        template <typename Archive>
        // 通过归档器 a 逐项访问可序列化的字段
        void Serialize(Archive *a)
        {
            a->Visit(MJ_NVP(active_velocity));
            a->Visit(MJ_NVP(active_theta));
            a->Visit(MJ_NVP(active_absolute));
            a->Visit(MJ_NVP(raw));
            a->Visit(MJ_NVP(time_since_update));
            a->Visit(MJ_NVP(old_delta));
            a->Visit(MJ_NVP(prev_time_since_update));
            a->Visit(MJ_NVP(slow_count));
            a->Visit(MJ_NVP(hall_prev_dt));
            a->Visit(MJ_NVP(hall_v2));
            a->Visit(MJ_NVP(hall_bias_est));
            a->Visit(MJ_NVP(nonce));
            a->Visit(MJ_NVP(offset_value));
            a->Visit(MJ_NVP(compensated_value));
            a->Visit(MJ_NVP(filtered_value));
            a->Visit(MJ_NVP(integral));
            a->Visit(MJ_NVP(velocity));
        }
    };

    struct Status {
        enum Error {
            kNone,
            kMotorNotConfigured,
            kInvalidConfig,
            kSourceError,
            kDiscontinuousOffset,

            kNumErrors,
        };
        Error error = kNone; // 记录本次操作的错误状态

        std::array<SourceStatus, kNumSources> sources = {{}}; // 数据源

        // Increases anytime the configuration changes in a way that
        // causes the outputs to reset.
        uint8_t epoch = 0; // 更新代次

        ///////////////////////////////
        /// OUTPUT REFERENCED POSITIONS

        // The "relative" position is initialized to 0 at power on (or on
        // a 0 reset).
        bool position_relative_valid = false; // 位置相对有效
        bool position_relative_ever_valid = false; // 记录启动以来相对位置是否曾经有效
        int64_t position_relative_raw = 0; // 位置相对原始
        float position_relative = 0.0f; // 从初始化零点累计的相对位置

        // This is the nearest point where the source encoder reads 0
        // exactly.
        int64_t position_relative_modulo = 0; // 完整圈数+当前圈内位置

        // The "absolute" position is referenced to a global point, and
        // may not be known until after a homing procedure is complete or
        // an index pulse is found.  It is always the same scale as the
        // relative position, and thus has the same velocity.
        int64_t position_raw = 0; // 单/多编码器最终重建位置(绝对位置)
        float position = 0.0f; // 浮点单/多编码器最终重建位置

        // Has "homing" of some sort been applied to the absolute
        // position.
        enum Homed {
            // The available position is relative only 相对位置参考
            kRelative,

            // The position has been referenced to an absolute rotor position 绝对位置参考
            kRotor,

            // The position has been referenced to an absolute output position 输出轴绝对参考
            kOutput,
        };
        Homed homed = kRelative; // 位置参考零点的状态

        // The velocity is the same for both absolute and relative
        // position.
        float velocity = 0.0f; // 输出轴转速(圈数)

        //////////////////////////////
        /// ROTOR REFERENCED POSITIONS

        // The current electrical phase for commutation.
        bool theta_valid = false; // 电角度有效
        float electrical_theta = 0.0f; // FOC 电角度

        template <typename Archive>
        // 通过归档器 a 逐项访问可序列化的字段
        void Serialize(Archive *a)
        {
            a->Visit(MJ_NVP(error));
            a->Visit(MJ_NVP(sources));
            a->Visit(MJ_NVP(epoch));
            a->Visit(MJ_NVP(position_relative_valid));
            a->Visit(MJ_NVP(position_relative_ever_valid));
            a->Visit(MJ_NVP(position_relative_raw));
            a->Visit(MJ_NVP(position_relative));
            a->Visit(MJ_NVP(position_relative_modulo));
            a->Visit(MJ_NVP(position_raw));
            a->Visit(MJ_NVP(position));
            a->Visit(MJ_NVP(homed));
            a->Visit(MJ_NVP(velocity));
            a->Visit(MJ_NVP(theta_valid));
            a->Visit(MJ_NVP(electrical_theta));
        }
    };

    // 初始化 MotorPosition 实例
    // persistent_config：负责注册和保存持久化参数
    // telemetry_manager：注册可供上位机读取的遥测数据
    // aux1_status：辅助端口 1 状态
    // aux2_status：辅助端口 2 状态
    // aux1_config：辅助端口 1 配置
    // aux2_config：辅助端口 2 配置
    MotorPosition(mjlib::micro::PersistentConfig *persistent_config, mjlib::micro::TelemetryManager *telemetry_manager,
                  const aux::AuxStatus *aux1_status, const aux::AuxStatus *aux2_status, const aux::AuxConfig *aux1_config,
                  const aux::AuxConfig *aux2_config)
        : aux_status_{aux1_status, aux2_status}
        , aux_config_{aux1_config, aux2_config}
    { // 初始化两个 AUX 端口

        // 注册配置
        persistent_config->Register("motor_position", &config_, std::bind(&MotorPosition::HandleConfigUpdate, this));
        persistent_config->Register("motor", &motor_, std::bind(&MotorPosition::HandleConfigUpdate, this));

        // 注册遥测信息
        telemetry_manager->Register("motor_position", &status_);

        absolute_relative_delta.store(0);

        HandleConfigUpdate();
    }

    // 检测 AUX 配置版本变化并更新
    void PollMillisecond()
    {
        if (aux_status_[0]->epoch != aux_epoch_[0] || aux_status_[1]->epoch != aux_epoch_[1]) {
            aux_epoch_[0] = aux_status_[0]->epoch;
            aux_epoch_[1] = aux_status_[1]->epoch;

            HandleConfigUpdate();
        }
    }

    // 设置实时控制周期
    // dt：时间步长
    void SetRate(float dt)
    {
        dt_ = dt;
        const float rate_hz = 1.0f / dt; // 更新频率，单位为赫兹

        // Time constant used to decay a hall velocity estimate once the
        // next edge is overdue.
        hall_overdue_filter_ = 1.0f - (1.0f / (rate_hz * 0.020f));
    }

    // 位置信息获取
    void ISR_Update() MOTEUS_CCM_ATTRIBUTE
    {
        // First, fill in each of our sources raw data and do source level
        // filtering.
        ISR_UpdateSources();

        // Then update our output structures.
        ISR_UpdateState();
    }

    // Force the output position to be the given value.
    // 输出轴位置
    void ISR_SetOutputPosition(float value) MOTEUS_CCM_ATTRIBUTE
    {
        status_.position = value;
        status_.position_raw = static_cast<int64_t>(static_cast<double>(value) * (1ll << 48));
        status_.homed = Status::kOutput;
    }

    // 整数转为浮点
    static float IntToFloat(int64_t value) MOTEUS_CCM_ATTRIBUTE
    {
        return static_cast<float>(static_cast<int32_t>(value >> 32ll)) / 65536.0f;
    }

    // 浮点转为整数
    static int64_t FloatToInt(float value) MOTEUS_CCM_ATTRIBUTE
    {
        return (1ll << 32) * static_cast<int32_t>((1l << 16) * value);
    }

    // The raw int64_t position values used throughout this firmware
    // encode a wrapped fixed-point quantity; rollover past INT64_MAX /
    // INT64_MIN is part of the intended semantics.  Plain signed
    // arithmetic on the C++ level is undefined on overflow, so all
    // additions and subtractions of these wrapped values go through
    // these helpers, which perform the operation in unsigned (which has
    // well-defined modular wrap) and reinterpret the bit pattern as
    // signed.
    // 按固定位宽的回绕规则执行加法
    // a：回绕算术的左操作数
    // b：回绕算术的右操作数
    static int64_t WrappingAdd(int64_t a, int64_t b) MOTEUS_CCM_ATTRIBUTE
    {
        return static_cast<int64_t>(static_cast<uint64_t>(a) + static_cast<uint64_t>(b));
    }

    // 按固定位宽的回绕规则执行减法
    // a：回绕算术的左操作数
    // b：回绕算术的右操作数
    static int64_t WrappingSub(int64_t a, int64_t b) MOTEUS_CCM_ATTRIBUTE
    {
        return static_cast<int64_t>(static_cast<uint64_t>(a) - static_cast<uint64_t>(b));
    }

    // Set the output position to be the nearest value consistent with
    // any absolute encoders or reference sources that may be enabled.
    //
    // An absolute encoder could be a actual absolute value, or an index
    // referenced incremental counter.
    // 选择与绝对编码器周期性读数一致、最接近指定位置的解
    // value：处理中的数值
    void ISR_SetOutputPositionNearest(float value) MOTEUS_CCM_ATTRIBUTE
    {
        MJ_ASSERT(config_.output.source >= 0);
        if (!status_.sources[config_.output.source].active_absolute) {
            if (config_.output.reference_source < 0 || !status_.sources[config_.output.reference_source].active_absolute) {
                // We have no absolute values to work with at all.  Thus just
                // ignore nearest requests.
                return;
            }
        }

        ISR_SetOutputPositionNearestHelper(value);
    }

    // 清除索引/绝对定位有效性，要求重新建立参考
    void ISR_RequireReindex()
    {
        status_.homed = Status::kRelative;
        // 来源
        for (auto &source : status_.sources) {
            source.active_theta = false;
        }
        status_.theta_valid = false;
    }

    // 供调用方读取或更新的运行状态
    const Status &status() const
    {
        return status_;
    }
    // 本模块使用的配置
    Config *config()
    {
        return &config_;
    }
    // 返回电机
    BldcServoMotor *motor()
    {
        return &motor_;
    }

    // Re-apply configuration and reset all position tracking state.
    // Call after modifying config() to ensure changes take effect.
    // 应用配置
    void ApplyConfig()
    {
        HandleConfigUpdate();
    }

    // The high 32 bits of (position - position_relative).
    std::atomic<int32_t> absolute_relative_delta; // 绝对相对差值

    // 将计数差折返到以零为中心的一圈范围内
    // value：处理中的数值
    // cpr：编码器每圈的计数
    static float WrapBalancedCpr(float value, float cpr) MOTEUS_CCM_ATTRIBUTE
    {
        return WrapCpr(value + 1.5f * cpr, cpr) - 0.5f * cpr; // 把计数限制到一个编码器周期内
    }

    // Faster variant for ISR use when an inverse cpr has been
    // precomputed.  Callers must pass inv_cpr == 1.0f / cpr.
    // 把位置差限制到以 0 为中心的周期范围
    // value：处理中的数值
    // cpr：编码器每圈的计数
    // inv_cpr：编码器每圈的计数的倒数
    static float WrapBalancedCpr(float value, float cpr, float inv_cpr) MOTEUS_CCM_ATTRIBUTE
    {
        return WrapCpr(value + 1.5f * cpr, cpr, inv_cpr) - 0.5f * cpr;
    }

    // 将计数折返到一个编码器周期内
    // value：处理中的数值
    // cpr：编码器每圈的计数
    static float WrapCpr(float value, float cpr) MOTEUS_CCM_ATTRIBUTE
    {
        // We would use fmodf, but we're trying to be fast there.

        const int32_t divisor = static_cast<int>(value / cpr); // 分频因子
        const float mod = value - divisor * cpr; // 取模
        return (mod >= 0.0f) ? mod : (mod + cpr);
    }

    // Faster variant for ISR use when an inverse cpr has been
    // precomputed.  Callers must pass inv_cpr == 1.0f / cpr.
    // 将计数折返到一个编码器周期内
    // value：处理中的数值
    // cpr：编码器每圈的计数
    // inv_cpr：编码器每圈的计数的倒数
    static float WrapCpr(float value, float cpr, float inv_cpr) MOTEUS_CCM_ATTRIBUTE
    {
        const int32_t divisor = static_cast<int>(value * inv_cpr); // 分频因子
        const float mod = value - divisor * cpr; // 取模
        return (mod >= 0.0f) ? mod : (mod + cpr);
    }

    // 将整数计数折返到一个编码器周期内
    // value：处理中的数值
    // cpr：编码器每圈的计数
    static uint32_t WrapIntCpr(int32_t value, uint32_t cpr) MOTEUS_CCM_ATTRIBUTE
    {
        return (value + cpr) % cpr;
    }

private:
    // 判断所选传感器源能否提供换相角度
    // config：本模块使用的配置
    bool IsThetaCapable(const SourceConfig &config) const MOTEUS_CCM_ATTRIBUTE
    {
        // TODO: eventually exclude spi options that are incremental

        return config.type == SourceConfig::kSpi || config.type == SourceConfig::kI2C || config.type == SourceConfig::kHall ||
               config.type == SourceConfig::kSineCosine || config.type == SourceConfig::kUart || config.type == SourceConfig::kBissC;
    };

    // 校验配置并预计算减速比、PLL 系数等
    void HandleConfigUpdate()
    {
        const auto old_epoch = status_.epoch; // 更新前的更新代次

        status_ = {};

        status_.epoch = old_epoch + 1;

        // 遍历 motor_.offset 的元素索引
        for (size_t i = 0; i < motor_.offset.size(); i++) {
            const size_t next = (i + 1) % motor_.offset.size(); // 下一

            const auto delta = std::abs(motor_.offset[next] - motor_.offset[i]); // 差值
            if (delta > 3.5f) {
                // These offsets are unlikely to be suitable for
                // interpolation, trigger a fault.  They may have been
                // generated with an old version of moteus_tool that performed
                // per-bin wrapping.
                status_.error = Status::kDiscontinuousOffset;
                return;
            }
        }

        // 遍历 config_.sources 的元素索引
        for (size_t i = 0; i < config_.sources.size(); i++) {
            auto &source_config = config_.sources[i]; // 来源配置

            source_config.aux_number = std::max<uint8_t>(1, std::min<uint8_t>(2, source_config.aux_number));
            source_config.sign = (source_config.sign >= 0) ? 1 : -1;
            source_config.i2c_device = std::min<uint8_t>(source_config.i2c_device, aux_status_[0]->i2c.devices.size() - 1);

            source_config.cached_any_compensation_enabled = false;
            if (source_config.compensation_scale != 0.0f) {
                // 处理中的数值
                for (const auto value : source_config.compensation_table) {
                    if (value != 0.0f) {
                        source_config.cached_any_compensation_enabled = true;
                        break;
                    }
                }
            }

            if (source_config.incremental_index > 2) {
                source_config.incremental_index = 2;
            }
            if (IsThetaCapable(source_config) && source_config.incremental_index >= 1) {
                status_.error = Status::kInvalidConfig;
                return;
            }

            const auto *aux_config = aux_config_[source_config.aux_number - 1]; // 辅助端口配置

            switch (source_config.type) {
            case SourceConfig::kUart: {
                using M = aux::UartEncoder::Config::Mode;
                const auto mode = aux_config->uart.mode; // 模式
                if (mode == M::kAksim2) {
                    source_config.cpr = 4194304;
                } else if (mode == M::kCuiAmt21) {
                    source_config.cpr = 16384;
                }
                // 来源速率，单位为赫兹
                const float source_rate_hz = 1000000.0f / aux_config->uart.poll_rate_us;
                const float max_pll_hz = source_rate_hz / 4.0f; // 锁相环上限，单位为赫兹
                source_config.pll_filter_hz = std::min(source_config.pll_filter_hz, max_pll_hz);
                break;
            }
            case SourceConfig::kBissC: {
                // 来源速率，单位为赫兹
                const float source_rate_hz = 1000000.0f / aux_config->bissc.poll_rate_us;
                const float max_pll_hz = source_rate_hz / 4.0f; // 锁相环上限，单位为赫兹
                source_config.pll_filter_hz = std::min(source_config.pll_filter_hz, max_pll_hz);
                break;
            }
            case SourceConfig::kSpi: {
                // For some source types, we know what the CPRs have to be.
                using M = aux::Spi::Config::Mode;
                const auto mode = aux_config->spi.mode; // 模式
                if (mode == M::kAs5047 || mode == M::kOnboardAs5047) {
                    source_config.cpr = 16384;
                } else if (mode == M::kMa732 || mode == M::kMa600 || mode == M::kOnboardMa600) {
                    source_config.cpr = 65536;
                } else if (mode == M::kIcPz) {
                    source_config.cpr = 16777216;
                } else if (mode == M::kOrbis) {
                    source_config.cpr = 16384; // 14-bit
                }

                break;
            }
            case SourceConfig::kI2C: {
                // These can be really low rate, and we know in advance
                // approximately how low they will be.  Ensure that our PLL
                // filter bandwidth is no more than 1/10th of the expected
                // update rate.
                // 来源速率，单位为赫兹
                const float source_rate_hz = 1000000.0f / aux_config->i2c.devices[source_config.i2c_device].poll_rate_us;
                const float max_pll_hz = source_rate_hz / 4.0f; // 锁相环上限，单位为赫兹
                source_config.pll_filter_hz = std::min(source_config.pll_filter_hz, max_pll_hz);
                break;
            }
            case SourceConfig::kHall: {
                // Hall effect sources must be related to the rotor, and we
                // require the CPR to be directly related to the motor pole
                // count.
                source_config.cpr = kHallCounts * motor_.poles / 2;
                break;
            }
            case SourceConfig::kSineCosine: {
                source_config.cpr = 65536;
                break;
            }
            case SourceConfig::kIndex: {
                if (source_config.reference != SourceConfig::kOutput) {
                    status_.error = Status::kInvalidConfig;
                    return;
                }
                break;
            }
            default: {
                break;
            }
            }

            source_config.cached_inv_cpr = (source_config.cpr != 0) ? (1.0f / static_cast<float>(source_config.cpr)) : 0.0f;
        }

        if (config_.commutation_source < 0 || (config_.commutation_source >= static_cast<int>(config_.sources.size()))) {
            status_.error = Status::kInvalidConfig;
            return;
        }

        // First, figure out what we need for commutation.
        commutation_config_ = &config_.sources[config_.commutation_source];
        commutation_status_ = &status_.sources[config_.commutation_source];

        if (IsThetaCapable(*commutation_config_)) {
            if (motor_.poles == 0 || (motor_.poles % 2) != 0) {
                status_.error = Status::kMotorNotConfigured;
                return;
            }

            switch (commutation_config_->reference) {
            case SourceConfig::kRotor: {
                // this is always fine.
                break;
            }
            case SourceConfig::kOutput: {
                if (commutation_config_->type == SourceConfig::kHall) {
                    // Hall effect sensors must be rotor relative.
                    status_.error = Status::kInvalidConfig;
                    return;
                }
                if (config_.rotor_to_output_ratio > 1.0f) {
                    status_.error = Status::kInvalidConfig;
                    return;
                }
                const float inverse = 1.0f / config_.rotor_to_output_ratio; // 逆
                // 非积分
                const bool non_integral = std::abs(std::round(inverse) - inverse) > 0.001f;
                if (non_integral) {
                    status_.error = Status::kInvalidConfig;
                    return;
                }
                break;
            }
            }
        }
        commutation_pole_scale_ = motor_.poles * 0.5f * k2Pi;

        commutation_rotor_scale_ = (commutation_config_->reference == SourceConfig::kRotor ? 1.0f : config_.rotor_to_output_ratio);

        if (config_.rotor_to_output_ratio > 1.0f && !config_.rotor_to_output_override) {
            // A non-reducer gear ratio has been configured, without the
            // necessary override.  Bail.
            status_.error = Status::kInvalidConfig;
            return;
        }

        // If we have a reference source, check it out.
        if (config_.output.reference_source >= 0) {
            if (config_.output.reference_source >= static_cast<int>(config_.sources.size())) {
                status_.error = Status::kInvalidConfig;
                return;
            }
            // It must be referenced to the output.
            // 输出参考配置
            const auto &output_reference_config = config_.sources[config_.output.reference_source];
            if (output_reference_config.reference != SourceConfig::kOutput && config_.rotor_to_output_ratio != 1.0f) {
                status_.error = Status::kInvalidConfig;
                return;
            }
        }

        if (config_.output.source < 0 || config_.output.source >= static_cast<int>(config_.sources.size())) {
            status_.error = Status::kInvalidConfig;
            return;
        }

        output_config_ = &config_.sources[config_.output.source];
        output_status_ = &status_.sources[config_.output.source];

        config_.output.sign = (config_.output.sign >= 0) ? 1 : -1;

        // 减速比
        const float encoder_ratio = (output_config_->reference == SourceConfig::kRotor ? config_.rotor_to_output_ratio : 1.0f);

        output_ambiguity_scale_ = (output_config_->reference == SourceConfig::kRotor) ? config_.rotor_to_output_ratio : 1.0f;

        output_cpr_scale_ = config_.output.sign * encoder_ratio / output_config_->cpr;

        output_encoder_step_ = (1ll << 24) * static_cast<int32_t>((1l << 24) * std::abs(encoder_ratio));

        // We pre-calculate some thresholds for the high bits to save CPU
        // cycles later on.
        output_encoder_step_hb_1_4_ = (output_encoder_step_ / 4 * 1) >> 32;
        output_encoder_step_hb_3_4_ = (output_encoder_step_ / 4 * 3) >> 32;

        // 遍历 pll_filter_constants_ 的元素索引
        for (size_t i = 0; i < pll_filter_constants_.size(); i++) {
            const auto &config = config_.sources[i]; // 本模块使用的配置
            auto &constants = pll_filter_constants_[i]; // 常数

            // w_n = natural frequency, not the 3dB cutoff frequency
            //
            // They are related by w_3db / w_n = r(zeta)
            //
            // Where r(zeta) = sqrt((2 + 4 * zeta**2 + sqrt((2 + 4 * zeta**2)**2 + r)) / 2)
            //
            // Derived from: https://www.dsprelated.com/showarticle/973.php
            // Appendix B.
            //
            // In the s domain, the closed loop response is:
            //
            // CL(s) = (2 * zeta * w_n * s + w_n ** 2) / (s**2 + 2 * zeta * w_n + w_n ** 2)
            //
            // For a test frequency ω, substitute jω in for s and
            // taking the magnitude squared yields:
            //
            //  |CL(jω)|**2 = ((2 * zeta * w_n * ω) ** 2 + ω ** 4) / ((w_n ** 2 - ω ** 2) ** 2 + (2 *  zeta * w_n * ω) ** 2)
            //
            // r = ω / w_n
            //
            //  |CL(jω)|**2 = ((2 * zeta * r) ** 2 + 1) / ((1 - r ** 2) ** 2 + (2 * zeta * r) ** 2)
            //
            // The 3dB point is where |CL(j * w_3db)| ** 2 = 1/2
            // and set r_c = w_3db / w_n
            //
            //  2 * ((2 * zeta * r_c) ** 2 + 1) = (1 - r_c ** 2) ** 2 + (2 * zeta * r_c) ** 2
            //
            // Solve for r_c:
            //
            //  -r_c ** 4 + (2 + r * zeta ** 2) * r_c ** 2 + 1 = 0
            //
            // Let x = r_c ** 2
            //
            //  x ** 2 - (2 + 4 * zeta ** 2) * x - 1 = 0
            //
            // Solve for x with quadratic formula:
            //
            //   x= (2 + 4 * zeta ** 2 + sqrt((2 + 4 * zeta ** 2) ** 2 + 4)) / 2
            //
            // and r(zeta) = sqrt(x)
            //
            //  r(zeta) = sqrt((2 + 4 * zeta ** 2 + sqrt((2 + 4 * zeta ** 2) ** 2 + 4)) / 2)
            //
            // r(1.0) ~= 2.48
            const float w_n = (config.pll_filter_hz / 2.48f) * k2Pi; // PLL 参数
            const float zeta = 1.0f; // 位置锁相环的阻尼比
            constants.kp = 2.0f * zeta * w_n;
            constants.ki = w_n * w_n;
        }
    }

    // 在中断中更新状态
    void ISR_UpdateState() MOTEUS_CCM_ATTRIBUTE
    {
        if (status_.error != Status::kNone) {
            return;
        }

        ISR_UpdateCommutation(); // 计算电角度
        ISR_UpdateOutput(); // 计算关节位置、速度、绝对位置
    }

    // 转子电角度
    void ISR_UpdateCommutation() MOTEUS_CCM_ATTRIBUTE
    {
        const auto &commutation_config = *commutation_config_;
        const auto &commutation_status = *commutation_status_;

        if (commutation_status.active_theta) {
            const float ratio = commutation_status.filtered_value / commutation_config.cpr;

            status_.theta_valid = true;
            status_.electrical_theta = WrapZeroToTwoPi(ratio * commutation_pole_scale_ / commutation_rotor_scale_ + lerp(motor_.offset, 1.0f, ratio));
        }
    }

    // 减速器输出端的位置、速度
    void ISR_UpdateOutput() MOTEUS_CCM_ATTRIBUTE
    {
        const auto &output_status = *output_status_; // 主输出位置编码器的状态

        if (output_status.active_velocity) {
            // 编码器单圈比例
            const float encoder_ratio = config_.output.sign == 1 ? (output_status.filtered_value / output_config_->cpr)
                                                                 : (1.0f - output_status.filtered_value / output_config_->cpr);

            // 减速器输出轴位置
            const float scaled_encoder_ratio = config_.output.sign == 1
                                                   ? (output_status.filtered_value * output_cpr_scale_)
                                                   : (output_config_->cpr - output_status.filtered_value) * std::abs(output_cpr_scale_);
            const int64_t scaled_int_encoder_ratio = (1ll << 24) * static_cast<int32_t>((1l << 24) * scaled_encoder_ratio);

            // If this is our very first relative position output, select
            // our modulo so that we start at position 0.
            // 第一次获得有效位置反馈时，将相对位置定义为零 X_rel = X_mod+X_enc
            if (!status_.position_relative_ever_valid) {
                status_.position_relative_modulo = -scaled_int_encoder_ratio;
            }

            // We can update our relative position at least.
            status_.position_relative_valid = true; // 当前相对位置是否有效
            status_.position_relative_ever_valid = true; // 是否曾经建立过相对位置
            const auto old_position_relative_raw = status_.position_relative_raw;

            // We update our relative position by adding in the current
            // encoder offset to the "modulo" number of the encoder.  The
            // modulo number only increments in exact integral full encoder
            // cycles.  This ensures that our relative position remains
            // exactly in sync with the encoder value.
            // 上周期的编码器周期内位置 X_enc
            const auto modulo_delta = WrappingSub(status_.position_relative_raw, status_.position_relative_modulo);

            // 通过四分之一及四分之三阈值检测跨圈 X_mod
            if ((modulo_delta >> 32) < output_encoder_step_hb_1_4_ && encoder_ratio > 0.75f) {
                status_.position_relative_modulo = WrappingSub(status_.position_relative_modulo, output_encoder_step_);
            } else if ((modulo_delta >> 32) > output_encoder_step_hb_3_4_ && encoder_ratio < 0.25f) {
                status_.position_relative_modulo = WrappingAdd(status_.position_relative_modulo, output_encoder_step_);
            }

            // 多圈相对位置 X_rel
            status_.position_relative_raw = WrappingAdd(status_.position_relative_modulo, scaled_int_encoder_ratio);

            // Since position_relative is integral and exact, we can exactly
            // update our absolute position with no loss by applying its
            // incremental change to the absolute position.
            // 本周期位置变化量
            const auto relative_delta = WrappingSub(status_.position_relative_raw, old_position_relative_raw);

            // 绝对位置
            status_.position_raw = WrappingAdd(status_.position_raw, relative_delta);

            if (output_status.active_absolute && status_.homed == Status::kRelative) {
                // Latch the current position
                // 首次绝对位置
                const float float_first_output = WrapBalancedCpr((scaled_encoder_ratio + config_.output.offset * config_.output.sign),
                                                                 output_ambiguity_scale_); // 输出轴零点偏移、输出轴方向

                // 用内部 64 位位置格式表示的首次输出位置
                const int64_t int64_first_output = (1ll << 24) * static_cast<int32_t>((1l << 24) * float_first_output);

                status_.position_raw = int64_first_output;
                status_.homed = Status::kRotor;
            }

            // 输出轴位置和速度
            status_.position_relative = IntToFloat(status_.position_relative_raw);
            status_.position = IntToFloat(status_.position_raw);
            // Report the DC-bias-corrected velocity (hall_bias_est is zero
            // for non-hall sources and in slow mode).
            status_.velocity = (output_status.integral - output_status.hall_bias_est) * output_cpr_scale_; // Vpll = Vi(积分项)+Kp*e
        }

        // 编码器异常
        if (!output_status.active_velocity && !output_status.active_theta) {
            // We've got nothing, so just report all inactive.  If we
            // eventually support "output only" sensors, then we could do
            // something here.
            status_.position_relative_valid = false;
            status_.theta_valid = false;
            status_.homed = Status::kRelative;

            return;
        }

        // 保存绝对位置与相对位置偏差
        absolute_relative_delta.store(WrappingSub(status_.position_raw, status_.position_relative_raw) >> 32);

        // If we have an output reference source, it is valid, the
        // position is valid, and we haven't had an index home yet, then
        // apply it.
        // 双编码器绝对位置重建
        if (config_.output.reference_source >= 0 && status_.sources[config_.output.reference_source].active_absolute &&
            status_.position_relative_valid && status_.homed != Status::kOutput) {
            if (status_.homed == Status::kRotor) { // 主编码器已经建立绝对参考
                ISR_SetOutputPositionNearestHelper(0.0);
            } else if (status_.homed == Status::kRelative) { // 主编码器只有相对位置
                // 强制设置输出轴绝对位置
                ISR_SetOutputPosition(WrapBalancedCpr(
                    ((status_.sources[config_.output.reference_source].filtered_value / config_.sources[config_.output.reference_source].cpr +
                      config_.output.offset) *
                     config_.output.sign),
                    1.0f));
            }
        }
    }

    // 读取各编码器数据
    // 编码器零点偏移
    // 非线性误差补偿
    // PLL 位置滤波
    // 速度估计
    void ISR_UpdateSources() MOTEUS_CCM_ATTRIBUTE
    {
        // 最多3种编码器(SPI、UART、Hall、I2C、正交编码器)
        for (size_t i = 0; i < status_.sources.size(); i++) {
            const auto &config = config_.sources[i];
            bool reset_to_compensated = false;

            if (config.type == SourceConfig::kNone) { // 异常退出
                continue;
            }

            auto &status = status_.sources[i];
            const auto &filter = pll_filter_constants_[i];

            bool updated = false; // 是否重新初始化PLL
            const bool old_active_theta = status.active_theta; // 角度反馈是否有效
            const bool old_active_velocity = status.active_velocity; // 速度反馈是否有效

            const auto *this_aux = aux_status_[config.aux_number - 1];
            if (this_aux->error != aux::AuxError::kNone) { // 接口异常
                status_.error = Status::kSourceError;
                status.active_theta = false;
                status.active_velocity = false;
                status.active_absolute = false; // 绝对位置是否有效
                continue;
            }

            switch (config.type) {
            case SourceConfig::kSpi: { // SPI 编码器处理
                // We check this in HandleConfigUpdate
                // MJ_ASSERT(config.aux_number == 1);

                const auto *spi_data = &this_aux->spi;
                if (!spi_data->active) {
                    break;
                }
                status.raw = spi_data->value; // 编码器原始读数

                // 位置信息(方向+偏移)
                updated = ISR_UpdateAbsoluteSource(spi_data->nonce, spi_data->value, config.offset, config.sign, config.cpr, true, &status);
                break;
            }
            case SourceConfig::kUart: {
                const auto *uart_data = &this_aux->uart; // UART 数据
                if (!uart_data->active) {
                    break;
                }
                status.raw = uart_data->value;

                updated = ISR_UpdateAbsoluteSource(uart_data->nonce, uart_data->value, config.offset, config.sign, config.cpr, true, &status);
                break;
            }
            case SourceConfig::kBissC: {
                const auto *bissc_data = &this_aux->bissc; // BiSS-C 数据
                if (!bissc_data->active) {
                    break;
                }
                status.raw = bissc_data->value;

                updated = ISR_UpdateAbsoluteSource(bissc_data->nonce, bissc_data->value, config.offset, config.sign, config.cpr, true, &status);
                break;
            }
            case SourceConfig::kSineCosine: {
                const auto *sc_data = &this_aux->sine_cosine; // sc 数据

                if (!sc_data->active) {
                    break;
                }
                status.raw = sc_data->value;
                updated = ISR_UpdateAbsoluteSource(status.nonce + 1, sc_data->value, config.offset, config.sign, config.cpr, true, &status);
                break;
            }
            case SourceConfig::kI2C: {
                const auto *i2c_data = &this_aux->i2c.devices[config.i2c_device]; // i2c 数据
                if (!i2c_data->active) {
                    break;
                }
                status.raw = i2c_data->value;

                updated = ISR_UpdateAbsoluteSource(i2c_data->nonce, i2c_data->value, config.offset, config.sign, config.cpr, true, &status);
                break;
            }
            case SourceConfig::kHall: { // HALL编码器处理
                // 较高速度:PLL 位置跟踪
                // 较低速度:Hall 边沿间隔直接测速
                // 方向反转:重置换相速度，重新建立跟踪
                const auto *hall_data = &this_aux->hall; // 霍尔数据
                if (!hall_data->active) {
                    break;
                }
                status.raw = hall_data->bits;

                const uint32_t cpr = kHallCounts / 2 * motor_.poles; // 机械一圈的计数=一圈的HALL状态(N_hall * P/2)

                // 偏移及方向修正后的 Hall 位置
                const int32_t current_with_offset =
                    ((hall_data->count + static_cast<int32_t>(config.offset)) * config.sign + kHallCounts) % kHallCounts;

                // 跨周期位置增量(避免 Hall 计数跨越零点时出现错误的增量):N_hall增量
                const int32_t old_with_offset = status.offset_value % kHallCounts;
                const int32_t delta = (current_with_offset - old_with_offset + kHallCounts + kHallCounts / 2) % kHallCounts - (kHallCounts / 2);

                // 机械位置计数
                const uint32_t new_value = (status.offset_value + cpr + delta) % cpr;

                // 保存上一次运动方向
                const auto old_delta = status.old_delta;
                if (delta != 0) {
                    status.old_delta = delta;
                }

                updated = ISR_UpdateAbsoluteSource(hall_data->nonce, new_value, 0, 1, config.cpr, false, &status);

                if (updated) {
                    const auto ratio = status.time_since_update * config.pll_filter_hz; // T_edge*f_pll
                    const bool hall_reversal = (delta * old_delta < 0.0f); // 反转

                    // Two-edge velocity, free of the open-collector rise/fall
                    // asymmetry: pairing this interval with the previous one
                    // spans exactly one rising and one falling edge, so the
                    // late-rising-edge error cancels out.  This is the
                    // unbiased reference the PLL-band DC bias correction
                    // adapts toward; slow mode computes its own two-edge
                    // velocity inline below (without this read-delay term).
                    //
                    // Each interval is read here in the source pass before
                    // ISR_UpdateState applies this cycle's dt_ increment, so
                    // each lands one dt_ short -- add dt_ back to each.
                    if (!hall_reversal && delta != 0 && status.hall_prev_dt > 0.0f) {
                        status.hall_v2 = (2.0f * delta) / ((status.time_since_update + dt_) + (status.hall_prev_dt + dt_)); // 速度(双边沿速度估算)
                    } else {
                        status.hall_v2 = 0.0f;
                    }
                    status.hall_prev_dt = hall_reversal ? 0.0f : status.time_since_update;

                    if (hall_reversal) { // 反转
                        if (&config == commutation_config_) {
                            // The direction changed from the most recent update to
                            // this one.  Reset the velocity to exactly zero and
                            // force the position to match the compensated value.
                            status.integral = 0.0f; // PLL积分
                            status.velocity = 0.0f;
                            reset_to_compensated = true; // 强制位置与实际补偿位置对齐
                        }
                        // Don't update the filter: the possibly very short time
                        // from the previous event could cause instability.
                        status.time_since_update = 0.0f;
                        status.prev_time_since_update = 0.0f;
                        status.slow_count = std::numeric_limits<uint8_t>::max();
                        status.hall_bias_est = 0.0f;
                        updated = false;
                    } else if (ratio > ((status.slow_count >= 3) ? 0.20f : 0.25f)) { // 0.2~0.25:低速模式、pll模式
                        // Slow mode: the velocity is measured directly from
                        // inter-sample spacing rather than through the PLL
                        // filter.  Hysteresis (enter at 0.25, leave at 0.20)
                        // keeps quantization jitter in ratio from chattering
                        // back and forth at the slow/PLL boundary.
                        if (status.slow_count < 3) {
                            status.slow_count++;
                        } else {
                            if (status.prev_time_since_update > 0.0f) { // 低速模式
                                // Two-edge sliding window.  Unlike hall_v2, no
                                // read-delay (+dt) term is needed here: slow mode
                                // zeroes time_since_update in this source pass and
                                // sets updated=false, so ISR_UpdateOutput's
                                // unconditional += dt_ still runs while its own reset
                                // is skipped.  That one-tick head start means the
                                // value read here is already the full inter-edge
                                // interval.  hall_v2 reads the same counter in the
                                // source pass, but the PLL path zeroes it in the
                                // output pass *after* that increment, so hall_v2's
                                // reads come up one dt_ short per interval -- hence
                                // the dt_ it adds back to each.  Adding that here
                                // would over-inflate this full interval into an
                                // underestimate.
                                // 没有加 dt_，是因为低速路径和 PLL 路径清零时间计数的时机不同
                                status.integral = status.velocity =
                                    (2.0f * delta) / (status.time_since_update + status.prev_time_since_update); // 两个有效时间间隔
                            } else {
                                status.integral = status.velocity = delta / status.time_since_update; // 一个有效时间间隔
                            }
                            // Force the filtered position to match the compensated
                            // value at transition points.  The two-edge velocity
                            // is already unbiased, so no DC correction is applied.
                            reset_to_compensated = true; // 强制位置对齐，并跳过常规 PLL 更新
                            status.prev_time_since_update = status.time_since_update;
                            status.time_since_update = 0.0f;
                            status.hall_bias_est = 0.0f;
                            updated = false;
                        }
                    } else if (status.time_since_update > 0.0f) { // PLL位置跟踪
                        // PLL mode (its DC bias is removed downstream against
                        // hall_v2).
                        status.slow_count = 0;
                        status.prev_time_since_update = 0.0f;
                    }
                }

                break;
            }
            case SourceConfig::kQuadrature: {
                const auto *quad_status = &this_aux->quadrature; // 正交编码器状态
                if (!quad_status->active) {
                    break;
                }
                const auto old_raw = status.raw; // 上一采样周期的原始编码器读数
                const auto old_filtered_value = status.filtered_value; // 更新前的滤波后数值

                status.raw = quad_status->value;
                const auto delta = WrapIntCpr(status.raw - old_raw, config.cpr); // 相邻采样的环形计数差

                // 更新位置信息
                status.offset_value = WrapIntCpr(static_cast<int32_t>(status.offset_value + delta * config.sign), config.cpr);
                status.nonce++;
                status.active_velocity = true;

                // Index 索引信号检测(Z)--绝对位置参考
                if (!status.active_theta && config.incremental_index >= 1) {
                    const auto *index_status = &aux_status_[config.incremental_index == 2 ? 1 : 0]->index;
                    // TODO: Maybe optionally require a minimum velocity?
                    if (index_status->value) {
                        // This is our index time.
                        status.offset_value = config.offset;
                        status.active_theta = true;
                        status.active_absolute = true;

                        if (config_.output.source == static_cast<int8_t>(i)) {
                            // This is an "absolute" encoder which can warp its
                            // position.  In order for our "position_relative" to
                            // remain continuous, the modulo must be updated
                            // correspondingly.
                            // 位置突变处理：重新建立绝对参考时维持相对位置的连续性
                            const float ratio =
                                WrapBalancedCpr(static_cast<float>(status.offset_value) - static_cast<float>(old_filtered_value), config.cpr) *
                                output_cpr_scale_;
                            const int64_t adjustment = (1ll << 24) * static_cast<int32_t>((1l << 24) * ratio);
                            status_.position_relative_modulo = WrappingSub(status_.position_relative_modulo, adjustment);
                        }
                    }
                }
                updated = true;
                break;
            }
            case SourceConfig::kIndex: {
                const auto &index_status = &this_aux->index; // 索引状态
                if (!index_status->active) {
                    break;
                }
                if (index_status->value) {
                    status.offset_value = config.offset;
                    status.filtered_value = status.offset_value;
                    status.active_theta = true;
                    status.active_absolute = true;
                } else {
                    status.active_theta = false;
                    status.active_absolute = false;
                }
                break;
            }
            default: {
                MJ_ASSERT(false);
                break;
            }
            }

            const float cpr = config.cpr;
            const float inv_cpr = config.cached_inv_cpr;

            if (config.debug_override >= 0) { // 调试位置覆盖
                status.active_theta = true;
                status.active_velocity = true;
                status.active_absolute = true;
                status.offset_value = config.debug_override;
                status.compensated_value = config.debug_override;
                status.filtered_value = config.debug_override;
                updated = true;
            } else if (config.cached_any_compensation_enabled) { // 编码器补偿表
                // 补偿磁编码器安装偏心、周期性测量误差等非线性误差
                status.compensated_value = WrapCpr(
                    status.offset_value +
                        lerp(config.compensation_table, config.compensation_scale / 127.0f, static_cast<float>(status.offset_value) * inv_cpr) * cpr,
                    cpr, inv_cpr);
            } else { // 无插值补偿
                status.compensated_value = status.offset_value;
            }

            status.time_since_update += dt_;

            if (!status.active_theta && !status.active_velocity) { // 角度和速度都无效时，跳过后续 PLL 计算
                continue;
            }

            if (updated) {
                if (!old_active_velocity && status.active_velocity) { // 首次获得有效速度反馈
                    // This is our first update.  Just snap to the position.
                    // 估算位置对齐到补偿位置,避免 PLL 从任意初始位置开始追踪，产生巨大的初始误差
                    status.filtered_value = status.compensated_value;
                    status.integral = 0.0f;
                    status.velocity = 0.0f;
                    status.hall_bias_est = 0.0f;
                    status.time_since_update = 0.0f;
                } else if (!old_active_theta && status.active_theta) { // 之前已经具备有效速度，只是现在才获得有效角度
                    // Our velocity was valid before, so leave it alone.
                    // 仅修正位置，不清除已经建立的速度估算
                    status.filtered_value = status.compensated_value;
                } else if (config.pll_filter_hz != 0.0f) {
                    // We check this in config.
                    // MJ_ASSERT(config.pll_filter.enabled);

                    // PLL 滤波
                    const float unwrapped_error = -(status.filtered_value - status.compensated_value);
                    const float error = WrapBalancedCpr(unwrapped_error, cpr, inv_cpr);

                    status.integral += status.time_since_update * filter.ki * error;
                    status.velocity = status.integral + filter.kp * error;

                    // Online DC bias estimate: The position PLL uses both
                    // falling and rising hall effect edges.  For constant speed
                    // motion, this results in it reciving update intervals of
                    // alternating sides, as the rise time is slower than the
                    // fall time.  For the formulation of PLL filter we use,
                    // that results in a steady state DC bias versus the true
                    // velocity.
                    //
                    // Track that varying offset between the PLL velocity and
                    // the two-edge velocity (which is free of the rise/fall
                    // asymmetry) and subtract it from the *reported* velocity
                    // downstream.  The loop state itself is left raw, so the
                    // filter keeps its full acceleration tracking and the slow
                    // estimate never injects v2's transient lag.
                    if (config.type == SourceConfig::kHall && status.hall_v2 != 0.0f) { // Hall PLL 速度偏差自适应补偿
                        // 估算 PLL 速度与双边沿参考速度之间的直流偏差
                        status.hall_bias_est +=
                            kHallBiasAdapt * ((status.integral - status.hall_v2) - status.hall_bias_est); // PLL 积分速度 - 双边沿测速
                    }

                    // We don't let our velocity get beyond 1 revolution in 8
                    // encoder samples.
                    // // 估算速度对应的每次编码器采样位移不超过一圈的八分之一
                    const float max_velocity = 0.125f * cpr / status.time_since_update;
                    status.integral = ISR_Limit(status.integral, -max_velocity, max_velocity);
                    status.velocity = ISR_Limit(status.velocity, -max_velocity, max_velocity);
                } else {
                    status.filtered_value = status.compensated_value;
                    status.integral = 0.0f;
                    status.velocity = 0.0f;
                }

                status.time_since_update = 0.0f;
            } else {
                if (status.time_since_update > config.timeout_s && config.type != SourceConfig::kHall) { // 超时保护(Hall 编码器除外)
                    status.active_velocity = false;
                    status.active_theta = false;
                    status.active_absolute = false;
                }
            }

            // 位置预测
            status.filtered_value += dt_ * status.velocity;

            // For some types of encoders, we force the position to exactly
            // match the compensated value.
            if (reset_to_compensated) { // 强制电角度
                status.filtered_value = status.compensated_value;
            }

            // Hall 编码器位置预测误差限制
            if (config.type == SourceConfig::kHall) {
                const auto err =
                    WrapBalancedCpr(status.filtered_value - status.compensated_value, cpr, inv_cpr); // 预测位置超前或落后实际 Hall 参考位置
                const float velocity_sign = status.velocity > 0.0f ? 1.0f : -1.0f; // 速度方向
                const float signed_err = err * velocity_sign;
                const float max_err = std::min(1.0f, 0.5f + std::abs(status.velocity) / 10.0f); // 动态误差上限
                // Decay the stale velocity only once the next edge is
                // overdue.  In slow mode the dead-reckoned error sweeps
                // 0 -> 1 count every inter-edge interval by construction, so
                // any error threshold below max_err fires deterministically
                // near the end of every sector even with a perfect velocity
                // estimate, imposing a sawtooth on the reported velocity at
                // the hall edge rate.
                //
                // "Overdue" is judged against two predictors of the expected
                // inter-edge time, decaying only when the elapsed time
                // exceeds both.  They are not independent -- in steady-state
                // slow mode err equals velocity * elapsed time, so
                // err > max_err is itself a time threshold at
                // max_err / velocity, i.e. the mean of the last two intervals
                // -- but they fail in different directions, so their max is a
                // better predictor than either alone:
                //
                //  * err > max_err (elapsed > mean of last two intervals via
                //    the two-edge velocity): robust when
                //    prev_time_since_update is stale or unrepresentative,
                //    e.g. near the slow/PLL hysteresis boundary; gating on
                //    time alone measurably degrades those regimes.
                //  * elapsed > margin * previous interval: robust when the
                //    velocity estimate is high, and keeps ordinary hall
                //    placement spread (sectors a few percent wider than the
                //    two-interval mean predicts) from triggering the decay
                //    at the tail of every wide sector.
                //
                // The position clamp below needs no time evidence: past the
                // boundary the position is provably wrong regardless.
                if (signed_err > max_err) { // Hall 预测位置超前，换相位置限幅
                    const bool overdue =
                        (status.prev_time_since_update <= 0.0f) || (status.time_since_update > kHallOverdueMargin * status.prev_time_since_update);
                    if (overdue) { // Hall 边沿长时间未更新，衰减速度
                        // 当该滤波系数处于 0～1 之间时，速度将逐渐衰减
                        // 这可以解决电机实际已经减速或停止，但 PLL 仍根据旧速度持续预测位置的问题
                        status.integral *= hall_overdue_filter_;
                        status.velocity *= hall_overdue_filter_;
                    }
                    if (&config == commutation_config_) { // 强制预测位置限幅
                        status.filtered_value = status.compensated_value + ISR_Limit(err, -max_err, max_err);
                    }
                }

                // 新的 Hall 边沿到达
                if (updated && &config == commutation_config_) {
                    // 将估算位置约束在参考位置附近半个 Hall 计数之内
                    // If we actually were updated and are being used for
                    // commutation, further ensure that we are no more than 0.5
                    // away at the transition point.
                    const float err2 = WrapBalancedCpr(status.filtered_value - status.compensated_value, cpr, inv_cpr);
                    status.filtered_value = status.compensated_value + ISR_Limit(err2, -0.5f, 0.5f);
                }

                // Lost-tracking recovery: if no hall transition has been
                // seen in much longer than the prior inter-sample interval
                // (capped so a near-stopped motor still recovers in
                // bounded time), exponentially slew filtered_value toward
                // the centre of the current hall sector
                // (compensated + 0.5 ticks) and decay the velocity estimate
                // toward zero with the same time constant.  This bounds the
                // commutation angle error at +/- (sector_width / 2) of the
                // rotor's true electrical angle regardless of how stale the
                // inter-sample velocity estimate has become, so the motor
                // always has at least cos(60°) = 0.5 of its commanded
                // torque available to "unstick" itself.
                //
                // Decaying velocity matches the heuristic's premise: once
                // the timeout has elapsed we have evidence the motor is
                // *not* moving as fast as the prior inter-sample interval
                // suggested, so the stale velocity should not be trusted
                // to keep advancing filtered_value through the sector.
                // Hall 丢失跟踪恢复算法(如堵转)
                if (&config == commutation_config_ && status.slow_count >= 3 && config.hall_lost_tracking_scale > 0.0f &&
                    config.hall_lost_tracking_tau_s > 0.0f) { // 恢复检测参数有效、时间常数有效、低速态
                    // 丢失跟踪时间阈值
                    const float scaled = config.hall_lost_tracking_scale * status.prev_time_since_update;
                    const float threshold =
                        (status.prev_time_since_update > 0.0f) ? std::min(scaled, config.hall_lost_tracking_max_s) : config.hall_lost_tracking_max_s;
                    if (status.time_since_update > threshold) { // 预测位置拉回 Hall 扇区中心
                        const float alpha = dt_ / config.hall_lost_tracking_tau_s; // 恢复比例
                        const float target_err = WrapBalancedCpr((status.compensated_value + 0.5f) - status.filtered_value, cpr, inv_cpr);

                        // 堵转或 Hall 丢失跟踪恢复
                        status.filtered_value = WrapCpr(status.filtered_value + alpha * target_err, cpr, inv_cpr);

                        // 同步衰减速度
                        status.velocity *= (1.0f - alpha);
                        status.integral *= (1.0f - alpha);
                    }
                }
            }

            status.filtered_value = WrapCpr(status.filtered_value, cpr, inv_cpr);
        }
    }

    // 在中断中将输入钳位到给定范围
    // value：处理中的数值
    // min：允许范围的下界
    // max：允许范围的上界
    static float ISR_Limit(float value, float min, float max) MOTEUS_CCM_ATTRIBUTE
    {
        if (value < min) {
            return min;
        }
        if (value > max) {
            return max;
        }
        return value;
    }

    // 位置信息(方向+偏移)
    // nonce：数据更新序号
    // value：请求位置
    // offset：偏移量
    // sign：决定输出方向的符号
    // cpr：编码器每圈的计数
    // active_absolute：当前反馈能提供绝对位置参考
    // status：供调用方读取或更新的运行状态
    bool ISR_UpdateAbsoluteSource(uint8_t nonce, uint32_t value, int32_t offset, int32_t sign, uint32_t cpr, bool active_absolute,
                                  SourceStatus *status) MOTEUS_CCM_ATTRIBUTE
    {
        if (nonce == status->nonce) {
            return false;
        }

        // 位置信息(方向+偏移)
        status->offset_value = WrapIntCpr((static_cast<int32_t>(value) + offset) * sign, cpr);
        status->nonce = nonce;
        status->active_velocity = true;
        status->active_theta = true;
        status->active_absolute = active_absolute;
        return true;
    }

    // 双编码器绝对位置
    void ISR_SetOutputPositionNearestHelper(float value) MOTEUS_CCM_NOINLINE_ATTRIBUTE
    {
        // 主位置编码器的运行状态及配置
        const auto &output_status = status_.sources[config_.output.source];
        const auto &output_config = config_.sources[config_.output.source];

        // 主编码器计数转圈数->转换为输出轴位置->加入零点及方向修正
        const float output_value = WrapBalancedCpr(
            ((output_status.filtered_value / output_config.cpr) * output_ambiguity_scale_ + config_.output.offset) * config_.output.sign,
            output_ambiguity_scale_);

        [&]() {
            // 参考编码器绝对位置
            if (config_.output.reference_source >= 0) {
                const auto &reference_source = status_.sources[config_.output.reference_source];

                const auto &reference_config = config_.sources[config_.output.reference_source];

                // 参考编码器位置
                const float reference_value =
                    WrapBalancedCpr((reference_source.filtered_value / reference_config.cpr + config_.output.offset) * config_.output.sign, 1.0f);

                // 双编码器消除位置歧义(单圈--减速器造成的单圈内位置歧义+多圈--输出轴整数圈位置歧义)
                if (status_.sources[config_.output.source].active_absolute && status_.sources[config_.output.reference_source].active_absolute &&
                    output_ambiguity_scale_ < 1.0f) { // 主编码器位置重复周期小于输出轴一圈
                    // We have an active reference and a reduction.  Here, we need
                    // to use the reference to resolve the reduction ambiguity, then
                    // count integral multiples from the requested value.

                    // 两候选周期 X_ref/r_a
                    const float integral_offsets_lower = std::floor(reference_value / output_ambiguity_scale_);

                    const float integral_offsets_upper = integral_offsets_lower + 1;

                    // 两候选编码器位置
                    const float maybe_lower_value = integral_offsets_lower * output_ambiguity_scale_ + output_value;

                    const float maybe_upper_value = integral_offsets_upper * output_ambiguity_scale_ + output_value;

                    // 最接近参考编码器的位置
                    float first_disambiguation = 0.0f;
                    if (std::abs(maybe_lower_value - reference_value) < std::abs(maybe_upper_value - reference_value)) {
                        first_disambiguation = maybe_lower_value;
                    } else {
                        first_disambiguation = maybe_upper_value;
                    }

                    // Now do the integral number of counts from the requested value.
                    // 多圈处理 K_rev=round(X_req - X1)、X_final=X1+K_rev
                    const float requested_offset = std::round(value - first_disambiguation);
                    const float final_value = first_disambiguation + requested_offset;

                    status_.position_raw = FloatToInt(final_value);

                    return;
                } else if (!status_.sources[config_.output.source].active_absolute) { // 主编码器不是绝对值编码器
                    // Just position ourselves relative to the reference, ignoring
                    // the output source, which is only relative.
                    status_.position_raw = FloatToInt(reference_value);
                    return;
                }
            }

            // We are going to assume we have no reference.  In this case,
            // we just disambiguate to the nearest output source ambiguity.
            // 单编码器(直选最近的周期)
            const float integral_offsets = std::round((value - output_value) / output_ambiguity_scale_);

            const float final_value = output_value + integral_offsets * output_ambiguity_scale_;
            status_.position_raw = FloatToInt(final_value);
        }();

        // No matter what, make our floating point position correct and
        // update our homed status to output.
        status_.position = IntToFloat(status_.position_raw);

        status_.homed = Status::kOutput;
    }

    template <typename Array>
    // 周期性查表线性插值函数
    // array：周期性标定补偿表
    // scale：补偿表数据的缩放系数
    // ratio：当前归一化位置，通常为 0～1
    static float lerp(const Array &array, float scale, float ratio)
    {
        const auto array_size = array.size(); // 获取补偿表大小

        const auto left_index = std::min<int>(array_size - 1, ratio * array_size);

        // %:编码器而言，360° 与 0° 是同一个机械位置，所以补偿表必须能够首尾衔接
        const auto right_index = (left_index + 1) % array_size;

        // 前位置位于左侧采样点到右侧采样点之间的X%处
        const auto fraction = (ratio - static_cast<float>(left_index) / array_size) * array_size;
        const float left_comp = array[left_index] * scale; // 左侧补偿
        const float right_comp = array[right_index] * scale; // 右侧补偿

        // You might think that
        //
        // left_comp + (right_comp - left_comp) * fraction
        //
        // would be faster, but experiments prove that not to be the case.
        return (left_comp * (1.0f - fraction)) + (right_comp * fraction);
    }

    Config config_; // 本实例保留的运行配置
    BldcServoMotor motor_; // 电机
    Status status_; // 供模块维护和上报的状态

    const aux::AuxStatus *const aux_status_[2]; // 辅助端口状态
    const aux::AuxConfig *const aux_config_[2]; // 辅助端口配置
    uint8_t aux_epoch_[2] = {}; // 辅助端口更新代次

    mjlib::base::inplace_function<void()> config_updated_; // 配置已更新

    // Values cached after config changes to make runtime computation
    // faster.
    float dt_ = 1.0f / 30000.0f; // 位置估算器的更新周期，单位为秒
    float hall_overdue_filter_ = 1.0f; // 霍尔逾期滤波

    // How late a hall edge must be, relative to the previous inter-edge
    // interval, before dead-reckoning past the sector boundary decays
    // the velocity estimate (in slow mode; outside slow mode
    // prev_time_since_update is zero and the decay applies as soon as
    // the boundary is crossed).  Sized to cover typical hall placement
    // spread of a few percent.
    static constexpr float kHallOverdueMargin = 1.05f; // 霍尔逾期裕量

    // Per-edge adaptation rate of the DC bias estimate (hall_bias_est).
    // This is set somewhat arbitrarily to get decent results across a
    // range of accelerations on test data.  Ideally it would be instead
    // structured to be relative to the configured PLL bandwidth, but
    // that is work, and this is "good enough" for now.
    // PLL 估计速度与双边沿参考速度进行比较，慢慢估计系统性偏差，再从对外报告的速度中减掉
    static constexpr float kHallBiasAdapt = 0.02f;

    const SourceConfig *commutation_config_ = nullptr; // 换相配置
    const SourceStatus *commutation_status_ = nullptr; // 换相状态
    float commutation_pole_scale_ = 1.0f; // 计算极对数对应的电角度系数
    float commutation_rotor_scale_ = 1.0f; // 换相转子比例系数
    float output_ambiguity_scale_ = 1.0f; // 输出端位置比例系数
    const SourceConfig *output_config_ = nullptr; // 输出配置
    const SourceStatus *output_status_ = nullptr; // 输出状态
    float output_cpr_scale_ = 1.0f; // 输出每圈计数比例系数
    int64_t output_encoder_step_ = 0; // 编码器一圈对应输出轴定点位置增量
    int32_t output_encoder_step_hb_1_4_ = 0; // 输出编码器步长 hb14
    int32_t output_encoder_step_hb_3_4_ = 0; // 输出编码器步长 hb34

    struct PllFilterConstants {
        float kp = 0.0f; // 比例增益
        float ki = 0.0f; // 积分增益
    };
    std::array<PllFilterConstants, kNumSources> pll_filter_constants_; // 锁相环滤波常数
};

} // namespace moteus

namespace mjlib
{
namespace base
{

template <> struct IsEnum<moteus::MotorPosition::SourceConfig::Type> {
    static constexpr bool value = true; // 标记该类型满足当前编译期特征

    using T = moteus::MotorPosition::SourceConfig::Type;
    // 返回映射
    static constexpr std::array<std::pair<T, const char *>, T::kNumTypes> map()
    {
        return {{
            {T::kNone, "none"},
            {T::kSpi, "spi"},
            {T::kUart, "uart"},
            {T::kQuadrature, "quadrature"},
            {T::kHall, "hall"},
            {T::kIndex, "index"},
            {T::kSineCosine, "sine_cosine"},
            {T::kI2C, "i2c"},
            {T::kSensorless, "sensorless"},
            {T::kBissC, "bissc"},
        }};
    }
};

template <> struct IsEnum<moteus::MotorPosition::SourceConfig::Reference> {
    static constexpr bool value = true; // 标记该类型满足当前编译期特征

    using R = moteus::MotorPosition::SourceConfig::Reference;
    // 返回映射
    static constexpr std::array<std::pair<R, const char *>, 2> map()
    {
        return {{
            {R::kRotor, "rotor"},
            {R::kOutput, "output"},
        }};
    }
};

template <> struct IsEnum<moteus::MotorPosition::Status::Error> {
    static constexpr bool value = true; // 标记该类型满足当前编译期特征

    using E = moteus::MotorPosition::Status::Error;
    // 返回映射
    static constexpr std::array<std::pair<E, const char *>, E::kNumErrors> map()
    {
        return {{
            {E::kNone, "none"},
            {E::kMotorNotConfigured, "motor_not_conf"},
            {E::kInvalidConfig, "invalid_config"},
            {E::kSourceError, "source_error"},
            {E::kDiscontinuousOffset, "discontinuous_offset"},
        }};
    }
};

template <> struct IsEnum<moteus::MotorPosition::Status::Homed> {
    static constexpr bool value = true; // 标记该类型满足当前编译期特征

    using H = moteus::MotorPosition::Status::Homed;
    // 返回映射
    static constexpr std::array<std::pair<H, const char *>, 3> map()
    {
        return {{
            {H::kRelative, "relative"},
            {H::kRotor, "rotor"},
            {H::kOutput, "output"},
        }};
    }
};

} // namespace base
} // namespace mjlib
