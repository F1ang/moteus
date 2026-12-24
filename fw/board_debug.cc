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

#include "fw/board_debug.h"

#include <cctype>
#include <cstdlib>
#include <functional>
#include <numeric>

#include "mbed.h"

#include "mjlib/base/inplace_function.h"
#include "mjlib/base/tokenizer.h"
#include "mjlib/base/visitor.h"

#include "fw/as5047.h"
#include "fw/bldc_servo.h"
#include "fw/bootloader.h"
#include "fw/drv8323.h"
#include "fw/moteus_hw.h"
#include "fw/strtof.h"

/* ---------------------- 电机调试命令、编码器校准、电机相位校准、数据统计和调试接口 --------------------- */

namespace base = mjlib::base;
namespace micro = mjlib::micro;
namespace multiplex = mjlib::multiplex;

namespace moteus
{
constexpr float kCalibrationStep = 0.002; // 校准步长
constexpr float kMaxCalPoleCount = 50.0f; // 最大校准磁极计数

namespace
{
// 执行一次递归调用，用于调试栈行为
// count：正在累计或遍历的数量
// callback：操作完成或事件发生时调用的回调
void recurse(int count, base::inplace_function<void(int)> callback)
{
    callback(count - 1);
}

// 解析电机调试命令中的可选参数，并写入 CommandData
// 如：d pos 1.0 0.5 2.0 p0.5 d0.2
// command：指令
// tokenizer：命令分词器
// valid_options：命令接受的选项集合
bool ParseOptions(BldcServo::CommandData *command, base::Tokenizer *tokenizer, const char *valid_options)
{
    while (tokenizer->remaining().size()) {
        const auto token = tokenizer->next(); // 词元
        // We accept optional arguments, each prefixed by a single
        // character.
        if (token.size() < 1) {
            continue;
        }
        const char option = token[0]; // 选项
        if (::strchr(valid_options, option) == nullptr) {
            return false;
        }

        const auto maybe_value = Strtof(&token[1]); // 将字符串转换为浮点数
        if (!maybe_value) {
            return false;
        }
        const auto value = *maybe_value; // 处理中的数值
        switch (option) {
        case 'p': { // Kp 缩放
            command->kp_scale = value;
            break;
        }
        case 'd': {
            command->kd_scale = value;
            break;
        }
        case 'i': { // 	电流限制缩放
            command->ilimit_scale = value;
            break;
        }
        case 's': {
            command->stop_position = value;
            break;
        }
        case 'f': {
            command->feedforward_Nm = value;
            break;
        }
        case 't': {
            command->timeout_s = value;
            break;
        }
        case 'a': {
            command->accel_limit = value;
            break;
        }
        case 'v': {
            command->velocity_limit = value;
            break;
        }
        case 'o': { // 固定电压覆盖
            command->fixed_voltage_override = value;
            break;
        }
        case 'c': {
            command->fixed_current_override = value;
            break;
        }
        case 'b': { // 是否忽略位置限制
            command->ignore_position_bounds = value != 0.0f;
            break;
        }
        case 'q': { // 	电感测量轴
            command->meas_ind_axis = static_cast<int8_t>(value);
            break;
        }
        default: {
            return false;
        }
        }
    }
    return true;
}
} // namespace

class BoardDebug::Impl
{
public:
    struct HistogramSource;

    // 构造函数初始化(内存池、命令管理器、遥测管理器、Multiplex 通信服务、电机控制对象)
    // pool：为长生命周期对象分配存储的内存池
    // command_manager：注册并分派诊断命令
    // telemetry_manager：注册可供上位机读取的遥测数据
    // multiplex_protocol：多路复用协议
    // bldc_servo：无刷电机伺服
    Impl(micro::Pool *pool, micro::CommandManager *command_manager, micro::TelemetryManager *telemetry_manager,
         multiplex::MicroServer *multiplex_protocol, BldcServo *bldc_servo)
        : multiplex_protocol_(multiplex_protocol)
        , bldc_(bldc_servo)
    {
        command_manager->Register("d",
                                  std::bind(&Impl::HandleCommand, this, std::placeholders::_1, std::placeholders::_2)); // 注册了一个名为 d 的命令

        data_update_ = telemetry_manager->Register("board_debug", &data_); // 将 data_ 注册到遥测系统
    }

    // 调试DEBUG
    void PollMillisecond()
    {
        if (motor_cal_mode_ != kNoMotorCal) {
            DoCalibration(); // 电机相位校准
        }
        if (histogram_active_) {
            DoHistogram(); // 把采样数据放进直方图
        }
    }

    // Histogram 数据统计
    // source：来源
    // spec：规格
    bool ParseHistogramChannel(HistogramSource *source, const std::string_view &spec)
    {
        // The format of this specification is a single character source:
        //
        //  t - electrical theta
        //  c - compensated
        //  f - filtered
        //  o - offset
        //  r - raw
        //  v - pll output velocity
        //  ... etc ...
        //
        // followed by an optional single digit to specify the encoder
        // channel, and then an optional list of non-digit flags:
        //
        //  d - derivative

        source->derivative = false;

        if (spec.size() < 2) {
            return true;
        }
        switch (spec[1]) { // Histogram 数据统计
        case 't': {
            source->type = HistogramSource::kElectricalTheta;
            break;
        }
        case 'c': {
            source->type = HistogramSource::kEncoderCompensated;
            break;
        }
        case 'f': {
            source->type = HistogramSource::kEncoderFiltered;
            break;
        }
        case 'o': {
            source->type = HistogramSource::kEncoderOffset;
            break;
        }
        case 'r': {
            source->type = HistogramSource::kEncoderRaw;
            break;
        }
        case 'v': {
            source->type = HistogramSource::kEncoderVelocity;
            break;
        }
        case 'd': {
            source->type = HistogramSource::kCurrentD;
            break;
        }
        case 'q': {
            source->type = HistogramSource::kCurrentQ;
            break;
        }
        case 'e': {
            source->type = HistogramSource::kPositionError;
            break;
        }
        case 'E': {
            source->type = HistogramSource::kPositionErrorRate;
            break;
        }
        default: {
            return true;
        }
        }

        size_t offset = 2; // 偏移量

        if (spec.size() <= offset) {
            return false;
        }

        if (spec[2] >= '0' && spec[2] <= '9') {
            const int ch = spec[2] - '0'; // 通道
            // motor_config.sources / motor_position.sources are
            // std::array<..., kNumSources>; accepting digits >= kNumSources
            // would later index past the end of those arrays in
            // SampleHistogram().
            if (ch >= MotorPosition::kNumSources) {
                return true;
            }
            source->encoder_channel = ch;
            offset += 1;
        }

        for (; offset < spec.size(); offset++) {
            switch (spec[offset]) {
            case 'd': {
                source->derivative = true;
                break;
            }
            default: {
                return true;
            }
            }
        }

        return false;
    }

    // 电机相位校准
    void DoCalibration()
    {
        if (bldc_->status().mode == BldcServo::Mode::kFault || bldc_->status().mode == BldcServo::Mode::kPositionTimeout) {
            if (write_outstanding_) {
                return;
            }

            WriteMessage(cal_response_, "CAL fault\r\n");
            cal_response_ = {};
            motor_cal_mode_ = kNoMotorCal;

            return;
        }

        const auto &motor_position = bldc_->motor_position(); // 位置数据
        const auto &motor_config = *bldc_->motor_position_config(); // 位置配置
        const int commutation_source = motor_config.commutation_source; // 换相的编码器通道

        // 获取经过补偿的编码器位置
        const uint64_t raw = static_cast<uint64_t>(static_cast<uint32_t>(motor_position.sources[commutation_source].compensated_value));
        const uint64_t cpr = motor_config.sources[commutation_source].cpr; // 编码器每圈计数值
        // 位置原始
        const uint16_t position_raw = static_cast<uint16_t>(std::min<uint64_t>(65535, (raw * 65536ll) / cpr)); // 统一映射到0～65535

        if (cal_old_position_raw_) { // 编码器位置变化量
            // 差值
            const int32_t delta = static_cast<int16_t>(position_raw - *cal_old_position_raw_);
            cal_position_delta_ += delta;
        }
        const bool phase_complete = std::abs(cal_position_delta_) > 65536; // 相位完成
        cal_old_position_raw_ = position_raw;

        cal_count_++;

        // 最大时间毫秒
        const float kMaxTimeMs = 2.f * // margin
                                 2.f * // up and down
                                 1000.f * // ms in s
                                 kMaxCalPoleCount / cal_speed_;

        if (cal_count_ > kMaxTimeMs) {
            // Whoops, something is wrong.  Either this motor has a *lot* of
            // poles, or the magnet isn't functioning properly.  Just end
            // with an error.
            if (write_outstanding_) {
                return;
            }

            WriteMessage(cal_response_, "CAL timeout\r\n");
            cal_response_ = {};
            motor_cal_mode_ = kNoMotorCal;

            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kStopped;

            bldc_->Command(command); // 发送底层接口

            return;
        }

        // 正向校准完成后，进入反向校准
        // 正向校准
        //   ↓
        // 检测编码器转过一圈
        //   ↓
        // 反向校准
        //   ↓
        // 再次检测编码器转过一圈
        //   ↓
        // 校准完成
        if (phase_complete) {
            switch (motor_cal_mode_) {
            case kPhaseUp: {
                motor_cal_mode_ = kPhaseDown;
                cal_position_delta_ = 0;
                break;
            }
            case kCurrentPhaseUp: {
                motor_cal_mode_ = kCurrentPhaseDown;
                cal_position_delta_ = 0;
                break;
            }
            case kPhaseDown: // fall through
            case kCurrentPhaseDown: {
                // Try to write out our final message.
                if (write_outstanding_) {
                    return;
                }

                if (motor_cal_mode_ == kPhaseDown) {
                    WriteMessage(cal_response_, "CAL done\r\n");
                } else {
                    WriteMessage(cal_response_, "CALI done\r\n");
                }
                cal_response_ = {};
                motor_cal_mode_ = kNoMotorCal;

                BldcServo::CommandData command; // 指令
                command.mode = BldcServo::Mode::kStopped;

                bldc_->Command(command);

                return;
            }
            case kNoMotorCal: {
                MJ_ASSERT(false);
                break;
            }
            }
        }

        if ((cal_count_ % 10) == 0 && !write_outstanding_) {
            const auto &status = bldc_->status(); // 供调用方读取或更新的运行状态

            // 电角度
            const uint16_t theta = (motor_cal_mode_ == kPhaseUp || motor_cal_mode_ == kPhaseDown)
                                       ? cal_phase_
                                       : static_cast<int>(bldc_->status().electrical_theta / (2.0f * kPi) * 65536.0f);

            ::snprintf(out_message_, sizeof(out_message_), "%d %d %u i1=%d i2=%d i3=%d d=%ld\r\n", motor_cal_mode_, theta, position_raw,
                       static_cast<int>(status.cur1_A * 1000), static_cast<int>(status.cur2_A * 1000), static_cast<int>(status.cur3_A * 1000),
                       cal_position_delta_);
            write_outstanding_ = true;
            AsyncWrite(*cal_response_.stream, out_message_, [this](auto) { write_outstanding_ = false; });
        }

        switch (motor_cal_mode_) {
        case kPhaseUp: // fall through
        case kPhaseDown: {
            // speed of 1 is 1 electrical phase per second
            const int kStep = static_cast<int>(cal_speed_ * 65536.0f / 1000.0f); // 步长

            cal_phase_ += ((motor_cal_mode_ == kPhaseUp) ? 1 : -1) * kStep;

            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kVoltageFoc; // 电压 FOC 校准

            command.theta = (cal_phase_ / 65536.0f) * 2.0f * kPi; // 通过不断改变 theta，使定子磁场旋转
            command.voltage = cal_magnitude_;
            bldc_->Command(command);
            break;
        }
        case kCurrentPhaseUp: // fall through
        case kCurrentPhaseDown: {
            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kPosition; // 电流控制模式校准
            command.position = std::numeric_limits<float>::quiet_NaN(); // 位置控制
            command.velocity = cal_speed_ * ((motor_cal_mode_ == kCurrentPhaseUp) ? 1.0f : -1.0f);
            command.fixed_current_override = cal_magnitude_;
            command.ignore_position_bounds = true;

            bldc_->Command(command);
            break;
        }
        case kNoMotorCal: {
            MJ_ASSERT(false);
            break;
        }
        }
    }

    // 采集零电流读数，用于确定电流通道的偏移
    void DoCurrentCalibration() {}

    // 调试命令入口
    // 如，d dq 1.0 2.0 = cmd_text = dq 参数1 = 1.0 参数2 = 2.0
    // message：消息
    // response：响应
    void HandleCommand(const std::string_view &message, const micro::CommandManager::Response &response)
    {
        base::Tokenizer tokenizer(message, " "); // 命令分词器
        const auto cmd_text = tokenizer.next(); // 指令文本
        if (cmd_text == "led") { // LED 控制
            const auto which_led = tokenizer.next(); // 选择的指示灯
            const auto state = tokenizer.next(); // 本次操作读取或更新的运行状态

            if (which_led.empty() || state.empty()) {
                WriteMessage(response, "ERR invalid led command\r\n");
                return;
            }

            DigitalOut *const led = (which_led == "1") ? &led1_ : &led2_; // 指示灯
            bool *const led_state = (which_led == "1") ? &data_.led1 : &data_.led2; // 指示灯状态
            const bool value = (state != "0"); // 待设置或检查的逻辑值

            *led = !value; // Our LEDs are active low.
            *led_state = value;
            WriteOk(response);

            data_update_();
            return;
        }

        if (cmd_text == "stop") {
            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kStopped;

            bldc_->Command(command);
            WriteOk(response);
            return;
        }

        if (cmd_text == "raw") {
            const auto maybe_pwm1 = Strtof(tokenizer.next()); // 解析或查找得到的可选 PWM1
            const auto maybe_pwm2 = Strtof(tokenizer.next()); // 解析或查找得到的可选 PWM2
            const auto maybe_pwm3 = Strtof(tokenizer.next()); // 解析或查找得到的可选 PWM3

            if (!maybe_pwm1 || !maybe_pwm2 || !maybe_pwm3) {
                WriteMessage(response, "ERR missing pwm value\r\n");
                return;
            }

            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kPwm;
            command.pwm.a = *maybe_pwm1;
            command.pwm.b = *maybe_pwm2;
            command.pwm.c = *maybe_pwm3;

            bldc_->Command(command);
            WriteOk(response);
            return;
        }

        if (cmd_text == "pwm") {
            const auto maybe_phase = Strtof(tokenizer.next()); // 解析或查找得到的可选相位
            const auto maybe_magnitude = Strtof(tokenizer.next()); // 解析或查找得到的可选幅值
            const auto maybe_phase_rate = Strtof(tokenizer.next()); // 解析或查找得到的可选相位速率

            if (!maybe_phase || !maybe_magnitude) {
                WriteMessage(response, "ERR missing phase or mag\r\n");
                return;
            }

            const float phase = *maybe_phase; // 相位
            const float magnitude = *maybe_magnitude; // 幅值

            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kVoltageFoc;

            command.theta = phase;
            command.voltage = magnitude;

            if (!!maybe_phase_rate) {
                command.theta_rate = *maybe_phase_rate;
            }

            bldc_->Command(command);
            WriteOk(response);
            return;
        }

        if (cmd_text == "cal") {
            const auto magnitude_str = tokenizer.next(); // 幅值字符串

            if (magnitude_str.empty()) {
                WriteMessage(response, "ERR missing mag\r\n");
                return;
            }

            cal_speed_ = 1.0f;

            while (tokenizer.remaining().size()) {
                const auto token = tokenizer.next(); // 词元

                // We accept optional arguments, each prefixed by a single character.

                if (token.size() < 1) {
                    continue;
                }
                const char option = token[0]; // 选项

                const auto maybe_value = Strtof(&token[1]); // 解析或查找得到的可选数值
                if (!maybe_value) {
                    WriteMessage(response, "ERR unknown cal option\r\n");
                    return;
                }

                switch (option) {
                case 's': {
                    cal_speed_ = *maybe_value;
                    break;
                }
                default: {
                    WriteMessage(response, "ERR unknown cal option\r\n");
                    return;
                }
                }
            }

            // Do we at least have a rotor level home on our commutation
            // source?
            const auto &motor_position = bldc_->motor_position(); // 电机位置
            if (motor_position.error != MotorPosition::Status::kNone) {
                WriteMessage(response, "ERR encoder configuration error\r\n");
                return;
            }
            if (!motor_position.theta_valid) {
                WriteMessage(response, "ERR no theta available\r\n");
                return;
            }

            cal_response_ = response;
            motor_cal_mode_ = kPhaseUp;
            cal_phase_ = 0.;
            cal_count_ = 0;
            cal_old_position_raw_.reset();
            cal_position_delta_ = 0;

            const auto maybe_magnitude = Strtof(magnitude_str); // 解析或查找得到的可选幅值
            if (!maybe_magnitude) {
                WriteMessage(response, "ERR malformed mag\r\n");
                return;
            }
            cal_magnitude_ = *maybe_magnitude;

            write_outstanding_ = true;
            AsyncWrite(*cal_response_.stream, "CAL start 2\r\n", [this](auto) { write_outstanding_ = false; });

            return;
        }

        if (cmd_text == "cali") {
            cal_speed_ = 1.0f;
            cal_magnitude_ = 0.0f;

            while (tokenizer.remaining().size()) {
                const auto token = tokenizer.next(); // 词元

                if (token.size() < 1) {
                    continue;
                }
                const char option = token[0]; // 选项

                const auto maybe_value = Strtof(&token[1]); // 解析或查找得到的可选数值
                if (!maybe_value) {
                    WriteMessage(response, "ERR unknown cali option\r\n");
                    return;
                }

                switch (option) {
                case 's': {
                    cal_speed_ = *maybe_value;
                    break;
                }
                case 'i': {
                    cal_magnitude_ = *maybe_value;
                    break;
                }
                default: {
                    WriteMessage(response, "ERR unknown cali option\r\n");
                    return;
                }
                }
            }

            // Do we at least have a rotor level home on our commutation
            // source?
            const auto &motor_position = bldc_->motor_position(); // 电机位置
            if (motor_position.error != MotorPosition::Status::kNone) {
                WriteMessage(response, "ERR encoder configuration error\r\n");
                return;
            }
            if (!motor_position.theta_valid) {
                WriteMessage(response, "ERR no theta available\r\n");
                return;
            }

            cal_response_ = response;
            motor_cal_mode_ = kCurrentPhaseUp;
            cal_count_ = 0;
            cal_old_position_raw_.reset();
            cal_position_delta_ = 0;

            write_outstanding_ = true;
            AsyncWrite(*cal_response_.stream, "CALI start 1\r\n", [this](auto) { write_outstanding_ = false; });

            return;
        }

        if (cmd_text == "v") { // 三相电压
            const auto maybe_a = Strtof(tokenizer.next()); // 解析或查找得到的可选 a
            const auto maybe_b = Strtof(tokenizer.next()); // 解析或查找得到的可选 b
            const auto maybe_c = Strtof(tokenizer.next()); // 解析或查找得到的可选 c

            if (!maybe_a || !maybe_b || !maybe_c) {
                WriteMessage(response, "ERR missing a/b/c voltage\r\n");
                return;
            }

            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kVoltage;
            command.phase_v.a = *maybe_a;
            command.phase_v.b = *maybe_b;
            command.phase_v.c = *maybe_c;

            bldc_->Command(command);
            WriteOk(response);
            return;
        }

        if (cmd_text == "vdq") {
            const auto maybe_d = Strtof(tokenizer.next()); // 解析或查找得到的可选 d
            const auto maybe_q = Strtof(tokenizer.next()); // 解析或查找得到的可选 q

            if (!maybe_d || !maybe_q) {
                WriteMessage(response, "ERR missing d/q voltage\r\n");
                return;
            }

            const float d_V = *maybe_d; // d 轴电压，单位为伏特
            const float q_V = *maybe_q; // q 轴电压，单位为伏特

            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kVoltageDq;

            command.d_V = d_V;
            command.q_V = q_V;

            bldc_->Command(command);
            WriteOk(response);
            return;
        }

        if (cmd_text == "dq") {
            const auto maybe_d = Strtof(tokenizer.next()); // 解析或查找得到的可选 d
            const auto maybe_q = Strtof(tokenizer.next()); // 解析或查找得到的可选 q

            if (!maybe_d || !maybe_q) {
                WriteMessage(response, "ERR missing d/q current\r\n");
                return;
            }

            const float d = *maybe_d; // 调试命令指定的 d 轴分量
            const float q = *maybe_q; // 调试命令指定的 q 轴分量

            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kCurrent;

            command.i_d_A = d;
            command.i_q_A = q;

            bldc_->Command(command);
            WriteOk(response);
            return;
        }

        // 目标位置、速度、力矩
        if (cmd_text == "pos" || cmd_text == "tmt" || cmd_text == "zero") {
            const auto maybe_pos = Strtof(tokenizer.next()); // 解析或查找得到的可选位置
            const auto maybe_vel = Strtof(tokenizer.next()); // 解析或查找得到的可选速度
            const auto maybe_max_t = Strtof(tokenizer.next()); // 解析或查找得到的可选最大 t

            if (!maybe_pos || !maybe_vel || !maybe_max_t) {
                WriteMessage(response, "ERR missing p/v/i\r\n");
                return;
            }

            const float pos = *maybe_pos; // 位置
            const float vel = *maybe_vel; // 速度
            const float max_t = *maybe_max_t; // t 上限

            BldcServo::CommandData command; // 指令
            // We default to no timeout for debug commands.
            command.timeout_s = std::numeric_limits<float>::quiet_NaN();

            if (!ParseOptions(&command, &tokenizer, "pdisftavocb")) {
                WriteMessage(response, "ERR unknown option\r\n");
                return;
            }

            command.mode = (cmd_text == "pos")    ? BldcServo::Mode::kPosition
                           : (cmd_text == "tmt")  ? BldcServo::Mode::kPositionTimeout
                           : (cmd_text == "zero") ? BldcServo::Mode::kZeroVelocity
                                                  : BldcServo::Mode::kStopped;

            command.position = pos;
            command.velocity = vel;
            command.max_torque_Nm = max_t;

            bldc_->Command(command);
            WriteOk(response);
            return;
        }

        if (cmd_text == "within") { // 位置范围限制
            const auto maybe_min = Strtof(tokenizer.next()); // 解析或查找得到的可选允许范围的下界
            const auto maybe_max = Strtof(tokenizer.next()); // 解析或查找得到的可选允许范围的上界
            const auto maybe_max_t = Strtof(tokenizer.next()); // 解析或查找得到的可选最大 t

            if (!maybe_min || !maybe_max || !maybe_max_t) {
                WriteMessage(response, "ERR missing min/max/t\r\n");
                return;
            }

            const float min_pos = *maybe_min; // 位置下限
            const float max_pos = *maybe_max; // 位置上限
            const float max_t = *maybe_max_t; // t 上限

            BldcServo::CommandData command; // 指令
            command.timeout_s = std::numeric_limits<float>::quiet_NaN();

            if (!ParseOptions(&command, &tokenizer, "pditfb")) {
                WriteMessage(response, "ERR unknown option\r\n");
                return;
            }

            command.mode = BldcServo::Mode::kStayWithinBounds;

            command.bounds_min = min_pos;
            command.bounds_max = max_pos;
            command.max_torque_Nm = max_t;

            bldc_->Command(command);

            WriteOk(response);
            return;
        }

        if (cmd_text == "ind") { // 电感测量
            const auto maybe_volt = Strtof(tokenizer.next()); // 解析或查找得到的可选电压
            const auto maybe_period = Strtof(tokenizer.next()); // 解析或查找得到的可选周期

            if (!maybe_volt || !maybe_period) {
                WriteMessage(response, "ERR missing volt/period\r\n");
                return;
            }

            const float volt = *maybe_volt; // 电压
            // Validate as a wide integer first.  meas_ind_period is int8_t,
            // so anything outside [1, 127] would otherwise wrap silently
            // (e.g. 300 -> 44) or trigger the misleading "must > 0" error.
            const int period_int = static_cast<int>(*maybe_period); // 周期整数
            if (period_int <= 0 || period_int > std::numeric_limits<int8_t>::max()) {
                WriteMessage(response, "ERR period must be in 1..127\r\n");
                return;
            }
            const int8_t period = static_cast<int8_t>(period_int); // 周期

            BldcServo::CommandData command; // 指令

            if (!ParseOptions(&command, &tokenizer, "obq")) {
                WriteMessage(response, "ERR unknown option\r\n");
                return;
            }

            command.mode = BldcServo::Mode::kMeasureInductance;

            command.d_V = volt;
            command.meas_ind_period = period;

            bldc_->Command(command);

            WriteOk(response);
            return;
        }

        if (cmd_text == "brake") {
            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kBrake;
            bldc_->Command(command);
            WriteOk(response);
            return;
        }

        if (cmd_text == "exact" || cmd_text == "index" /* deprecated */) {
            const auto maybe_pos = Strtof(tokenizer.next()); // 解析或查找得到的可选位置
            if (!maybe_pos) {
                WriteMessage(response, "ERR missing index value\r\n");
                return;
            }

            const float index_value = *maybe_pos; // 索引数值

            bldc_->SetOutputPosition(index_value);

            WriteOk(response);
            return;
        }

        if (cmd_text == "nearest" || cmd_text == "rezero" /* deprecated */) {
            BldcServo::CommandData command; // 指令
            command.mode = BldcServo::Mode::kStopped;

            const auto maybe_pos_value = Strtof(tokenizer.next()); // 解析或查找得到的可选位置数值
            // 重新设零数值
            const float rezero_value = !maybe_pos_value ? 0.0f : *maybe_pos_value;

            bldc_->SetOutputPositionNearest(rezero_value);

            WriteOk(response);
            return;
        }

        if (cmd_text == "cfg-set-output") {
            const auto maybe_pos_value = Strtof(tokenizer.next()); // 解析或查找得到的可选位置数值
            // 设置数值
            const float set_value = !maybe_pos_value ? 0.0f : *maybe_pos_value;

            // Get us within 1 revolution.
            auto *const config = bldc_->motor_position_config(); // 本模块使用的配置
            config->output.offset = 0.0f;
            bldc_->SetOutputPositionNearest(set_value);

            const float cur_output = bldc_->motor_position().position; // 电流输出
            const float error = set_value - cur_output; // 记录本次操作的错误状态

            config->output.offset += error * config->output.sign;

            bldc_->SetOutputPositionNearest(set_value);

            WriteOk(response);
            return;
        }

        if (cmd_text == "req-reindex") {
            bldc_->RequireReindex();

            WriteOk(response);
            return;
        }

        if (cmd_text == "recapture") {
            bldc_->RecapturePositionVelocity();

            WriteOk(response);
            return;
        }

        // Histogram 数据统计
        if (cmd_text == "hstart") {
            histogram_count_ms_ = 0;

            // Our defaults.
            hist_x_source_.type = HistogramSource::kEncoderCompensated;
            hist_x_source_.encoder_channel = 0;
            hist_x_source_.derivative = false;

            hist_y_source_.type = HistogramSource::kEncoderCompensated;
            hist_y_source_.encoder_channel = 0;
            hist_y_source_.derivative = true;

            hist_xmin_ = 0.0f;
            hist_xmax_ = 1.0f;

            bool err = false; // 误差

            while (true) {
                const auto maybe_option = tokenizer.next(); // 解析或查找得到的可选选项
                if (maybe_option.empty()) {
                    break;
                }

                // Try to parse this.
                if (maybe_option[0] == 'x') {
                    err |= ParseHistogramChannel(&hist_x_source_, maybe_option);
                } else if (maybe_option[0] == 'y') {
                    err |= ParseHistogramChannel(&hist_y_source_, maybe_option);
                } else if (maybe_option[0] == 'm') {
                    // 解析或查找得到的可选直方图横轴最小值
                    const auto maybe_hist_xmin = Strtof(&maybe_option[1]);
                    if (!maybe_hist_xmin) {
                        err = true;
                    } else {
                        hist_xmin_ = *maybe_hist_xmin;
                    }
                } else if (maybe_option[0] == 'M') {
                    // 解析或查找得到的可选直方图横轴最大值
                    const auto maybe_hist_xmax = Strtof(&maybe_option[1]);
                    if (!maybe_hist_xmax) {
                        err = true;
                    } else {
                        hist_xmax_ = *maybe_hist_xmax;
                    }
                } else {
                    err = true;
                }
            }

            if (err) {
                WriteMessage(response, "ERR could not parse hist options\r\n");
                return;
            }

            histogram_active_ = true;
            WriteOk(response);
            return;
        }

        if (cmd_text == "hend") { // 结束统计
            if (!histogram_active_) {
                WriteOk(response);
                return;
            }

            // Stop adding more things.
            histogram_active_ = false;

            // 当前遍历位置的索引
            for (size_t i = 0; i < kHistogramBinCount; i++) {
                histogram_values_[i] /= histogram_counts_[i];
            }

            histogram_response_ = response;
            EmitHistogramResponse(0);
            return;
        }

        if (cmd_text == "die") { // 调用 Mbed 故障处理
            mbed_die();
        }

        if (cmd_text == "assert") { // 主动触发断言失败
            MJ_ASSERT(false);
        }

        if (cmd_text == "stack") { // 测试异常和栈相关故障
            volatile int *ptr = {}; // 当前访问位置的指针
            *ptr = 45;
            Recurse(10000);
            WriteOk(response);
            return;
        }

        if (cmd_text == "loop") { // 	进入无限循环
            for (;;) {
            }
        }

        if (cmd_text == "reset") { // MCU 软件复位
            NVIC_SystemReset();
        }

        if (cmd_text == "flash") { // 进入 Bootloader
            // Ensure everything is stopped!
            MoteusEnsureOff();

            // Use indirect call to avoid linker warning about branch to
            // absolute symbol on Thumb-only CPU (GCC 15+).
            // 跳转到引导程序入口的函数指针
            void (*volatile boot_fn)(uint8_t, USART_TypeDef *, GPIO_TypeDef *, int) = MultiplexBootloader;
            boot_fn(multiplex_protocol_->config()->id, USART1, GPIOA, 8);
            // We should never get here.
            MJ_ASSERT(false);
        }

        WriteMessage(response, "ERR unknown command\r\n");
    }

    // 采集一组调试数据并计入相应的直方图区间
    // source：来源
    // x_axis：x 轴
    float SampleHistogram(HistogramSource *source, bool x_axis)
    {
        // 解析或查找得到的可选限值 x
        auto maybe_limit_x =
            // value：处理中的数值
            [&](float value) {
                if (!x_axis) {
                    return value;
                }
                if (value < 0.0f) {
                    return 0.0f;
                }
                if (value > 1.0f) {
                    return 1.0f;
                }
                return value;
            };

        const auto &motor_position = bldc_->motor_position(); // 电机位置
        const auto &motor_config = *bldc_->motor_position_config(); // 电机配置
        // 编码器每圈的计数
        const float cpr = static_cast<float>(motor_config.sources[source->encoder_channel].cpr);
        const auto &encoder = motor_position.sources[source->encoder_channel]; // 编码器
        const auto &bldc_status = bldc_->status(); // 无刷电机状态

        // 处理中的数值
        const float value = [&]() {
            switch (source->type) {
            case HistogramSource::kNone: {
                return 0.0f;
            }
            case HistogramSource::kElectricalTheta: { // 电角度
                return motor_position.electrical_theta / k2Pi;
            }
            case HistogramSource::kEncoderVelocity: {
                return encoder.velocity;
            }
            case HistogramSource::kEncoderCompensated: { // 补偿后的编码器值
                return encoder.compensated_value / cpr;
            }
            case HistogramSource::kEncoderFiltered: { // 	滤波后的编码器值
                return encoder.filtered_value / cpr;
            }
            case HistogramSource::kEncoderOffset: { // 编码器偏移值
                return encoder.offset_value / cpr;
            }
            case HistogramSource::kEncoderRaw: {
                return encoder.raw / cpr;
            }
            case HistogramSource::kCurrentD: {
                return bldc_status.d_A;
            }
            case HistogramSource::kCurrentQ: {
                return bldc_status.q_A;
            }
            case HistogramSource::kPositionError: {
                return bldc_status.pid_position.error;
            }
            case HistogramSource::kPositionErrorRate: { // 位置误差变化率
                return bldc_status.pid_position.error_rate;
            }
            }
            return 0.0f;
        }();

        if (!source->derivative) {
            return maybe_limit_x(value);
        }

        const float old_value = source->old_value; // 更新前的数值
        source->old_value = value;

        if (histogram_count_ms_ == 0) {
            return 0.0f;
        } else {
            const float velocity = value - old_value; // 速度
            // 折返后
            const float wrapped = HistogramSource::IsCyclic(source->type) ? MotorPosition::WrapBalancedCpr(velocity, 1.0) : velocity;
            return maybe_limit_x(wrapped * 1e3f);
        }
    }

    // 把采样数据放进直方图
    void DoHistogram()
    {
        // 获得 X 和 Y 两个数据
        const float x_value = SampleHistogram(&hist_x_source_, true);
        const float y_value = SampleHistogram(&hist_y_source_, false); // y 数值

        if (histogram_count_ms_ == 0) {
            // Start with everything at 0.  We don't count a sample this
            // first time, so that any numerically differentiated values
            // will be valid.
            // 处理中的数值
            for (auto &value : histogram_values_) {
                value = 0;
            }
            // 处理中的数值
            for (auto &value : histogram_counts_) {
                value = 0;
            }
        } else {
            if (x_value >= hist_xmin_ && x_value <= hist_xmax_) {
                // X 归一化到0～1
                const float scaled_x = (x_value - hist_xmin_) / (hist_xmax_ - hist_xmin_);
                // And after that, we update the current state with a
                // complementary filter.
                // 索引，用于选择当前元素或通道
                const int index =
                    std::max<int>(0, std::min<int>(histogram_values_.size() - 1, static_cast<int32_t>(scaled_x * histogram_values_.size())));

                if (histogram_counts_[index] != std::numeric_limits<uint16_t>::max()) {
                    histogram_values_[index] += y_value;
                    histogram_counts_[index]++;
                }
            }
        }

        histogram_count_ms_++;
    }

    // 将采样直方图编码并输出到调试响应流
    // offset：偏移量
    void EmitHistogramResponse(size_t offset)
    {
        if (offset >= histogram_values_.size()) {
            WriteOk(histogram_response_);
            histogram_response_ = {};
            return;
        }

        ::snprintf(out_message_, sizeof(out_message_), "%d %f\r\n", offset, static_cast<double>(histogram_values_[offset]));
        write_outstanding_ = true;
        AsyncWrite(*histogram_response_.stream, out_message_, [this, offset](auto) {
            write_outstanding_ = false;
            EmitHistogramResponse(offset + 1);
        });
    }

    // 按指定深度递归，用于调试栈行为
    // count：正在累计或遍历的数量
    void Recurse(int count)
    {
        // value：处理中的数值
        recurse(count, [this](int value) { this->Recurse(value - 1); });
    }

    // 写入成功
    // response：响应
    void WriteOk(const micro::CommandManager::Response &response)
    {
        WriteMessage(response, "OK\r\n");
    }

    // 写入消息
    // response：响应
    // message：消息
    void WriteMessage(const micro::CommandManager::Response &response, const std::string_view &message)
    {
        AsyncWrite(*response.stream, message, response.callback);
    }

    struct Data {
        bool led1 = false; // 指示灯 1
        bool led2 = false; // 指示灯 2

        template <typename Archive>
        // 通过归档器 a 逐项访问可序列化的字段
        void Serialize(Archive *a)
        {
            a->Visit(MJ_NVP(led1));
            a->Visit(MJ_NVP(led2));
        }
    };

    Data data_; // 数据
    base::inplace_function<void()> data_update_; // 数据更新

    DigitalOut led1_{g_hw_pins.debug_led1, 1}; // 指示灯 1
    DigitalOut led2_{g_hw_pins.power_led}; // 指示灯 2

    multiplex::MicroServer *multiplex_protocol_; // 多路复用协议
    BldcServo *const bldc_; // 无刷电机

    char out_message_[64] = {}; // 输出消息

    micro::CommandManager::Response cal_response_; // 校准响应

    enum MotorCalMode {
        kNoMotorCal,
        kPhaseUp, // 电压模式正向相位校准
        kPhaseDown,
        kCurrentPhaseUp, // 电流模式正向相位校准
        kCurrentPhaseDown,
    };
    MotorCalMode motor_cal_mode_ = kNoMotorCal; // 电机校准模式
    uint16_t cal_phase_ = 0; // 校准相位
    uint32_t cal_count_ = 0; // 校准计数
    std::optional<uint16_t> cal_old_position_raw_; // 校准先前位置原始
    int32_t cal_position_delta_ = 0; // 校准位置差值
    float cal_magnitude_ = 0.0f; // 校准幅值
    float cal_speed_ = 1.0f; // 校准转速
    bool write_outstanding_ = false; // 写入等待完成

    micro::CommandManager::Response histogram_response_; // 直方图响应

    bool histogram_active_ = false; // 直方图有效
    uint32_t histogram_count_ms_ = 0; // 直方图计数，单位为毫秒

    struct HistogramSource {
        enum Type {
            kNone = 0,

            kElectricalTheta,

            // The actual raw encoder values.
            kEncoderCompensated,
            kEncoderFiltered,
            kEncoderOffset,
            kEncoderRaw,

            // The pll filtered velocity.
            kEncoderVelocity,

            kCurrentD,
            kCurrentQ,

            kPositionError,
            kPositionErrorRate,
        };

        // 判断该数据源是否具有周期回绕特性
        // t：要判断是否会周期回绕的数据源类型
        static bool IsCyclic(Type t)
        {
            switch (t) {
            case kNone:
            case kEncoderVelocity:
            case kCurrentD:
            case kCurrentQ:
            case kPositionError:
            case kPositionErrorRate: {
                return false;
            }
            case kElectricalTheta:
            case kEncoderCompensated:
            case kEncoderFiltered:
            case kEncoderOffset:
            case kEncoderRaw: {
                return true;
            }
            }
            return false;
        }

        Type type = kNone; // 类型
        bool derivative = false; // 导数
        int encoder_channel = 0; // 编码器通道

        // State used for the numerically differentiated encoder options.
        float old_value = 0.0f; // 更新前的数值
    };

    HistogramSource hist_x_source_; // 直方图 x 来源
    HistogramSource hist_y_source_; // 直方图 y 来源

    // Record x positions only between these two values, scaled
    // accordingly.
    float hist_xmin_ = 0.0f; // 直方图横轴最小值
    float hist_xmax_ = 1.0f; // 直方图横轴最大值

    static constexpr size_t kHistogramBinCount = 128; // 直方图分箱计数
    std::array<float, kHistogramBinCount> histogram_values_ = {}; // 直方图数值
    std::array<uint16_t, kHistogramBinCount> histogram_counts_ = {}; // 直方图计数
};

// 构造函数初始化(内存池、命令管理器、遥测管理器、Multiplex 通信服务、电机控制对象)
// pool：为长生命周期对象分配存储的内存池
// command_manager：注册并分派诊断命令
// telemetry_manager：注册可供上位机读取的遥测数据
// micro_server：微型服务
// bldc_servo：无刷电机伺服
BoardDebug::BoardDebug(micro::Pool *pool, micro::CommandManager *command_manager, micro::TelemetryManager *telemetry_manager,
                       multiplex::MicroServer *micro_server, BldcServo *bldc_servo)
    : impl_(pool, pool, command_manager, telemetry_manager, micro_server, bldc_servo)
{
}

// 结束 BoardDebug 实例的生命周期
BoardDebug::~BoardDebug() {}

// 执行每毫秒调度一次的维护工作
void BoardDebug::PollMillisecond()
{
    impl_->PollMillisecond();
}

} // namespace moteus
