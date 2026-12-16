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

#include <cmath>
#include <limits>

#include "mjlib/base/limit.h"
#include "mjlib/base/visitor.h"

#include "fw/ccm.h"

namespace moteus
{

class PID
{
public:
    struct Config {
        float kp = 0.0f; // 比例增益
        float ki = 0.0f; // 积分增益
        float kd = 0.0f; // 微分增益
        float iratelimit = -1.0f; // 积分项每秒允许的最大增量
        float ilimit = 0.0f; // 积分绝对值限制
        float max_desired_rate = 0.0f; // 0 is unlimited 目标变化速度限制
        int8_t sign = 1; // 决定输出方向的符号

        template <typename Archive>
        // 通过归档器 a 逐项访问可序列化的字段
        void Serialize(Archive *a)
        {
            a->Visit(MJ_NVP(kp));
            a->Visit(MJ_NVP(ki));
            a->Visit(MJ_NVP(kd));
            a->Visit(MJ_NVP(iratelimit));
            a->Visit(MJ_NVP(ilimit));
            a->Visit(MJ_NVP(max_desired_rate));
            a->Visit(MJ_NVP(sign));
        }
    };

    struct State {
        float integral = 0.0f; // 已累计的积分项
        // When starting with desired rate limits in place, we by default
        // always accept the first desired command with no limiting (users
        // can of course override this value if they want to start from
        // some predetermined value).
        float desired = std::numeric_limits<float>::quiet_NaN(); // 限速后使用的目标值

        // The following are not actually part of the "state", but are
        // present for purposes of being logged with it.
        float error = 0.0f; // 实测值减去目标值，用于比例和积分项
        float error_rate = 0.0f; // 实测变化率减去目标变化率

        float p = 0.0f; // 比例项对本周期输出的贡献
        float d = 0.0f; // 微分项对本周期输出的贡献
        float pd = 0.0f; // 比例项与微分项之和
        float command = 0.0f; // 本次 PID 运算得到的控制输出

        // 清除累计状态，供下一次运行重新开始
        void Clear() MOTEUS_CCM_ATTRIBUTE
        {
            // We implement this solely for speed, because on at least
            // Cortex-M4, just calling the constructor delegates to memset,
            // which is much slower than memberwise assignment.
            integral = 0.0f; // 	积分

            desired = std::numeric_limits<float>::quiet_NaN();

            error = 0.0f;
            error_rate = 0.0f;
            p = 0.0f;
            d = 0.0f;
            pd = 0.0f;
            command = 0.0f;
        }

        template <typename Archive>
        // 通过归档器 a 逐项访问可序列化的字段
        void Serialize(Archive *a)
        {
            a->Visit(MJ_NVP(integral));
            a->Visit(MJ_NVP(desired));
            a->Visit(MJ_NVP(error));
            a->Visit(MJ_NVP(error_rate));
            a->Visit(MJ_NVP(p));
            a->Visit(MJ_NVP(d));
            a->Visit(MJ_NVP(pd));
            a->Visit(MJ_NVP(command));
        }
    };

    // 初始化 PID 实例
    // config：本模块使用的配置
    // state：本次操作读取或更新的运行状态
    PID(const Config *config, State *state)
        : config_(config)
        , state_(state)
    {
    }

    struct ApplyOptions { // 参数比例
        float kp_scale = 1.0f; // 本次计算使用的比例增益倍率
        float kd_scale = 1.0f; // 本次计算使用的微分增益倍率
        float ilimit_scale = 1.0f; // 本次计算使用的积分限幅倍率

        // 初始化本次控制运算的增益缩放选项
        ApplyOptions() {}
    };

    // PID计算
    // measured：控制回路使用的实测值
    // input_desired：调用方给定的目标值
    // measured_rate：实测变化率
    // input_desired_rate：调用方给定的目标变化率
    // period_s：本次更新对应的周期，单位为秒
    // apply_options：本次控制更新使用的参数
    float Apply(float measured, float input_desired, float measured_rate, float input_desired_rate, float period_s,
                ApplyOptions apply_options = {}) MOTEUS_CCM_ATTRIBUTE
    { // 动态参数缩放
        float desired = {}; // 限速后使用的目标值
        float desired_rate = {}; // 目标变化率

        // First apply max_desired_rate
        // 目标值斜坡限制器
        if (config_->max_desired_rate != 0.0f && std::isfinite(state_->desired)) {
            const float max_step = config_->max_desired_rate * period_s; // 本周期允许的最大步长
            const float proposed_step = input_desired - state_->desired; // 输入目标相对于上周期目标的差值
            // 限速后本周期实际采用的目标增量
            const float actual_step = mjlib::base::Limit(proposed_step, -max_step, max_step);
            desired = state_->desired + actual_step;
            desired_rate = mjlib::base::Limit(input_desired_rate, -config_->max_desired_rate, config_->max_desired_rate);
        } else {
            desired = input_desired;
            desired_rate = input_desired_rate;
        }

        // 误差：实际值减去目标值
        state_->desired = desired;
        state_->error = measured - desired;
        state_->error_rate = measured_rate - desired_rate;

        const float max_i_update = config_->iratelimit * period_s; // 本周期积分项允许增加或减少的最大幅度
        float to_update_i = state_->error * config_->ki * period_s; // 根据误差和周期计算的积分增量
        if (max_i_update > 0.0f) { // 积分
            if (to_update_i > max_i_update) {
                to_update_i = max_i_update;
            } else if (to_update_i < -max_i_update) {
                to_update_i = -max_i_update;
            }
        }

        state_->integral += to_update_i;

        // 积分绝对值限制
        const float ilimit = config_->ilimit * apply_options.ilimit_scale;
        if (state_->integral > ilimit) {
            state_->integral = ilimit;
        } else if (state_->integral < -ilimit) {
            state_->integral = -ilimit;
        }

        state_->p = apply_options.kp_scale * config_->kp * state_->error;
        state_->d = apply_options.kd_scale * config_->kd * state_->error_rate;
        state_->pd = state_->p + state_->d;

        state_->command = config_->sign * (state_->pd + state_->integral);

        return state_->command;
    }

private:
    const Config *const config_; // 本实例保留的运行配置
    State *const state_; // 跨调用保留的运行状态
};

} // namespace moteus
