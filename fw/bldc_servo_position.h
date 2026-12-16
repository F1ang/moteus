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

#include "mjlib/base/assert.h"

#include "fw/bldc_servo_structs.h"
#include "fw/ccm.h"
#include "fw/measured_hw_rev.h"
#include "fw/motor_position.h"

namespace moteus
{

// We put these functions into a class merely so that we can leave
// them in the header and also have a section definition.
class BldcServoPosition
{
public:
    static void DoVelocityModeLimits( // 速度模式限制
        BldcServoStatus *status, const BldcServoConfig *config, float period_s, BldcServoCommandData *data, float velocity) MOTEUS_CCM_ATTRIBUTE
    {

        if (!std::isnan(data->velocity_limit)) { // 目标速度限幅
            if (velocity > data->velocity_limit) {
                velocity = data->velocity_limit;
            }
            if (velocity < -data->velocity_limit) {
                velocity = -data->velocity_limit;
            }
        }

        // We may have accel or velocity limits here or both, but we don't
        // care about position, only about velocity.
        if (!std::isnan(data->accel_limit)) { // 加速度限制
            const float dv = velocity - *status->control_velocity;
            const float initial_sign = (dv > 0.0f) ? 1.0f : -1.0f;
            const float acceleration = data->accel_limit * initial_sign;

            status->control_acceleration = acceleration;
            *status->control_velocity += acceleration * period_s; // 单周期加速度积分->速度(速度斜坡限制算法)

            // 速度过冲检测
            const float final_sign = (velocity > *status->control_velocity) ? 1.0f : -1.0f;
            if (final_sign != initial_sign) { // 到达或越过目标速度
                status->control_acceleration = 0.0f;
                status->control_velocity = velocity;
                status->trajectory_done = true;
            }
        } else {
            // We must have only a velocity limit.  This is easy.
            status->control_acceleration = 0.0f;
            status->control_velocity = velocity; // 目标速度
            status->trajectory_done = true;
        }
    }

    // dx=目标位置-当前位置
    static void DoVelocityOnlyLimit( // 只有速度限制，没有加速度限制
        BldcServoStatus *status, float dx, BldcServoCommandData *data, float velocity, float period_s) MOTEUS_CCM_ATTRIBUTE
    {
        const float initial_sign = dx < 0.0f ? 1.0f : -1.0f;
        status->control_acceleration = 0.0f;
        status->control_velocity = -initial_sign * data->velocity_limit; // 速度符号跟踪目标位置

        // 预测下一周期剩余距离 dx(k+1) = dx-v*t
        const float next_dx = dx - *status->control_velocity * period_s;
        const float final_sign = (next_dx < 0.0f) ? 1.0f : -1.0f;

        // Will we complete this cycle?
        if (final_sign != initial_sign) { // 越过目标位置
            data->position = std::numeric_limits<float>::quiet_NaN();
            data->position_relative_raw.reset();
            status->control_velocity = velocity;
            status->trajectory_done = true;
        }
    }

    // Compute deceleration needed to reach target position starting
    // from a given velocity.
    //
    // v_abs: absolute velocity relative to target
    // inv_2dx: precomputed 1.0f / (2.0f * dx_abs) for efficiency
    static float ComputeRequiredDecel(float v_abs, float inv_2dx)
    { // 计算所需减速度
        return (v_abs * v_abs) * inv_2dx; // V^2 = 2aΔx
    }

    // 相对距离=>加速、减速、匀速
    // data：供当前操作读取或更新的数据
    // a：最大允许加速度幅值
    // v0：本周期更新前的控制速度
    // vf：最终目标速度
    // dx：目标位置减去当前控制位置
    // dt：控制周期
    // 加速度(当前位置、速度、目标速度)
    // return 加速度
    static float CalculateAcceleration(BldcServoCommandData *data, float a, float v0, float vf, float dx, float dt) MOTEUS_CCM_ATTRIBUTE
    {
        // This logic is broken out primarily so that early-return can be
        // used as a control flow mechanism to aid factorization.

        const float v0_abs = std::abs(v0);

        // If we are overspeed, we always slow down to the velocity
        // limit first.
        // 超速保护
        if (std::isfinite(data->velocity_limit) && v0_abs > data->velocity_limit) {
            return std::copysign(a, -v0); // 反向加速度
        }

        // Perform all operations in the target reference frame,
        // i.e. we'll transform our frame so that the target velocity is
        // 0.
        const auto v_frame = v0 - vf; // 相对于目标参考系的速度
        const float v_frame_abs = std::abs(v_frame); // 相对速度 -> V0=0

        // 相对速度与剩余位置距离是否同向
        if ((v_frame * dx) >= 0.0f && dx != 0.0f) { // 靠近目标中
            // We are moving towards the target (in the target frame).
            // V0=0=>Vr^2 = 2aDb
            const float inv_2a = 1.0f / (2.0f * a);
            const float stop_distance = (v_frame * v_frame) * inv_2a; // 制动距离 a_d
            const float dx_abs = std::abs(dx); // dx 绝对值

            // Precompute reciprocal for ComputeRequiredDecel calls.
            const float inv_2dx = 1.0f / (2.0f * dx_abs);

            if (dx_abs > stop_distance) { // 当前距离大于制动距离
                // We have not yet reached the point of needing to decelerate,
                // which would normally mean accelerating.

                // However, check if we should switch early: if next step
                // would overshoot the ideal switch point, switch now.
                const float v_next = v_frame_abs + a * dt; // 预测下一周期速度
                const float dx_step = (v_frame_abs + v_next) * 0.5f * dt; // 预测本周期运动距离
                const float dx_after = dx_abs - dx_step; // 预测下一周期剩余距离
                const float stop_distance_next = (v_next * v_next) * inv_2a; // 预测下一周期制动距离

                if (dx_after < stop_distance_next) { // 判断是否提前减速
                    // We would switch in the middle of the next cycle, so
                    // instead start decelerating now.
                    // 提前制动距离的减速度值
                    const float required_decel = ComputeRequiredDecel(v_frame_abs, inv_2dx);

                    if (required_decel > a) { // 减速度方向
                        // This really shouldn't happen, but if it does, limit our
                        // deceleration to the intended limit.
                        return std::copysign(a, -v_frame);
                    } else {
                        return std::copysign(required_decel, -v_frame);
                    }
                }

                // With those checks out of the way, we should be good to
                // accelerate now.
                // 继续加速与匀速巡航
                if (std::isnan(data->velocity_limit) || v0_abs < data->velocity_limit) { // 达到速度限制，保持匀速
                    return std::copysign(a, dx);
                } else {
                    return 0.0f; // At velocity limit - cruise
                }
            } else { // 进入减速区
                // We are in the region where we should be decelerating.
                // Decelerate as much as necessary but no more than our limit.

                // 在剩余距离内达到目标速度所需的减速度
                const float required_decel = ComputeRequiredDecel(v_frame_abs, inv_2dx);
                if (required_decel > a) {
                    return std::copysign(a, -v_frame);
                } else {
                    return std::copysign(required_decel, -v_frame);
                }
            }
        }

        // We are moving away.  Try to fix that.
        // 正在远离目标，施加与相对速度相反的最大加速度
        return std::copysign(a, -v_frame);
    }

    // 规划速度和加速度、位置=>判断运动轨迹是否完成
    // status：状态
    // config：模块配置
    // period_s：周期
    // data：数据
    // velocity：速度
    static void DoVelocityAndAccelLimits(BldcServoStatus *status, const BldcServoConfig *config, float period_s, BldcServoCommandData *data,
                                         float velocity) MOTEUS_CCM_ATTRIBUTE
    {

        // This is the most general case.  We decide whether to
        // accelerate, remain constant, or decelerate, then advance the
        // control velocity in an appropriate manner, and finally check
        // for trajectory completion.

        const float a = data->accel_limit; // 最大允许加速度幅值
        const float v0 = *status->control_velocity; // 当前周期开始时的规划速度c
        const float vf = velocity; // 轨迹结束时要求达到的速度

        // What is the delta between our current control state and the
        // command.
        // 剩余位置距离
        // 轨迹规划器使用的是规划位置与目标位置之间的误差，而不是实际电机位置与目标位置之间的误差
        const float dx = MotorPosition::IntToFloat(MotorPosition::WrappingSub(*data->position_relative_raw, *status->control_position_raw));

        if (std::isnan(data->accel_limit)) {
            // We only have a velocity limit, not an acceleration limit.
            // dx=目标位置-当前位置=>速度限制，加速度未限
            DoVelocityOnlyLimit(status, dx, data, velocity, period_s);
            return;
        }

        // 加速度
        const float acceleration = CalculateAcceleration(data, a, v0, vf, dx, period_s);

        status->control_acceleration = acceleration;
        *status->control_velocity += acceleration * period_s; // V1 = V0+a*Ts
        const float v1 = *status->control_velocity; // 本周期更新后的控制速度

        const float vel_lower = std::min(std::abs(v0), std::abs(v1));
        const float vel_upper = std::max(std::abs(v0), std::abs(v1));

        // If this velocity would exceed the velocity limit, or pass
        // through it while decelerating, make sure we have at least one
        // cycle exactly at the velocity limit so we will properly enter
        // the "cruise" phase.  The cruise direction is the direction the
        // controller is heading (v1); v0 may be zero, or even oppositely
        // signed if a single step crossed zero.
        if (std::isfinite(data->velocity_limit) && vel_lower < data->velocity_limit &&
            vel_upper > data->velocity_limit) { // 当前速度或更新后的速度未超过限制=>巡航
            status->control_acceleration = 0.0f;
            status->control_velocity = std::copysign(data->velocity_limit, v1);
        }

        const float v1_final = *status->control_velocity; // v1 最终

        const float signed_vel_lower = std::min(v0, v1_final); // 有符号速度下限
        const float signed_vel_upper = std::max(v0, v1_final); // 有符号速度上限

        // Precompute values that will be used multiple times below.
        const float dx_abs = std::abs(dx);
        const float v_frame_final = v1_final - vf;
        const float v_frame_final_abs = std::abs(v_frame_final);

        // We will consider this trajectory completed if both:
        // 1. The velocity crossed or reached target velocity
        // 2. The position is close enough to target
        const bool target_cross = signed_vel_lower <= vf && signed_vel_upper >= vf; // 速度跨越目标
        const bool target_near = v_frame_final_abs < (a * 0.5f * period_s); // 速度接近目标

        // When evaluating velocity "closeness" as the gate for checking
        // position, we use closing rate when it's larger than target
        // velocity.  This ensures we complete even if the current closing
        // rate is small because of numerical precision.
        const float v_for_threshold = std::max(v_frame_final_abs, std::abs(vf)); // 位置接近目标

        // For the position portion, we're done if our position is close
        // enough to complete.  We consider within 10 timesteps as "close
        // enough".
        const bool position_near = (dx_abs <= v_for_threshold * 10.0f * period_s); // 位置接近目标

        // 速度和位置都靠近目标=>轨迹完成
        if ((target_cross || target_near) && position_near) {
            data->position = std::numeric_limits<float>::quiet_NaN();
            data->position_relative_raw.reset();
            status->control_acceleration = 0.0f;
            status->control_velocity = vf;
            status->trajectory_done = true;
        }
    }

    // 选择轨迹规划模式
    static void UpdateTrajectory(BldcServoStatus *status, const BldcServoConfig *config, float period_s, BldcServoCommandData *data,
                                 float velocity) MOTEUS_CCM_ATTRIBUTE
    {
        // Clamp the desired velocity to our limit if we have one.
        if (!std::isnan(data->velocity_limit)) { // 限制目标速度
            if (velocity > data->velocity_limit) {
                velocity = data->velocity_limit;
            }
            if (velocity < -data->velocity_limit) {
                velocity = -data->velocity_limit;
            }
        }

        if (!data->position_relative_raw) { // 没有位置目标
            DoVelocityModeLimits(status, config, period_s, data, velocity); // 速度模式限制
        } else {
            DoVelocityAndAccelLimits(status, config, period_s, data, velocity); // 规划速度和加速度、位置=>判断运动轨迹是否完成
        }
    }

    // 运动参数规划UpdateCommand()->ISR_DoCurrent()
    // status->control_position_raw;  // 规划后的目标位置
    // status->control_velocity;      // 规划后的目标速度
    // status->control_acceleration;  // 规划后的目标加速度
    static float UpdateCommand(BldcServoStatus *status, // 伺服控制运行状态
                               const BldcServoConfig *config, // 伺服控制配置参数
                               const BldcServoPositionConfig *position_config, // 机械位置及边界配置
                               const MotorPosition::Status *position, // 	编码器位置反馈状态
                               int64_t absolute_relative_delta, // 绝对位置与相对位置的定点偏差
                               float period_s, // 控制周期
                               BldcServoCommandData *data, // 上层运动控制指令
                               float velocity) MOTEUS_CCM_ATTRIBUTE
    { // 请求目标速度（rev/s）

        if (std::isnan(velocity)) { // 是否需要轨迹规划
            velocity = 0.0f;
        }

        // We go to some lengths in our conversions to and from
        // control_position_raw so as to avoid converting a float directly to
        // an int64, which calls out to a system library that is pretty
        // slow.
        // 根据速度限制与加速度限制是否配置，决定是否执行轨迹规划
        if (std::isnan(data->velocity_limit) && std::isnan(data->accel_limit)) {
            status->trajectory_done = true;
            status->control_acceleration = 0.0f;
            status->control_velocity = velocity;
        } else if (!!data->position_relative_raw || !std::isnan(velocity)) {
            status->trajectory_done = false;
        }

        if (!!data->position_relative_raw && std::isnan(data->velocity_limit) && std::isnan(data->accel_limit)) { // 无轨迹限制，直接使用指令位置
            // With no limits, we immediately set the control position and
            // velocity.
            status->control_position_raw = *data->position_relative_raw;
            data->position = std::numeric_limits<float>::quiet_NaN();
            data->position_relative_raw.reset();
            status->control_acceleration = 0.0f;
            status->control_velocity = velocity;
        } else if (!status->control_position_raw) { // 首次建立控制位置
            status->control_position_raw = position->position_relative_raw;

            status->control_acceleration = 0.0f;
            if (std::abs(status->velocity_filt) < config->velocity_zero_capture_threshold) { // 速度设计
                status->control_velocity = 0.0f;
            } else {
                status->control_velocity = status->velocity_filt;
            }
        }

        // Capture the velocity before we update the trajectory
        // 保存更新前的速度->规划
        const float v0 = status->control_velocity.value_or(0.0f);
        if (!status->trajectory_done) {
            UpdateTrajectory(status, config, period_s, data, velocity);
        }

        // v1 will be the velocity after the trajectory update, before max
        // velocity clamp.
        // 规划后速度
        const float v1 = status->control_velocity.value_or(0.0f);
        if (*status->control_velocity > status->motor_max_velocity) { // 限制物理最大速度
            status->control_acceleration = 0.0f;
            status->control_velocity = status->motor_max_velocity;
        } else if (*status->control_velocity < -status->motor_max_velocity) {
            status->control_acceleration = 0.0f;
            status->control_velocity = -status->motor_max_velocity; // 电机模型计算出的速度上限
        }

        auto velocity_command = *status->control_velocity; // 用户设置的轨迹规划速度限制

        // Perform our position integration.
        // 运动学位置积分=>加速或减速阶段；匀速阶段
        const float step = [&]() {
            // When acceleration is non-zero, velocity is ramping - use average
            // for exact kinematic integration.
            if (status->control_acceleration != 0.0f) {
                return (v0 + v1) * 0.5f * period_s;
            }
            // When acceleration is zero (velocity-only mode or at limit),
            // use final velocity for the full timestep.
            return velocity_command * period_s;
        }();

        // This fixed point formulation limits our usable velocity to
        // 20kHz modulo the position scale at a 40kHz switching frequency.
        // 1.2 million RPM should be enough for anybody?
        // 位置更新
        const int64_t int64_step = (static_cast<int64_t>(static_cast<int32_t>((static_cast<float>(1ll << 32) * step))) << 16);
        status->control_position_raw = MotorPosition::WrappingAdd(*status->control_position_raw, int64_step);

        // 目标位置更新
        if (data->position_relative_raw && !std::isnan(velocity)) {
            const float tstep = velocity * period_s; // 按目标速度计算的单周期位置增量
            // 转为内部定点位置格式的单周期目标位移
            const int64_t tint64_step = (static_cast<int64_t>(static_cast<int32_t>((static_cast<float>(1ll << 32) * tstep))) << 16);
            data->position_relative_raw = MotorPosition::WrappingAdd(*data->position_relative_raw, tint64_step); // 目标位置
        }

        // 位置滑差限制(假设电机堵转，实际位置始终为0，但内部运动轨迹还在不断向前推进=>出错)
        if (std::isfinite(config->max_position_slip) && !data->synthetic_theta) {
            const int64_t current_position = position->position_relative_raw; // 实际位置
            const int64_t slip = MotorPosition::FloatToInt(config->max_position_slip); // 最大位置滑差

            // 位置误差
            const int64_t error = MotorPosition::WrappingSub(current_position, *status->control_position_raw);
            if (error < -slip) {
                *status->control_position_raw = MotorPosition::WrappingAdd(current_position, slip);
            }
            if (error > slip) {
                *status->control_position_raw = MotorPosition::WrappingSub(current_position, slip);
            }
        }

        // 速度滑差限制
        if (std::isfinite(config->max_velocity_slip) && !data->synthetic_theta) {
            const float slip = config->max_velocity_slip; // 滑差
            const float error = status->velocity - *status->control_velocity; // 记录本次操作的错误状态
            if (error < -slip) {
                status->control_acceleration = 0.0f;
                status->control_velocity = status->velocity + slip;
            }
            if (error > slip) {
                status->control_acceleration = 0.0f;
                status->control_velocity = status->velocity - slip;
            }
        }

        // 机械位置边界限制
        bool hit_limit = false; // 达到限值
        const auto delta = absolute_relative_delta; // 差值

        const auto saturate = [&](auto value, auto compare) MOTEUS_CCM_ATTRIBUTE {
            if (std::isnan(value)) {
                return;
            }

            // 绝对位置边界转换为相对位置边界
            const auto limit_value = MotorPosition::WrappingSub(MotorPosition::FloatToInt(value), delta);
            if (compare(MotorPosition::WrappingSub(*status->control_position_raw, limit_value), 0)) {
                status->control_position_raw = limit_value;
                hit_limit = true;
            }
        };

        // 机械位置边界限制
        if (!data->ignore_position_bounds) {
            saturate(position_config->position_min, [](auto l, auto r) { return l < r; });
            saturate(position_config->position_max, [](auto l, auto r) { return l > r; });
        }

        // 检查当前控制位置和停止位置，进行保护
        if (!!data->stop_position_relative_raw) {
            const int64_t stop_position_raw = *data->stop_position_relative_raw; // 停止位置原始
            auto sign = [](auto value) MOTEUS_CCM_ATTRIBUTE -> float { // 速度方向
                if (value < 0) {
                    return -1.0f;
                }
                if (value > 0) {
                    return 1.0f;
                }
                return 0.0f;
            };

            // 是否进入停止保护(判断规划位置是否已经越过停止位置，并且还在继续远离它)
            if (sign(MotorPosition::WrappingSub(*status->control_position_raw, stop_position_raw)) * velocity_command > 0.0f) {
                // We are moving away from the stop position.  Force it to be
                // there and zero out our velocity command.
                status->control_position_raw = stop_position_raw;
                status->control_acceleration = 0.0f;
                status->control_velocity = 0.0f;
                status->trajectory_done = true;
                data->position = std::numeric_limits<float>::quiet_NaN();
                data->position_relative_raw.reset();
                data->velocity = 0.0f;
                hit_limit = true; // 停止位置触发
            }
        }

        if (hit_limit) { // 停止位置触发
            // We have hit a limit.  Assume a velocity of 0.
            velocity_command = 0.0f;
            status->control_acceleration = 0.0f;
            status->control_velocity = 0.0f;
        }

        // 绝对控制位置X_abs = X_rel + ΔX
        status->control_position =
            !status->control_position_raw
                ? std::numeric_limits<float>::quiet_NaN()
                : MotorPosition::IntToFloat(MotorPosition::WrappingAdd(*status->control_position_raw, absolute_relative_delta));

        return velocity_command; // 规划速度(实际-规划-目标)
    }
};

} // namespace moteus

// 情况一：速度较低，达不到最大减速度
// 情况二：速度较高，可以达到最大减速度 == > Jerk 制动
// // S形规划
// static bool JerkRoomToGo(
//       const JerkState& state, float vf, float af, float dx,
//       const JerkLimits& limits) MOTEUS_CCM_ATTRIBUTE {
//     const float dir = (dx < 0.0f) ? -1.0f : 1.0f;

//     // There is if, after one more cycle of accelerating toward the
//     // target, we could still stop short of it with some margin.
//     const auto next = AdvanceJerk(state, dir * limits.accel, limits); // 预测继续加速一个周期
//     const float next_vf = vf + af * limits.dt; // 预测目标下一周期速度
//     const float next_dx =
//         dx - ((state.v + next.v) - (vf + next_vf)) * 0.5f * limits.dt; // 预测下一周期剩余距离

//     // 转换到目标参考系
//     JerkState next_relative;
//     next_relative.v = next.v - next_vf;
//     next_relative.a = next.a - af;

//     // Jerk 受限的制动距离
//     const auto stop = CalculateJerkStop(next_relative, af, limits);

//     // 制动裕量 固定的位置死区裕量+动态制动裕量系数*（D_stop - D_final）
//     const float margin =
//         kJerkPositionDeadband +
//         kJerkStopMargin * std::abs(stop.dx - stop.final_dx);

//     return (next_dx - stop.dx) * dir > margin; // 判断是否继续加速
//   }

//   // Advance a jerk limited trajectory by one cycle.  `dx` is the
//   // distance to the target position, or nullptr if there is none
//   // and only `velocity` is to be reached.
//   //
//   // This is out of line so that there is only one copy.
//   // S 曲线轨迹规划主函数
//   static void DoJerkLimited(
//       BldcServoStatus* status,
//       float period_s,
//       BldcServoCommandData* data,
//       float velocity,
//       const float* dx) MOTEUS_CCM_NOINLINE_ATTRIBUTE {
//     const auto limits = MakeJerkLimits(data, period_s);
//     JerkState state;
//     state.v = *status->control_velocity;
//     state.a = status->control_acceleration;

//     // The target is the commanded velocity, which may itself be
//     // accelerating.
//     // 目标速度和目标加速度
//     const float acceleration = TargetAcceleration(data, velocity);
//     float v_des = velocity;
//     float a_des = acceleration;

//     // 提前结束加速，防止速度超限
//     if (acceleration != 0.0f) {
//       // It will stop accelerating upon reaching the velocity limit.
//       // Something following it has to begin doing so sooner, so as
//       // to arrive at the limit with no acceleration.
//       const float sign = (acceleration < 0.0f) ? -1.0f : 1.0f;
//       const float until_limit = data->velocity_limit - sign * velocity;
//       if (until_limit * 2.0f * limits.jerk <= acceleration * acceleration) {
//         v_des = sign * data->velocity_limit;
//         a_des = 0.0f;
//       }
//     }

//     // 轨迹完成判断
//     if (JerkAtVelocity(state, v_des, a_des, limits) &&
//         (!dx || std::abs(*dx) <= kJerkPositionTolerance)) {
//       if (dx) { // 强制对齐目标位置
//         status->control_position_raw = *data->position_relative_raw;
//         data->position = std::numeric_limits<float>::quiet_NaN();
//         data->position_relative_raw.reset();
//       }
//       // This cycle ends where the target will then be.
//       status->control_acceleration = a_des;
//       status->control_velocity = v_des + a_des * limits.dt;
//       status->trajectory_done = true;
//       return;
//     }

//     // With a position, head toward it at the velocity limit for as
//     // long as there is room, and then match the target.  If that
//     // overshoots, we head back once it can be recovered.
//     // 当存在位置目标，并且 JerkRoomToGo() 判断还有足够空间时，
//     // 不需要立即匹配最终目标速度，而是先以更快的速度接近目标位置
//     bool unlimited = false;
//     if (dx && JerkRoomToGo(state, velocity, acceleration, *dx, limits)) { // 是否进入高速接近阶段
//       const float dir = (*dx < 0.0f) ? -1.0f : 1.0f;
//       unlimited = std::isnan(data->velocity_limit);
//       v_des = unlimited ? dir : dir * data->velocity_limit;
//       a_des = 0.0f;
//     }

//     // 轨迹状态更新
//     const auto next = AdvanceJerk(
//         state,
//         unlimited ? v_des * limits.accel :
//         VelocityTargetAcceleration(state, v_des, a_des, limits),
//         limits);
//     status->control_acceleration = next.a;
//     status->control_velocity = next.v;
//   }

//   static void DoVelocityModeLimits(
//       BldcServoStatus* status,
//       const BldcServoConfig* config,
//       float period_s,
//       BldcServoCommandData* data,
//       float velocity) MOTEUS_CCM_ATTRIBUTE {

//     if (!std::isnan(data->velocity_limit)) { // 目标速度限幅
//       if (velocity > data->velocity_limit) { velocity = data->velocity_limit; }
//       if (velocity < -data->velocity_limit) { velocity = -data->velocity_limit; }
//     }

//     if (JerkLimited(data)) { // S 曲线轨迹规划主函数
//       DoJerkLimited(status, period_s, data, velocity, nullptr);
//       return;
//     }

//     // 传统速度斜坡规划
//     // We may have accel or velocity limits here or both, but we don't
//     // care about position, only about velocity.
//     if (!std::isnan(data->accel_limit)) {
//       const float dv = velocity - *status->control_velocity;
//       const float initial_sign = (dv > 0.0f) ? 1.0f : -1.0f;
//       const float acceleration = data->accel_limit * initial_sign;

//       status->control_acceleration = acceleration;
//       *status->control_velocity += acceleration * period_s;
//       const float final_sign =
//           (velocity > *status->control_velocity) ? 1.0f : -1.0f;
//       if (final_sign != initial_sign) {
//         FollowTarget(status, period_s, data, velocity);
//       }
//     } else {
//       // We must have only a velocity limit.  This is easy.
//       FollowTarget(status, period_s, data, velocity);
//     }
//   }