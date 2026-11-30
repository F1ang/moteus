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

namespace moteus {

// We put these functions into a class merely so that we can leave
// them in the header and also have a section definition.
class BldcServoPosition { // 负责生成平滑的位置、速度、加速度目标
 public:
  // status：供调用方读取或更新的运行状态。
  // config：本模块使用的配置。
  // period_s：本次更新对应的周期，单位为秒。
  // data：供当前操作读取或更新的数据。
  // velocity：速度。
  static void DoVelocityModeLimits( // 速度模式限制
      BldcServoStatus* status,
      const BldcServoConfig* config,
      float period_s,
      BldcServoCommandData* data,
      float velocity) MOTEUS_CCM_ATTRIBUTE {

    if (!std::isnan(data->velocity_limit)) {
      if (velocity > data->velocity_limit) { velocity = data->velocity_limit; }
      if (velocity < -data->velocity_limit) { velocity = -data->velocity_limit; }
    }

    // We may have accel or velocity limits here or both, but we don't
    // care about position, only about velocity.
    if (!std::isnan(data->accel_limit)) { // 加速度限制
      const float dv = velocity - *status->control_velocity;  // 目标速度与控制速度之差。
      const float initial_sign = (dv > 0.0f) ? 1.0f : -1.0f;  // 初始符号。
      const float acceleration = data->accel_limit * initial_sign;  // 加速度。

      status->control_acceleration = acceleration;
      *status->control_velocity += acceleration * period_s;
      // 最终符号。
      const float final_sign =
          (velocity > *status->control_velocity) ? 1.0f : -1.0f;
      if (final_sign != initial_sign) {
        status->control_acceleration = 0.0f;
        status->control_velocity = velocity;
        status->trajectory_done = true;
      }
    } else {
      // We must have only a velocity limit.  This is easy.
      status->control_acceleration = 0.0f;
      status->control_velocity = velocity;
      status->trajectory_done = true;
    }
  }

  // status：供调用方读取或更新的运行状态。
  // dx：控制位置与目标位置之间的有符号距离。
  // data：供当前操作读取或更新的数据。
  // velocity：速度。
  // period_s：本次更新对应的周期，单位为秒。
  static void DoVelocityOnlyLimit( // 只有速度限制，没有加速度限制
      BldcServoStatus* status,
      float dx,
      BldcServoCommandData* data,
      float velocity,
      float period_s) MOTEUS_CCM_ATTRIBUTE {
    const float initial_sign = dx < 0.0f ? 1.0f : -1.0f;  // 初始符号。
    status->control_acceleration = 0.0f;
    status->control_velocity = -initial_sign * data->velocity_limit;

    const float next_dx = dx - *status->control_velocity * period_s;   // 下一次使用的 dx。
    const float final_sign = (next_dx < 0.0f) ? 1.0f : -1.0f;  // 最终符号。

    // Will we complete this cycle?
    if (final_sign != initial_sign) {// 没有加速度斜坡，速度可能发生突变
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
  // v_abs：速度的绝对值。
  // inv_2dx：两倍剩余距离的倒数。
  static float ComputeRequiredDecel(float v_abs, float inv_2dx) { // 计算所需减速度
    return (v_abs * v_abs) * inv_2dx;
  }

  // 核心轨迹规划算法(加速、减速、匀速)：典型的梯形速度规划思想，也能够在短距离下形成三角形速度曲线
  // data：供当前操作读取或更新的数据。
  // a：轨迹允许的加速度幅值。
  // v0：本周期开始时的控制速度。
  // vf：轨迹末端要求达到的速度。
  // dx：控制位置与目标位置之间的有符号距离。
  // dt：时间步长。
  static float CalculateAcceleration(
      BldcServoCommandData* data,
      float a,
      float v0,
      float vf,
      float dx,
      float dt) MOTEUS_CCM_ATTRIBUTE {
    // This logic is broken out primarily so that early-return can be
    // used as a control flow mechanism to aid factorization.

    const float v0_abs = std::abs(v0);  // 更新前控制速度的绝对值。

    // If we are overspeed, we always slow down to the velocity
    // limit first.
    // 当前速度超过速度限制
    if (std::isfinite(data->velocity_limit) &&
        v0_abs > data->velocity_limit) {
      return std::copysign(a, -v0);
    }

    // Perform all operations in the target reference frame,
    // i.e. we'll transform our frame so that the target velocity is
    // 0.

    const auto v_frame = v0 - vf;  // 相对于目标速度的运动速度。
    const float v_frame_abs = std::abs(v_frame);  // 目标参考系中相对速度的绝对值。

    // 判断当前是否朝目标运动
    if ((v_frame * dx) >= 0.0f && dx != 0.0f) {
      // We are moving towards the target (in the target frame).
      const float inv_2a = 1.0f / (2.0f * a);  // 两倍加速度幅值的倒数。
      // 按当前相对速度制动至目标速度所需的距离。
      const float stop_distance = (v_frame * v_frame) * inv_2a;
      const float dx_abs = std::abs(dx);  // dx 绝对值。

      // Precompute reciprocal for ComputeRequiredDecel calls.
      // 计算停止距离
      const float inv_2dx = 1.0f / (2.0f * dx_abs);

      if (dx_abs > stop_distance) { // 距离大于停止距离
        // We have not yet reached the point of needing to decelerate,
        // which would normally mean accelerating.

        // However, check if we should switch early: if next step
        // would overshoot the ideal switch point, switch now.
        const float v_next = v_frame_abs + a * dt;  // 再加速一个周期后的相对速率。
        const float dx_step = (v_frame_abs + v_next) * 0.5f * dt;  // 以本周期平均速度计算的行进距离。
        const float dx_after = dx_abs - dx_step;  // 行进一个周期后到目标的剩余距离。
        // 再加速一个周期后将需要的制动距离。
        const float stop_distance_next = (v_next * v_next) * inv_2a;

        if (dx_after < stop_distance_next) {
          // We would switch in the middle of the next cycle, so
          // instead start decelerating now.
          // 在剩余距离内达到目标速度所需的减速度。
          const float required_decel = ComputeRequiredDecel(v_frame_abs, inv_2dx);

          if (required_decel > a) {
            // This really shouldn't happen, but if it does, limit our
            // deceleration to the intended limit.
            return std::copysign(a, -v_frame);
          } else {
            return std::copysign(required_decel, -v_frame);
          }
        }

        // With those checks out of the way, we should be good to
        // accelerate now.
        if (std::isnan(data->velocity_limit) ||
            v0_abs < data->velocity_limit) { // 达到速度限制，保持匀速
          return std::copysign(a, dx);
        } else {
          return 0.0f;  // At velocity limit - cruise
        }
      } else { // 已经进入减速区域
        // We are in the region where we should be decelerating.
        // Decelerate as much as necessary but no more than our limit.

        // 在剩余距离内达到目标速度所需的减速度。
        const float required_decel =
            ComputeRequiredDecel(v_frame_abs, inv_2dx);
        if (required_decel > a) {
          return std::copysign(a, -v_frame);
        } else {
          return std::copysign(required_decel, -v_frame);
        }
      }
    }

    // We are moving away.  Try to fix that.
    return std::copysign(a, -v_frame);
  }

  // 完整的位置轨迹规划(使用)
  // status：供调用方读取或更新的运行状态。
  // config：本模块使用的配置。
  // period_s：本次更新对应的周期，单位为秒。
  // data：供当前操作读取或更新的数据。
  // velocity：速度。
  static void DoVelocityAndAccelLimits(
      BldcServoStatus* status,
      const BldcServoConfig* config,
      float period_s,
      BldcServoCommandData* data,
      float velocity) MOTEUS_CCM_ATTRIBUTE {

    // This is the most general case.  We decide whether to
    // accelerate, remain constant, or decelerate, then advance the
    // control velocity in an appropriate manner, and finally check
    // for trajectory completion.

    const float a = data->accel_limit;  // 轨迹允许的加速度幅值。

    const float v0 = *status->control_velocity;  // 本周期开始时的控制速度。
    const float vf = velocity;  // 轨迹末端要求达到的速度。

    // What is the delta between our current control state and the
    // command.
    // 控制位置与目标位置之间的有符号距离。
    const float dx = MotorPosition::IntToFloat(
        MotorPosition::WrappingSub(
            *data->position_relative_raw, *status->control_position_raw));

    if (std::isnan(data->accel_limit)) {
      // We only have a velocity limit, not an acceleration limit.
      DoVelocityOnlyLimit(
          status, dx, data, velocity, period_s);
      return;
    }

    // 加速度。
    const float acceleration = CalculateAcceleration(
        data, a, v0, vf, dx, period_s); // 计算本周期加速度

    status->control_acceleration = acceleration;
    *status->control_velocity += acceleration * period_s;
    const float v1 = *status->control_velocity;  // 本周期更新后的控制速度。

    const float vel_lower = std::min(std::abs(v0), std::abs(v1));  // 速度下限。
    const float vel_upper = std::max(std::abs(v0), std::abs(v1));  // 速度上限。

    // If this velocity would exceed the velocity limit, or pass
    // through it while decelerating, make sure we have at least one
    // cycle exactly at the velocity limit so we will properly enter
    // the "cruise" phase.  The cruise direction is the direction the
    // controller is heading (v1); v0 may be zero, or even oppositely
    // signed if a single step crossed zero.
    // 保证速度不超过限制
    if (std::isfinite(data->velocity_limit) &&
        vel_lower < data->velocity_limit &&
        vel_upper > data->velocity_limit) {
      status->control_acceleration = 0.0f;
      status->control_velocity = std::copysign(data->velocity_limit, v1);
    }

    const float v1_final = *status->control_velocity;  // v1 最终。

    const float signed_vel_lower = std::min(v0, v1_final);  // 有符号速度下限。
    const float signed_vel_upper = std::max(v0, v1_final);  // 有符号速度上限。

    // Precompute values that will be used multiple times below.
    const float dx_abs = std::abs(dx);  // dx 绝对值。
    const float v_frame_final = v1_final - vf;  // v 帧最终。
    const float v_frame_final_abs = std::abs(v_frame_final);  // 更新后相对目标速度的绝对值。

    // We will consider this trajectory completed if both:
    // 1. The velocity crossed or reached target velocity
    // 2. The position is close enough to target
    // // 判断轨迹是否完成
    const bool target_cross = signed_vel_lower <= vf && signed_vel_upper >= vf;  // 目标交叉。
    const bool target_near = v_frame_final_abs < (a * 0.5f * period_s);  // 目标邻近。

    // When evaluating velocity "closeness" as the gate for checking
    // position, we use closing rate when it's larger than target
    // velocity.  This ensures we complete even if the current closing
    // rate is small because of numerical precision.
    const float v_for_threshold = std::max(v_frame_final_abs, std::abs(vf));  // v 用于阈值。

    // For the position portion, we're done if our position is close
    // enough to complete.  We consider within 10 timesteps as "close
    // enough".
    const bool position_near = (dx_abs <= v_for_threshold * 10.0f * period_s);  // 位置邻近。

    // 只有速度和位置条件都满足，才认为轨迹完成。
    if ((target_cross || target_near) && position_near) {
      data->position = std::numeric_limits<float>::quiet_NaN();
      data->position_relative_raw.reset();
      status->control_acceleration = 0.0f;
      status->control_velocity = vf;
      status->trajectory_done = true;
    }
  }

  // 选择轨迹规划模式
  // status：供调用方读取或更新的运行状态。
  // config：本模块使用的配置。
  // period_s：本次更新对应的周期，单位为秒。
  // data：供当前操作读取或更新的数据。
  // velocity：速度。
  static void UpdateTrajectory(
      BldcServoStatus* status,
      const BldcServoConfig* config,
      float period_s,
      BldcServoCommandData* data,
      float velocity) MOTEUS_CCM_ATTRIBUTE {
    // Clamp the desired velocity to our limit if we have one.
    if (!std::isnan(data->velocity_limit)) { // 首先限制目标速度
      if (velocity > data->velocity_limit) { velocity = data->velocity_limit; }
      if (velocity < -data->velocity_limit) { velocity = -data->velocity_limit; }
    }

    if (!data->position_relative_raw) {
      DoVelocityModeLimits(
          status, config, period_s, data, velocity);
    } else {
      DoVelocityAndAccelLimits(
          status, config, period_s, data, velocity);
    }
  }

  // 规划入口UpdateCommand()->ISR_DoCurrent()
  // status：供调用方读取或更新的运行状态。
  // config：本模块使用的配置。
  // position_config：位置配置。
  // position：位置。
  // absolute_relative_delta：绝对相对差值。
  // period_s：本次更新对应的周期，单位为秒。
  // data：供当前操作读取或更新的数据。
  // velocity：速度。
  static float UpdateCommand(
      BldcServoStatus* status,
      const BldcServoConfig* config,
      const BldcServoPositionConfig* position_config,
      const MotorPosition::Status* position,
      int64_t absolute_relative_delta,
      float period_s,
      BldcServoCommandData* data,
      float velocity) MOTEUS_CCM_ATTRIBUTE {

    if (std::isnan(velocity)) { // 处理空速度指令
      velocity = 0.0f;
    }

    // We go to some lengths in our conversions to and from
    // control_position_raw so as to avoid converting a float directly to
    // an int64, which calls out to a system library that is pretty
    // slow.

    if (std::isnan(data->velocity_limit) &&
        std::isnan(data->accel_limit)) { // 判断是否需要轨迹规划
      status->trajectory_done = true;
      status->control_acceleration = 0.0f;
      status->control_velocity = velocity;
    } else if (!!data->position_relative_raw ||
               !std::isnan(velocity)) {
      status->trajectory_done = false;
    }

    // 初始化选位置传感器
    if (!!data->position_relative_raw &&
        std::isnan(data->velocity_limit) &&
        std::isnan(data->accel_limit)) {
      // With no limits, we immediately set the control position and
      // velocity.
      status->control_position_raw = *data->position_relative_raw;
      data->position = std::numeric_limits<float>::quiet_NaN();
      data->position_relative_raw.reset();
      status->control_acceleration = 0.0f;
      status->control_velocity = velocity;
    } else if (!status->control_position_raw) {
      status->control_position_raw = position->position_relative_raw;

      status->control_acceleration = 0.0f;
      if (std::abs(status->velocity_filt) <
          config->velocity_zero_capture_threshold) {  // 速度设计
        status->control_velocity = 0.0f;
      } else {
        status->control_velocity = status->velocity_filt;
      }
    }

    // Capture the velocity before we update the trajectory
    // 保存更新前的速度，然后执行轨迹规划
    const float v0 = status->control_velocity.value_or(0.0f);

    if (!status->trajectory_done) {
      UpdateTrajectory(status, config, period_s, data, velocity);
    }

    // v1 will be the velocity after the trajectory update, before max
    // velocity clamp.
    const float v1 = status->control_velocity.value_or(0.0f);  // 本周期更新后的控制速度。

    // 限制物理最大速度
    if (*status->control_velocity > status->motor_max_velocity) {
      status->control_acceleration = 0.0f;
      status->control_velocity = status->motor_max_velocity;
    } else if (*status->control_velocity < -status->motor_max_velocity) {
      status->control_acceleration = 0.0f;
      status->control_velocity = -status->motor_max_velocity;
    }

    auto velocity_command = *status->control_velocity;  // 速度指令。

    // Perform our position integration.
    // 更新控制位置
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
    // 整数 64 步长。
    const int64_t int64_step =
        (static_cast<int64_t>(
            static_cast<int32_t>((static_cast<float>(1ll << 32) * step))) <<
         16);
    status->control_position_raw =
        MotorPosition::WrappingAdd(*status->control_position_raw, int64_step);

    // 更新运动中的目标位置
    if (data->position_relative_raw && !std::isnan(velocity)) {
      const float tstep = velocity * period_s;  // 按目标速度计算的单周期位置增量。
      // 转为内部定点位置格式的单周期目标位移。
      const int64_t tint64_step =
        (static_cast<int64_t>(
            static_cast<int32_t>((static_cast<float>(1ll << 32) * tstep))) <<
         16);
      data->position_relative_raw =
          MotorPosition::WrappingAdd(
              *data->position_relative_raw, tint64_step);
    }

    // 位置与速度保护：限制内部控制位置和实际编码器位置之间的最大偏差
    // 限制实际速度与控制速度之间的偏差
    // 控制位置进行机械边界限制
    if (std::isfinite(config->max_position_slip) && !data->synthetic_theta) {
      const int64_t current_position = position->position_relative_raw;  // 当前位置。
      // 滑差。
      const int64_t slip =
          MotorPosition::FloatToInt(config->max_position_slip);

      // 记录本次操作的错误状态。
      const int64_t error =
          MotorPosition::WrappingSub(
              current_position, *status->control_position_raw);
      if (error < -slip) {
        *status->control_position_raw =
            MotorPosition::WrappingAdd(current_position, slip);
      }
      if (error > slip) {
        *status->control_position_raw =
            MotorPosition::WrappingSub(current_position, slip);
      }
    }

    if (std::isfinite(config->max_velocity_slip) && !data->synthetic_theta) {
      const float slip = config->max_velocity_slip;  // 滑差。
      const float error = status->velocity - *status->control_velocity;  // 记录本次操作的错误状态。
      if (error < -slip) {
        status->control_acceleration = 0.0f;
        status->control_velocity = status->velocity + slip;
      }
      if (error > slip) {
        status->control_acceleration = 0.0f;
        status->control_velocity = status->velocity - slip;
      }
    }

    bool hit_limit = false;  // 达到限值。
    const auto delta = absolute_relative_delta;  // 差值。

    // saturate：饱和。
    // value：处理中的数值。
    // compare：比较。
    const auto saturate = [&](auto value, auto compare) MOTEUS_CCM_ATTRIBUTE {
      if (std::isnan(value)) { return; }
      // 限值数值。
      const auto limit_value =
          MotorPosition::WrappingSub(MotorPosition::FloatToInt(value), delta);
      if (compare(MotorPosition::WrappingSub(
                      *status->control_position_raw, limit_value),
                  0)) {
        status->control_position_raw = limit_value;
        hit_limit = true;
      }
    };
    if (!data->ignore_position_bounds) {
      saturate(position_config->position_min,
               // l：进入边界比较的左操作数。
               // r：进入边界比较的右操作数。
               [](auto l, auto r) { return l < r; });
      saturate(position_config->position_max,
               // l：进入边界比较的左操作数。
               // r：进入边界比较的右操作数。
               [](auto l, auto r) { return l > r; });
    }

    if (!!data->stop_position_relative_raw) { // 检查当前控制位置和停止位置，进行保护
      const int64_t stop_position_raw = *data->stop_position_relative_raw;  // 停止位置原始。

      // sign：决定输出方向的符号。
      // value：处理中的数值。
      auto sign = [](auto value) MOTEUS_CCM_ATTRIBUTE -> float {
        if (value < 0) { return -1.0f; }
        if (value > 0) { return 1.0f; }
        return 0.0f;
      };
      if (sign(MotorPosition::WrappingSub(
                   *status->control_position_raw,
                   stop_position_raw)) * velocity_command > 0.0f) {
        // We are moving away from the stop position.  Force it to be
        // there and zero out our velocity command.
        status->control_position_raw = stop_position_raw;
        status->control_acceleration = 0.0f;
        status->control_velocity = 0.0f;
        status->trajectory_done = true;
        data->position = std::numeric_limits<float>::quiet_NaN();
        data->position_relative_raw.reset();
        data->velocity = 0.0f;
        hit_limit = true;
      }
    }

    if (hit_limit) {
      // We have hit a limit.  Assume a velocity of 0.
      velocity_command = 0.0f;
      status->control_acceleration = 0.0f;
      status->control_velocity = 0.0f;
    }

    status->control_position =
        !status->control_position_raw ?
        std::numeric_limits<float>::quiet_NaN() :
        MotorPosition::IntToFloat(
            MotorPosition::WrappingAdd(
                *status->control_position_raw, absolute_relative_delta));

    return velocity_command;
  }
};

}
