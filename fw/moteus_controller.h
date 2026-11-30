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

#include "mjlib/micro/async_stream.h"
#include "mjlib/micro/pool_ptr.h"
#include "mjlib/multiplex/micro_server.h"

#include "fw/bldc_servo.h"
#include "fw/clock_manager.h"
#include "fw/firmware_info.h"
#include "fw/millisecond_timer.h"
#include "fw/system_info.h"
#include "fw/uuid.h"

namespace moteus {

class MultiTransportDatagramServer; // 前向声明

/// Glues together the various pieces of hardware that make a moteus
/// controller board.
class MoteusController {
 public:
  // 初始化 MoteusController 实例。
  // config：本模块使用的配置。
  // command_manager：注册并分派诊断命令。
  // telemetry_manager：注册可供上位机读取的遥测数据。
  // multiplex_protocol：多路复用协议。
  MoteusController(mjlib::micro::Pool*,
                   mjlib::micro::PersistentConfig* config,
                   mjlib::micro::CommandManager* command_manager,
                   mjlib::micro::TelemetryManager* telemetry_manager,
                   mjlib::multiplex::MicroServer* multiplex_protocol,
                   MultiTransportDatagramServer*,
                   ClockManager*,
                   SystemInfo*,
                   MillisecondTimer*,
                   FirmwareInfo*,
                   Uuid*); // 对外提供接口
  // 结束 MoteusController 实例的生命周期。
  ~MoteusController();

  // 启动 MoteusController 的运行。
  void Start();
  // 在主循环中推进待处理的工作。
  void Poll();
  // 执行每毫秒调度一次的维护工作。
  void PollMillisecond();

  // 无刷电机伺服。
  BldcServo* bldc_servo();

  // 多路复用服务。
  mjlib::multiplex::MicroServer::Server* multiplex_server();

 private:
  class Impl;
  mjlib::micro::PoolPtr<Impl> impl_; // 具体对内实现
};
}
