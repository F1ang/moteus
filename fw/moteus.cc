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

#include <inttypes.h>

#include <functional>

#include "mbed.h"

#include "mjlib/base/assert.h"
#include "mjlib/micro/async_exclusive.h"
#include "mjlib/micro/async_stream.h"
#include "mjlib/micro/command_manager.h"
#include "mjlib/micro/persistent_config.h"
#include "mjlib/micro/telemetry_manager.h"
#include "mjlib/multiplex/micro_server.h"
#include "mjlib/multiplex/micro_stream_datagram.h"

#include "fw/board_debug.h"
#include "fw/clock_manager.h"
#include "fw/firmware_info.h"
#include "fw/git_info.h"
#include "fw/millisecond_timer.h"
#include "fw/moteus_controller.h"
#include "fw/moteus_hw.h"
#include "fw/system_info.h"
#include "fw/uuid.h"

#if defined(TARGET_STM32G4)
#include "fw/fdcan.h"
#include "fw/fdcan_micro_server.h"
#include "fw/multi_transport_datagram_server.h"
#include "fw/stm32g4_flash.h"
#else
#error "Unknown target"
#endif

extern "C" {
uint32_t kMoteusFirmwareVersion = MOTEUS_FIRMWARE_VERSION; // Moteus 固件版本
}

auto *const MyDWT = DWT; // 访问内核周期计数器的寄存器接口
auto *const MyFLASH = FLASH; // My 闪存

using namespace moteus;
namespace micro = mjlib::micro;
namespace multiplex = mjlib::multiplex;

#if defined(TARGET_STM32G4)
using Stm32Flash = Stm32G4Flash;
#else
#error "Unknown target"
#endif

extern "C" {
// 系统时钟初始化 170M
void SetupClock()
{
#if defined(TARGET_STM32G4)
    {
        __HAL_RCC_SYSCFG_CLK_ENABLE();
        __HAL_RCC_PWR_CLK_ENABLE();

        RCC_ClkInitTypeDef RCC_ClkInitStruct; // RCC 时钟初始化结构

        RCC_ClkInitStruct.ClockType = (RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2);
        RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
        RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1; // 170 MHz
        RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2; //  85 MHz
        RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2; //  85 MHz

        if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_6) != HAL_OK) {
            mbed_die();
        }

        RCC_PeriphCLKInitTypeDef PeriphClkInit = {}; // 外设时钟初始化

        PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_USART1 | RCC_PERIPHCLK_USART2 | RCC_PERIPHCLK_USART3 |
                                             RCC_PERIPHCLK_ADC12 | RCC_PERIPHCLK_ADC345 | RCC_PERIPHCLK_I2C1 | RCC_PERIPHCLK_I2C2;
        PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
        // Each USART instance uses its natural APB clock (PCLK2 for
        // USART1, PCLK1 for USART2/USART3); mbed's serial_baud queries
        // the matching PCLK frequency for baud-rate computation.
        PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
        PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
        PeriphClkInit.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
        PeriphClkInit.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
        PeriphClkInit.Adc345ClockSelection = RCC_ADC345CLKSOURCE_SYSCLK;
        // Both I2C peripherals run from SYSCLK so Stm32I2c can use a
        // single HAL_RCC_GetSysClockFreq() reading for the timing
        // calculator regardless of which instance any given aux port
        // happens to route to.
        PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_SYSCLK;
        PeriphClkInit.I2c2ClockSelection = RCC_I2C2CLKSOURCE_SYSCLK;
        if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
            mbed_die();
        }

        __HAL_RCC_TIM1_CLK_ENABLE();
        __HAL_RCC_TIM2_CLK_ENABLE();
        __HAL_RCC_TIM3_CLK_ENABLE();
        __HAL_RCC_TIM4_CLK_ENABLE();

        // Enable all GPIO port clocks centrally.  Code that manipulates
        // GPIO registers directly then does not need to enable them
        // individually.
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();
        // Our current parts have no pins on D or E
        // __HAL_RCC_GPIOD_CLK_ENABLE();
        // __HAL_RCC_GPIOE_CLK_ENABLE();
        __HAL_RCC_GPIOF_CLK_ENABLE();
    }
#endif
}
}

#if defined(TARGET_STM32G4)
extern "C" {
extern char _sccmram; // 链接脚本定义的 CCM RAM 段起始地址
extern char _siccmram; // CCM RAM 初始化数据在镜像中的起始地址
extern char _eccmram; // 链接脚本定义的 CCM RAM 段结束地址
extern char _sccmram; // 链接脚本定义的 CCM RAM 段起始地址
}
#endif

namespace moteus
{
volatile uint8_t g_measured_hw_family; // g 实测硬件硬件系列
volatile uint8_t g_measured_hw_rev; // g 实测硬件硬件修订号
volatile uint8_t g_measured_hw_pins; // g 实测硬件引脚
MoteusHwPins g_hw_pins; // g 硬件引脚
} // namespace moteus

namespace
{
struct CanConfig {
    uint32_t prefix = 0; // 前缀

    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(prefix));
    }

    // 逐项比较影响 CAN 配置的字段
    // rhs：右操作数
    bool operator==(const CanConfig &rhs) const
    {
        return prefix == rhs.prefix;
    }
};
} // namespace

// 进入程序主流程
int main(void)
{
#if defined(TARGET_STM32G4)
    // 初始化 CCMRAM，将 Flash 中的初始数据复制到 RAM
    std::memcpy(&_sccmram, &_siccmram, &_eccmram - &_sccmram);
#endif

    // 开启 Flash 指令预取、指令缓存和数据缓存，提高访问效率
    FLASH->ACR |= FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

#if 0
  // 调试用途：将 SRAM1 映射到地址 0，方便排查空指针访问
  SYSCFG->MEMRMP = (SYSCFG->MEMRMP & ~SYSCFG_MEMRMP_MEM_MODE_Msk) | 0x03;  // SRAM1
#endif

    // 初始化系统时钟
    SetupClock();

    // 创建时间管理对象，通过主循环轮询实现 1ms 任务调度，
    // 避免额外 Ticker 中断影响电流采样时序
    MillisecondTimer timer;

    // 自动检测硬件型号
    const auto family_and_version = DetectMoteusFamily(&timer);
    g_measured_hw_family = family_and_version.family;
    g_measured_hw_rev = family_and_version.hw_version;
    g_measured_hw_pins = family_and_version.hw_pins;

    // 根据硬件型号确定实际使用的 GPIO 引脚
    g_hw_pins = FindHardwarePins(family_and_version);

    // 先获取硬件引脚，再检查兼容性，以保证错误处理时能够正常操作 LED
    if (family_and_version.hw_version < 0) {
        // 当前固件不兼容该硬件
        mbed_die();
    }

    // 检查 FET 热模型参数是否有效，用于后续 MOSFET 结温估算和温度降额
    MJ_ASSERT(g_hw_pins.fet_thermal.valid());

    // 开启 DWT CPU 周期计数器，用于测量代码执行时间
    {
        ITM->LAR = 0xC5ACCE55;
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }

    // 初始化电源指示灯，初始输出低电平
    DigitalOut power_led(g_hw_pins.power_led, 0);

    // 创建 24000 字节固定内存池，供通信等模块使用
    micro::SizedPool<24000> pool;

    // 初始化 CAN-FD 控制器及通信参数
    FDCan fdcan([]() {
        FDCan::Options options; // 初始化或执行本操作时采用的选项

        // 配置 CAN 发送和接收引脚
        options.td = g_hw_pins.can_td;
        options.rd = g_hw_pins.can_rd;

        // CAN-FD 仲裁速率 1Mbps，数据速率 5Mbps
        options.slow_bitrate = 1000000;
        options.fast_bitrate = 5000000;

        // 开启 CAN-FD 帧格式、波特率切换和自动重传
        options.fdcan_frame = true;
        options.bitrate_switch = true;
        options.automatic_retransmission = true;

        // 根据硬件系列决定是否开启发送延迟补偿
        options.delay_compensation = g_measured_hw_family != 0;

        // 配置 TDC 发送延迟补偿参数
        options.tdc_offset = 13; // 13 / 85MHz ~= 152ns
        options.tdc_filter = 2; // 2 / 85MHz ~= 23ns

        return options;
    }());

    // 将底层 CAN-FD 驱动封装为 MicroServer 通信接口
    FDCanMicroServer fdcan_micro_server(&fdcan); // Multiplex 数据与 CAN 报文之间的适配

    // 创建多传输通道数据报服务器，实现传输层抽象
    MultiTransportDatagramServer multi_transport(&fdcan_micro_server);

    // 创建 Multiplex 多路复用协议服务器，最多支持 3 条隧道
    multiplex::MicroServer multiplex_protocol(&pool, &multi_transport, []() {
        multiplex::MicroServer::Options options; // 初始化或执行本操作时采用的选项
        options.max_tunnel_streams = 3;
        return options;
    }());

    // 创建编号为 1 的通信隧道，返回异步数据流接口
    micro::AsyncStream *serial = multiplex_protocol.MakeTunnel(1);

    // 创建独占异步写入接口，避免多个模块同时写入
    micro::AsyncExclusive<micro::AsyncWriteStream> write_stream(serial);

    // 创建命令管理器，负责通信命令的接收和处理
    micro::CommandManager command_manager(&pool, serial, &write_stream);

    // 创建 2048 字节遥测输出缓冲区
    char micro_output_buffer[2048] = {};

    // 创建遥测管理器，负责电机和系统运行数据的输出
    micro::TelemetryManager telemetry_manager(&pool, &command_manager, &write_stream, micro_output_buffer);

    // 创建 STM32 内部 Flash 操作接口
    Stm32Flash flash_interface;

    // 参数加载和 Flash 存储
    micro::PersistentConfig persistent_config(pool, command_manager, flash_interface, micro_output_buffer);

    // 创建系统信息对象
    SystemInfo system_info(pool, telemetry_manager);

    // 初始化固件版本和产品型号信息
    FirmwareInfo firmware_info(pool, telemetry_manager, kMoteusFirmwareVersion, MOTEUS_MODEL_NUMBER);

    // 初始化设备唯一标识 UUID
    Uuid uuid(persistent_config);

    // 初始化系统时钟管理模块
    ClockManager clock(&timer, persistent_config, command_manager);

    // 电机控制对象->MotorPosition、BldcServo
    MoteusController moteus_controller(&pool, &persistent_config, &command_manager, &telemetry_manager, &multiplex_protocol, &multi_transport, &clock,
                                       &system_info, &timer, &firmware_info, &uuid);

    // 创建开发板调试模块，关联底层 BLDC Servo
    BoardDebug board_debug(&pool, &command_manager, &telemetry_manager, &multiplex_protocol, moteus_controller.bldc_servo());

    // 注册 Git 版本信息到遥测系统
    GitInfo git_info;
    telemetry_manager.Register("git", &git_info);

    // 当前 CAN 配置和上一次应用的 CAN 配置
    // can_config：CAN 配置
    // old_can_config：上一次应用到 CAN 控制器的配置
    CanConfig can_config, old_can_config;

    // 初始化旧设备 ID，确保首次执行过滤器更新
    uint8_t old_multiplex_id = 255;

    // CAN 过滤器更新回调：检查设备 ID、配置变化并更新硬件过滤器
    const auto maybe_update_filters = [&can_config, &fdcan, &multi_transport, &old_can_config, &old_multiplex_id, &multiplex_protocol]() {
        // 限制设备 ID 在 1~126 范围内
        if (multiplex_protocol.config()->id < 1 || multiplex_protocol.config()->id > 126) {
            multiplex_protocol.config()->id = 1;
        }

        // 配置没有变化时直接返回，避免重新初始化 CAN-FD 导致丢包
        if (can_config == old_can_config && multiplex_protocol.config()->id == old_multiplex_id) {
            return;
        }
        old_can_config = can_config;
        old_multiplex_id = multiplex_protocol.config()->id;

        // 创建 4 个 CAN 接收过滤器
        // 分别匹配标准帧、扩展帧中的当前设备 ID 和特殊 ID 0x7f
        FDCan::Filter filters[4] = {};
        filters[0].id1 = (can_config.prefix << 16) | old_multiplex_id;
        filters[0].id2 = 0x1fff00ffu;
        filters[0].mode = FDCan::FilterMode::kMask;
        filters[0].action = FDCan::FilterAction::kAccept;
        filters[0].type = FDCan::FilterType::kExtended;

        filters[1].id1 = (can_config.prefix << 16) | 0x7f;
        filters[1].id2 = 0x1fff00ffu;
        filters[1].mode = FDCan::FilterMode::kMask;
        filters[1].action = FDCan::FilterAction::kAccept;
        filters[1].type = FDCan::FilterType::kExtended;

        filters[2].id1 = (can_config.prefix << 16) | old_multiplex_id;
        filters[2].id2 = 0x1fff00ffu;
        filters[2].mode = FDCan::FilterMode::kMask;
        filters[2].action = FDCan::FilterAction::kAccept;
        filters[2].type = FDCan::FilterType::kStandard;

        filters[3].id1 = (can_config.prefix << 16) | 0x7f;
        filters[3].id2 = 0x1fff00ffu;
        filters[3].mode = FDCan::FilterMode::kMask;
        filters[3].action = FDCan::FilterAction::kAccept;
        filters[3].type = FDCan::FilterType::kStandard;

        // 设置过滤器数组范围及默认拒绝策略
        FDCan::FilterConfig filter_config;
        filter_config.begin = std::begin(filters);
        filter_config.end = std::end(filters);
        filter_config.global_std_action = FDCan::FilterAction::kReject;
        filter_config.global_ext_action = FDCan::FilterAction::kReject;

        // 将过滤器配置应用到 CAN-FD 控制器
        fdcan.ConfigureFilters(filter_config);

        // 设置多传输通道使用的 CAN 前缀
        multi_transport.SetPrefix(can_config.prefix);
    };

    // 注册设备 ID 和 CAN 配置，配置变化时更新过滤器
    persistent_config.Register("id", multiplex_protocol.config(), maybe_update_filters);

    persistent_config.Register("can", &can_config, maybe_update_filters);

    // 从 MCU 内部 Flash 加载历史配置
    persistent_config.Load();

    // 启动电机控制器、异步命令管理和多路复用通信协议
    // MoteusController::Start()
    //     ↓
    // Impl::Start()
    //     ↓
    // BldcServo::Start()
    moteus_controller.Start();
    command_manager.AsyncStart();
    multiplex_protocol.Start(moteus_controller.multiplex_server());

    // 记录主循环初始时间，用于后续 1ms 任务调度
    auto old_time = timer.read_us();

    // 主循环：持续轮询通信和电机应用层，并执行毫秒级后台任务
    for (;;) {
        // CAN FD 收到数据
        //       ↓
        // FDCan
        //       ↓
        // MultiTransportDatagramServer
        //       ↓
        // Multiplex::MicroServer
        //       ↓
        // MoteusController::Write()
        //       ↓
        // command_
        //       ↓
        // MoteusController::Poll()
        //       ↓
        // BldcServo::Command()
        //       ↓
        // FOC 控制系统

#if defined(TARGET_STM32G4)
        // G4 平台额外执行多传输通道轮询
        multi_transport.Poll();
#endif
        // 电机控制器后台轮询
        moteus_controller.Poll();

        // Multiplex 通信协议轮询
        multiplex_protocol.Poll();

        // 获取当前微秒时间，计算距离上次调度基准的时间差
        const auto new_time = timer.read_us();

        const auto delta_us = MillisecondTimer::subtract_us(new_time, old_time); // 距上次操作经过的微秒数

        // 主循环延迟达到 4ms 时，触发时序违规故障
        if (moteus_controller.bldc_servo()->config().timing_fault && delta_us >= 4000) {
            // 检测到错过多个轮询周期，报告电机控制时序故障
            moteus_controller.bldc_servo()->Fault(moteus::errc::kTimingViolation);
        }

        // 每经过至少 1ms，执行一次后台任务
        if (delta_us >= 1000) {
            // 遥测数据更新
            telemetry_manager.PollMillisecond();

            // 系统信息更新
            system_info.PollMillisecond();

            // 电机控制器毫秒级任务
            moteus_controller.PollMillisecond();

            // 开发板调试任务
            board_debug.PollMillisecond();

            // 更新 CAN 控制器复位次数统计
            system_info.SetCanResetCount(multi_transport.can_reset_count());

            // 更新系统启动后的毫秒计数
            timer.AdvanceMsSinceBoot();

            // 调度基准向前推进 1000us，尽量避免累计时间漂移
            old_time += 1000;
        }

        // 统计主循环运行次数，辅助评估系统空闲情况
        SystemInfo::idle_count++;
    }

    // 无限循环正常情况下不会退出
    return 0;
}

extern "C" {
// 进入不可恢复错误的终止流程
void abort()
{
    mbed_die();
}
}
