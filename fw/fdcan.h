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

#include <string_view>

#include "mbed.h"

#include "mjlib/base/string_span.h"

namespace moteus
{

class FDCan
{
public:
    enum class FilterAction { // 过滤器
        kDisable,
        kAccept,
        kReject,
    };

    enum class FilterMode { // 过滤器模式
        kRange,
        kDual,
        kMask,
    };

    enum class FilterType {
        kStandard,
        kExtended,
    };

    struct Filter { // 单个 CAN 过滤器的配置
        uint32_t id1 = 0; // 标识 1
        uint32_t id2 = 0; // 标识 2

        FilterMode mode = FilterMode::kRange; // 模式
        FilterAction action = FilterAction::kDisable; // 动作
        FilterType type = FilterType::kStandard; // 类型
    };

    struct Rate { // Rate 波特率配置
        int prescaler = -1; // 时钟预分频设置
        int sync_jump_width = -1; // 同步跳变宽度
        int time_seg1 = -1; // 时间时间段 1
        int time_seg2 = -1; // 时间时间段 2
    };

    struct FilterConfig {
        FilterAction global_std_action = FilterAction::kAccept; // 全局标准动作
        FilterAction global_ext_action = FilterAction::kAccept; // 全局扩展动作
        FilterAction global_remote_std_action = FilterAction::kAccept; // 全局远程帧标准动作
        FilterAction global_remote_ext_action = FilterAction::kAccept; // 全局远程帧扩展动作

        const Filter *begin = nullptr; // 起点
        const Filter *end = nullptr; // 末尾
    };

    struct Options { // Options 配置结构体
        PinName td = NC; // CAN 发送引脚
        PinName rd = NC; // CAN 接收引脚
        int slow_bitrate = 1000000; // CAN 仲裁阶段的标称比特率
        int fast_bitrate = 5000000; // CAN FD 数据阶段使用的比特率

        FilterConfig filters; // 滤波器

        bool automatic_retransmission = false; // 自动重传
        bool remote_frame = false; // 指示或请求使用远程帧
        bool fdcan_frame = false; // FDCAN 帧
        bool bitrate_switch = false; // 比特率切换
        bool restricted_mode = false; // 受限模式
        bool bus_monitor = false; // 是否启用总线监听模式

        bool delay_compensation = false; // 延时补偿
        uint32_t tdc_offset = 0; // tdc 偏移量
        uint32_t tdc_filter = 0; // tdc 滤波

        // If any members of this are non-negative, force them to be used
        // instead of the auto-calculated values.
        Rate rate_override; // 速率覆盖值
        Rate fdrate_override; // fdrate 覆盖值

        // 初始化 Options 实例
        Options() {}
    };

    // 初始化 FDCan 实例
    // options：初始化或执行本操作时采用的选项
    FDCan(const Options &options = Options());

    enum class Override {
        kDefault,
        kRequire,
        kDisable,
    };

    struct SendOptions {
        Override bitrate_switch = Override::kDefault; // 比特率切换
        Override fdcan_frame = Override::kDefault; // FDCAN 帧
        Override remote_frame = Override::kDefault; // 指示或请求使用远程帧
        Override extended_id = Override::kDefault; // 选择扩展帧标识符的选项

        // 初始化 SendOptions 实例
        SendOptions() {}
    };

    // 配置滤波器
    void ConfigureFilters(const FilterConfig &);

    // 发送
    // dest_id：目标标识
    // data：本次传输使用的数据缓冲区
    void Send(uint32_t dest_id, std::string_view data, const SendOptions & = SendOptions());

    /// @return true if a packet was available.
    // 在主循环中推进待处理的工作
    // header：帧头
    bool Poll(FDCAN_RxHeaderTypeDef *header, mjlib::base::string_span);

    // 尝试使 CAN 控制器从总线关闭状态恢复通信
    void RecoverBusOff();

    // 供调用方读取或更新的运行状态
    FDCAN_ProtocolStatusTypeDef status();

    struct Config {
        int clock = 0; // 时钟
        Rate nominal; // 仲裁阶段的位时序配置
        Rate data; // 供当前操作读取或更新的数据
    };

    // 本模块使用的配置
    Config config() const;

    // 将 CAN 数据长度编码换算为字节数
    // dlc_code：数据长度码代码
    static int ParseDlc(uint32_t dlc_code);

private:
    // 初始化外设寄存器及相关状态
    void Init();

    Options options_; // 保留供后续操作使用的选项
    Config config_; // 本实例保留的运行配置

    FDCAN_GlobalTypeDef *can_ = nullptr; // 连接 CAN 总线的外设接口
    FDCAN_HandleTypeDef hfdcan1_; // HAL 使用的 FDCAN 外设句柄
    FDCAN_ProtocolStatusTypeDef status_result_ = {}; // 状态结果
    uint32_t last_tx_request_ = 0; // 最近一次的发送请求
};

} // namespace moteus
