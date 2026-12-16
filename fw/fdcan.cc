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

#include "fw/fdcan.h"

#include "PeripheralPins.h"

extern const PinMap PinMap_CAN_TD[]; // CAN 发送外设与可用引脚的映射表
extern const PinMap PinMap_CAN_RD[]; // CAN 接收外设与可用引脚的映射表

namespace moteus
{
namespace
{
// 选择能容纳有效载荷的最小 CAN FD 长度编码
// size：本次操作涉及的数据长度
constexpr uint32_t RoundUpDlc(size_t size)
{
    if (size == 0) {
        return FDCAN_DLC_BYTES_0;
    }
    if (size == 1) {
        return FDCAN_DLC_BYTES_1;
    }
    if (size == 2) {
        return FDCAN_DLC_BYTES_2;
    }
    if (size == 3) {
        return FDCAN_DLC_BYTES_3;
    }
    if (size == 4) {
        return FDCAN_DLC_BYTES_4;
    }
    if (size == 5) {
        return FDCAN_DLC_BYTES_5;
    }
    if (size == 6) {
        return FDCAN_DLC_BYTES_6;
    }
    if (size == 7) {
        return FDCAN_DLC_BYTES_7;
    }
    if (size == 8) {
        return FDCAN_DLC_BYTES_8;
    }
    if (size <= 12) {
        return FDCAN_DLC_BYTES_12;
    }
    if (size <= 16) {
        return FDCAN_DLC_BYTES_16;
    }
    if (size <= 20) {
        return FDCAN_DLC_BYTES_20;
    }
    if (size <= 24) {
        return FDCAN_DLC_BYTES_24;
    }
    if (size <= 32) {
        return FDCAN_DLC_BYTES_32;
    }
    if (size <= 48) {
        return FDCAN_DLC_BYTES_48;
    }
    if (size <= 64) {
        return FDCAN_DLC_BYTES_64;
    }
    return 0;
}

// 由目标比特率和时间段上限推算 CAN 位时序
// bitrate：比特率
// max_time_seg1：时间时间段 1 上限
// max_time_seg2：时间时间段 2 上限
FDCan::Rate MakeTime(int bitrate, int max_time_seg1, int max_time_seg2)
{
    FDCan::Rate result; // 保存本次运算的结果

    result.prescaler = 1;

    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq(); // APB1 外设时钟频率
    uint32_t total_divisor = 0; // 总分频因子

    while (true) {
        total_divisor = (pclk1 / result.prescaler) / bitrate;

        // One of the divisor counts comes for free.
        const auto actual_divisor = total_divisor - 1; // 实际分频因子

        // Split up the remainder roughly 3/1
        result.time_seg2 = actual_divisor / 3;
        result.time_seg1 = actual_divisor - result.time_seg2;

        result.sync_jump_width = std::min(16, result.time_seg2);

        if (result.time_seg1 > max_time_seg1 || result.time_seg2 > max_time_seg2) {
            result.prescaler++;
            continue;
        }

        break;
    }

    return result;
}

// 将显式指定的位时序参数合并到默认配置
// base：基准
// overlay：覆盖
FDCan::Rate ApplyRateOverride(FDCan::Rate base, FDCan::Rate overlay)
{
    if (overlay.prescaler >= 0) {
        base.prescaler = overlay.prescaler;
    }
    if (overlay.sync_jump_width >= 0) {
        base.sync_jump_width = overlay.sync_jump_width;
    }
    if (overlay.time_seg1 >= 0) {
        base.time_seg1 = overlay.time_seg1;
    }
    if (overlay.time_seg2 >= 0) {
        base.time_seg2 = overlay.time_seg2;
    }
    return base;
}
} // namespace

// FDCAN 的处理操作
// options：初始化或执行本操作时采用的选项
FDCan::FDCan(const Options &options)
    : options_(options)
{
    Init();
}

// 配置滤波器
// filters：滤波器
void FDCan::ConfigureFilters(const FilterConfig &filters)
{
    options_.filters = filters;
    Init();
}

// 初始化外设寄存器及相关状态
void FDCan::Init()
{
    const auto &options = options_; // 初始化或执行本操作时采用的选项

    __HAL_RCC_FDCAN_CLK_ENABLE();

    {
        // 获取 FDCAN 外设和引脚映射
        const auto can_td = pinmap_peripheral(options.td, PinMap_CAN_TD);
        // CAN 接收引脚对应的外设映射
        const auto can_rd = pinmap_peripheral(options.rd, PinMap_CAN_RD);
        can_ = reinterpret_cast<FDCAN_GlobalTypeDef *>(pinmap_merge(can_td, can_rd));
    }

    pinmap_pinout(options.td, PinMap_CAN_TD);
    pinmap_pinout(options.rd, PinMap_CAN_RD);

    auto &can = hfdcan1_; // CAN 对应的数据

    // 设置 FDCAN 工作模式
    can.Instance = can_;
    can.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    can.Init.FrameFormat = [&]() {
        if (options.fdcan_frame && options.bitrate_switch) {
            return FDCAN_FRAME_FD_BRS;
        } else if (options.fdcan_frame) {
            return FDCAN_FRAME_FD_NO_BRS;
        }
        return FDCAN_FRAME_CLASSIC;
    }();
    can.Init.Mode = [&]() {
        if (options.bus_monitor) {
            return FDCAN_MODE_BUS_MONITORING;
        } else if (options.restricted_mode) {
            return FDCAN_MODE_RESTRICTED_OPERATION;
        }
        return FDCAN_MODE_NORMAL;
    }();
    can.Init.AutoRetransmission = options.automatic_retransmission ? ENABLE : DISABLE;
    can.Init.TransmitPause = ENABLE;
    can.Init.ProtocolException = DISABLE;

    // 计算波特率
    auto nominal = ApplyRateOverride(MakeTime(options.slow_bitrate, 255, 127), options.rate_override);
    // 数据阶段的位时序配置
    auto fast = ApplyRateOverride(MakeTime(options.fast_bitrate, 31, 15), options.fdrate_override);

    config_.clock = HAL_RCC_GetPCLK1Freq();
    config_.nominal = nominal;
    config_.data = fast;

    can.Init.NominalPrescaler = nominal.prescaler;
    can.Init.NominalSyncJumpWidth = nominal.sync_jump_width;
    can.Init.NominalTimeSeg1 = nominal.time_seg1;
    can.Init.NominalTimeSeg2 = nominal.time_seg2;

    can.Init.DataPrescaler = fast.prescaler;
    can.Init.DataSyncJumpWidth = fast.sync_jump_width;
    can.Init.DataTimeSeg1 = fast.time_seg1;
    can.Init.DataTimeSeg2 = fast.time_seg2;

    // 配置过滤器
    can.Init.StdFiltersNbr =
        std::count_if(options.filters.begin, options.filters.end,
                      // filter：滤波
                      [](const auto &filter) { return (filter.action != FilterAction::kDisable && filter.type == FilterType::kStandard); });
    can.Init.ExtFiltersNbr =
        std::count_if(options.filters.begin, options.filters.end,
                      // filter：滤波
                      [](const auto &filter) { return (filter.action != FilterAction::kDisable && filter.type == FilterType::kExtended); });
    can.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&can) != HAL_OK) {
        mbed_die();
    }

    int standard_index = 0; // 标准索引
    int extended_index = 0; // 扩展索引
    std::for_each(options.filters.begin, options.filters.end,
                  // filter：滤波
                  [&](const auto &filter) {
                      if (filter.action == FilterAction::kDisable) {
                          return;
                      }

                      FDCAN_FilterTypeDef sFilterConfig; // s 滤波配置
                      sFilterConfig.IdType = [&]() {
                          switch (filter.type) {
                          case FilterType::kStandard:
                              return FDCAN_STANDARD_ID;
                          case FilterType::kExtended:
                              return FDCAN_EXTENDED_ID;
                          }
                          mbed_die();
                      }();
                      sFilterConfig.FilterIndex = [&]() {
                          switch (filter.type) {
                          case FilterType::kStandard: {
                              return standard_index++;
                          }
                          case FilterType::kExtended: {
                              return extended_index++;
                          }
                          }
                          mbed_die();
                      }();
                      sFilterConfig.FilterType = [&]() {
                          switch (filter.mode) {
                          case FilterMode::kRange:
                              return FDCAN_FILTER_RANGE;
                          case FilterMode::kDual:
                              return FDCAN_FILTER_DUAL;
                          case FilterMode::kMask:
                              return FDCAN_FILTER_MASK;
                          }
                          mbed_die();
                      }();

                      sFilterConfig.FilterConfig = [&]() {
                          switch (filter.action) {
                          case FilterAction::kDisable:
                          case FilterAction::kReject:
                              return FDCAN_FILTER_REJECT;
                          case FilterAction::kAccept:
                              return FDCAN_FILTER_TO_RXFIFO0;
                          }
                          mbed_die();
                      }();
                      // 掩码
                      const uint32_t mask = filter.type == FilterType::kStandard ? 0x7FF : 0x1FFFFFFF;
                      sFilterConfig.FilterID1 = filter.id1 & mask;
                      sFilterConfig.FilterID2 = filter.id2 & mask;

                      if (HAL_FDCAN_ConfigFilter(&can, &sFilterConfig) != HAL_OK) {
                          mbed_die();
                      }
                  });

    // map_filter_action：映射滤波动作
    // value：处理中的数值
    auto map_filter_action = [](auto value) {
        switch (value) {
        case FilterAction::kDisable:
        case FilterAction::kAccept: {
            return FDCAN_ACCEPT_IN_RX_FIFO0;
        }
        case FilterAction::kReject: {
            return FDCAN_REJECT;
        }
        }
        mbed_die();
    };

    // map_remote_action：映射远程帧动作
    // value：处理中的数值
    auto map_remote_action = [](auto value) {
        switch (value) {
        case FilterAction::kDisable:
        case FilterAction::kAccept: {
            return FDCAN_FILTER_REMOTE;
        }
        case FilterAction::kReject: {
            return FDCAN_REJECT_REMOTE;
        }
        }
        mbed_die();
    };

    /* Configure global filter:
       Filter all remote frames with STD and EXT ID
       Reject non matching frames with STD ID and EXT ID */
    if (HAL_FDCAN_ConfigGlobalFilter(&can, map_filter_action(options.filters.global_std_action), map_filter_action(options.filters.global_ext_action),
                                     map_remote_action(options.filters.global_remote_std_action),
                                     map_remote_action(options.filters.global_remote_ext_action)) != HAL_OK) {
        mbed_die();
    }

    if (options.delay_compensation) {
        if (HAL_FDCAN_ConfigTxDelayCompensation(&can, options.tdc_offset, options.tdc_filter) != HAL_OK) {
            mbed_die();
        }
        if (HAL_FDCAN_EnableTxDelayCompensation(&can) != HAL_OK) {
            mbed_die();
        }
    } else {
        if (HAL_FDCAN_DisableTxDelayCompensation(&can) != HAL_OK) {
            mbed_die();
        }
    }

    if (HAL_FDCAN_Start(&can) != HAL_OK) {
        mbed_die();
    }

    if (HAL_FDCAN_ActivateNotification(&can, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        mbed_die();
    }
}

namespace
{
// 按覆盖选项决定最终使用的布尔值
// value：待设置或检查的逻辑值
// o：对此布尔选项采用的覆盖策略
bool ApplyOverride(bool value, FDCan::Override o)
{
    using OV = FDCan::Override;
    switch (o) {
    case OV::kDefault:
        return value;
    case OV::kRequire:
        return true;
    case OV::kDisable:
        return false;
    }
    mbed_die();
}
} // namespace

// 发送准备好的消息
// dest_id：目标标识
// data：本次传输使用的数据缓冲区
// send_options：发送选项
void FDCan::Send(uint32_t dest_id, std::string_view data, const SendOptions &send_options)
{

    // Abort anything we have started that hasn't finished.
    if (last_tx_request_) { // 取消上一次未完成的发送
        HAL_FDCAN_AbortTxRequest(&hfdcan1_, last_tx_request_);
    }

    FDCAN_TxHeaderTypeDef tx_header; // 发送帧头
    tx_header.Identifier = dest_id;
    tx_header.IdType = ApplyOverride(dest_id >= 2048, send_options.extended_id) ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;

    // 数据帧还是远程帧
    tx_header.TxFrameType = ApplyOverride(options_.remote_frame, send_options.remote_frame) ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
    tx_header.DataLength = RoundUpDlc(data.size()); // DLC 数据长度
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;

    // 设置 BRS 和 CAN FD 格式
    tx_header.BitRateSwitch = ApplyOverride(options_.bitrate_switch, send_options.bitrate_switch) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    tx_header.FDFormat = ApplyOverride(options_.fdcan_frame, send_options.fdcan_frame) ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;

    // 发送数据
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1_, &tx_header, const_cast<uint8_t *>(reinterpret_cast<const uint8_t *>(data.data()))) != HAL_OK) {
        mbed_die();
    }
    last_tx_request_ = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1_);
}

// 在主循环中推进待处理的工作
// header：帧头
// data：本次传输使用的数据缓冲区
bool FDCan::Poll(FDCAN_RxHeaderTypeDef *header, mjlib::base::string_span data)
{
    if (HAL_FDCAN_GetRxMessage(&hfdcan1_, FDCAN_RX_FIFO0, header, reinterpret_cast<uint8_t *>(data.data())) != HAL_OK) {
        return false;
    }

    return true;
}

// CAN 总线故障恢复相关的函数
void FDCan::RecoverBusOff()
{
    hfdcan1_.Instance->CCCR &= ~FDCAN_CCCR_INIT;
}

// 读取 FDCAN 当前协议状态
FDCAN_ProtocolStatusTypeDef FDCan::status()
{
    HAL_FDCAN_GetProtocolStatus(&hfdcan1_, &status_result_);
    return status_result_;
}

// 本模块使用的配置
FDCan::Config FDCan::config() const
{
    return config_;
}

// 将 FDCAN 硬件的 DLC 编码转换成实际的数据字节数
// dlc_code：数据长度码代码
int FDCan::ParseDlc(uint32_t dlc_code)
{
    if (dlc_code == FDCAN_DLC_BYTES_0) {
        return 0;
    }
    if (dlc_code == FDCAN_DLC_BYTES_1) {
        return 1;
    }
    if (dlc_code == FDCAN_DLC_BYTES_2) {
        return 2;
    }
    if (dlc_code == FDCAN_DLC_BYTES_3) {
        return 3;
    }
    if (dlc_code == FDCAN_DLC_BYTES_4) {
        return 4;
    }
    if (dlc_code == FDCAN_DLC_BYTES_5) {
        return 5;
    }
    if (dlc_code == FDCAN_DLC_BYTES_6) {
        return 6;
    }
    if (dlc_code == FDCAN_DLC_BYTES_7) {
        return 7;
    }
    if (dlc_code == FDCAN_DLC_BYTES_8) {
        return 8;
    }
    if (dlc_code == FDCAN_DLC_BYTES_12) {
        return 12;
    }
    if (dlc_code == FDCAN_DLC_BYTES_16) {
        return 16;
    }
    if (dlc_code == FDCAN_DLC_BYTES_20) {
        return 20;
    }
    if (dlc_code == FDCAN_DLC_BYTES_24) {
        return 24;
    }
    if (dlc_code == FDCAN_DLC_BYTES_32) {
        return 32;
    }
    if (dlc_code == FDCAN_DLC_BYTES_48) {
        return 48;
    }
    if (dlc_code == FDCAN_DLC_BYTES_64) {
        return 64;
    }
    mbed_die();
    return 0;
}

} // namespace moteus
