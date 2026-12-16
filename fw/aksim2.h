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

#include "fw/absolute_encoder_validator.h"
#include "fw/aux_common.h"
#include "fw/millisecond_timer.h"
#include "fw/stm32g4_dma_uart.h"

namespace moteus
{

class Aksim2
{
public:
    // config：本模块使用的配置
    // uart：UART 接口或其配置
    // timer：提供时基的定时器
    Aksim2(const aux::UartEncoder::Config &config, /* 编码器配置 */
           Stm32G4DmaUart *uart, MillisecondTimer *timer)
        : config_(config)
        , uart_(uart)
        , timer_(timer)
    {
    }

    // status：供调用方读取或更新的运行状态
    void ISR_Update(aux::UartEncoder::Status *status) MOTEUS_CCM_ATTRIBUTE
    { /* 1、数据查询 */
        // Now check to see if we can issue a new one.
        const uint32_t now_us = timer_->read_us(); // 当前计时器的微秒时间戳
        const uint32_t delta_us = (now_us - last_query_start_us_); // 距上次操作经过的微秒数

        // Do we have an outstanding query?
        if (query_outstanding_) {
            if (delta_us > static_cast<uint32_t>(2 * config_.poll_rate_us)) {
                // We timed out.
                uart_->finish_dma_read();
                query_outstanding_ = false;
            } else {
                // See if we can finish it.
                ProcessQuery(status);
            }
        }

        // We did not complete the query, so just return.
        if (query_outstanding_) {
            return;
        }

        if (delta_us < static_cast<uint32_t>(config_.poll_rate_us)) {
            // Nope, we're not ready to issue another.
            return;
        }

        last_query_start_us_ = now_us;
        query_outstanding_ = true;
        uart_->write_char('d'); /* 2、发送查询命令 */
        StartRead(); /* 3、启动 DMA 接收 */
    }

    // status：供调用方读取或更新的运行状态
    void ProcessQuery(aux::UartEncoder::Status *status) MOTEUS_CCM_ATTRIBUTE
    { /* 4、检查 DMA 接收状态 */
        if (uart_->read_bytes_remaining() > kResyncBytes) {
            return;
        }

        if (uart_->read_bytes_remaining() == 0) {
            // We used up our resync bytes without success.  Just try again.
            uart_->finish_dma_read();
            query_outstanding_ = false;
            return;
        }

        if (buffer_[0] != 'd') {
            // Not what we are expecting.  Just fill up our buffer until
            // the timeout.
            return;
        }

        uart_->finish_dma_read();
        query_outstanding_ = false;

        /* 5、解析数据 22bit位置 1bit错误 1bit警告 */
        // 处理中的数值
        const uint32_t value = ((buffer_[1] << 16) | (buffer_[2] << 8) | (buffer_[3] << 0)) >> 2;
        status->value = value;
        status->aksim2_err = buffer_[3] & 0x02;
        status->aksim2_warn = buffer_[3] & 0x01;
        status->aksim2_status = (buffer_[4] << 8) | (buffer_[5] << 0);

        status->nonce++;

        // The reported error is active low; a set bit means no error.
        const bool reading_valid = status->aksim2_err; // 本帧是否通过编码器的错误检查

        // Accept the first valid non-zero reading; gate zeros with a
        // timeout so the encoder's pre-acquisition default is not latched
        // as the boot output position.
        status->active = validator_.Update(/* 6、有效性验证 */
                                           status->active, reading_valid, value, timer_->ms_since_boot());
    }

private:
    // 启动读取
    void StartRead() MOTEUS_CCM_ATTRIBUTE
    {
        uart_->start_dma_read(mjlib::base::string_span(reinterpret_cast<char *>(&buffer_[0]), sizeof(buffer_)));
    }

    const aux::UartEncoder::Config config_; // 本实例保留的运行配置
    Stm32G4DmaUart *const uart_; // 用于收发串行数据的 UART 接口
    MillisecondTimer *const timer_; // 提供计时服务的定时器

    bool query_outstanding_ = false; // 已发出查询，仍在等待应答

    uint32_t last_query_start_us_ = 0; // 最近一次向编码器发出查询的时间戳，单位为微秒

    AbsoluteEncoderValidator validator_; // 用于判断绝对位置读数何时可用

    static constexpr int kResyncBytes = 3; // 为重新对齐串行帧预留的字节数
    static constexpr int kMaxCount = 50; // 为计数预留的上限，当前实现未引用该常量

    // The "detailed" reply has a header byte, 3 bytes of position, and
    // 2 bytes of status.
    //
    // We have 3 extra bytes so that we could eventually re-synchronize.
    uint8_t buffer_[6 + kResyncBytes] = {}; // 容纳详细应答和重新同步所需额外字节的接收缓冲区
};

} // namespace moteus
