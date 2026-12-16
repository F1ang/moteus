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

namespace moteus
{

/* -------------------- UART（RS422 物理接口）DMA读取 CUI AMT21 编码器 -------------------- */

class CuiAmt21
{
public:
    // 初始化 CuiAmt21 实例
    // config：本模块使用的配置
    // uart：UART 接口或其配置
    // timer：提供时基的定时器
    CuiAmt21(const aux::UartEncoder::Config &config, Stm32G4DmaUart *uart, MillisecondTimer *timer)
        : config_(config)
        , uart_(uart)
        , timer_(timer)
    {
    }

    // ISR_Update() 被周期性调用

    // 编码器的周期性更新
    // 读取 TIM5 时间，计算 delta_us
    // 发送编码器地址:uart_->write_char(address)
    // 启动 DMA 接收:StartRead()，接收数据写入 buffer_
    // 等待编码器响应:后续 ISR_Update() 检查接收进度
    // 检查地址回显:buffer_[0] 是否等于编码器地址
    // 解析16位数据:拼接两个位置数据字节
    // 检查奇偶校验:验证 Bit14、Bit15
    // 更新编码器状态:更新 value、nonce、active
    // status：供调用方读取或更新的运行状态
    void ISR_Update(aux::UartEncoder::Status *status) MOTEUS_CCM_ATTRIBUTE
    {
        const uint32_t now_us = timer_->read_us(); // 当前计时器的微秒时间戳
        const uint32_t delta_us = (now_us - last_query_start_us_); // 距上次操作经过的微秒数

        if (query_outstanding_) {
            if (delta_us > static_cast<uint32_t>(2 * config_.poll_rate_us)) {
                // We timed out.
                uart_->finish_dma_read();
                query_outstanding_ = false;
            } else {
                // Check for a response.
                ProcessQuery(status);
            }
        }

        // We didn't manage to finish.  Try again next time.
        if (query_outstanding_) {
            return;
        }

        if (delta_us < static_cast<uint32_t>(config_.poll_rate_us)) {
            // We are not ready to issue another request yet.
            return;
        }

        last_query_start_us_ = now_us;
        query_outstanding_ = true;
        uart_->write_char(config_.cui_amt21_address);
        StartRead();
    }

private:
    // 数据接收与解析
    // status：供调用方读取或更新的运行状态
    void ProcessQuery(aux::UartEncoder::Status *status) MOTEUS_CCM_ATTRIBUTE
    {
        if (uart_->read_bytes_remaining() > kResyncBytes) {
            return;
        }

        if (uart_->read_bytes_remaining() == 0) {
            // We consumed our resync bytes without finding a header.  Just
            // try again.
            uart_->finish_dma_read();
            query_outstanding_ = false;
            return;
        }

        // Our RS422 lines have to be tied together, which means we should
        // receive our read command echoed back as the first byte.

        if (buffer_[0] != config_.cui_amt21_address) {
            // Not what we were expecting.  Just fill up our buffer until
            // the timeout.
            return;
        }

        uart_->finish_dma_read();
        query_outstanding_ = false;

        // Check the parity bits.
        // 偶校验位
        const uint16_t value = buffer_[1] | (buffer_[2] << 8);

        // even_parity：偶奇偶校验
        // value：待设置或检查的逻辑值
        const auto even_parity = [](uint16_t value) -> bool {
            return (1 ^ (value & 0x01) ^ ((value >> 2) & 0x01) ^ ((value >> 4) & 0x01) ^ ((value >> 6) & 0x01) ^ ((value >> 8) & 0x01) ^
                    ((value >> 10) & 0x01) ^ ((value >> 12) & 0x01))
                       ? true
                       : false;
        };

        // odd_parity：奇奇偶校验
        // value：待设置或检查的逻辑值
        const auto odd_parity = [&](uint16_t value) -> bool { return even_parity(value >> 1); };

        const bool measured_even_parity = even_parity(value); // 实测偶奇偶校验
        const bool measured_odd_parity = odd_parity(value); // 实测奇奇偶校验

        const bool received_odd_parity = !!(value & 0x8000); // 已接收奇奇偶校验
        const bool received_even_parity = !!(value & 0x4000); // 已接收偶奇偶校验

        if (received_odd_parity != measured_odd_parity || received_even_parity != measured_even_parity) {
            status->checksum_errors++;
            return;
        }

        status->value = value & 0x3fff;
        status->nonce++;
        status->active = true; // 获取到有效数据
    }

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

    static constexpr int kResyncBytes = 3; // 为重新对齐串行帧预留的字节数

    uint8_t buffer_[3 + kResyncBytes] = {}; // 接收或暂存本次传输的数据
};

} // namespace moteus
