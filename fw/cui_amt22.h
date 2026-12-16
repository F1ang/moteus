// Copyright 2025 Eli Rutan.  polymetricofficial@gmail.com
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

#include "mbed.h"

#include "hal/spi_api.h"

#include "fw/ccm.h"
#include "fw/moteus_hw.h"
#include "fw/stm32_spi.h"
#include "fw/aux_common.h"

namespace moteus
{

/* -------------------------- AMT22 绝对值编码器的位置数16bit ------------------------- */

class CuiAmt22
{
public:
    using Options = Stm32Spi::Options;

    // 初始化 CuiAmt22 实例
    // options：初始化或执行本操作时采用的选项
    CuiAmt22(const Options &options)
        : spi_([&]() {
            auto options_copy = options; // 选项副本
            options_copy.width = 8;
            options_copy.mode = 0;
            return options_copy;
        }())
        , cs_(std::in_place_t(), options.cs, 1)
    {
    }

    // SPI数据收发
    /// @return true if we finished reading the sensor and updated the value
    // 在中断上下文更新本模块的运行状态
    // status：供调用方读取或更新的运行状态
    bool ISR_Update(aux::Spi::Status *status) MOTEUS_CCM_ATTRIBUTE
    {
        uint16_t value = 0; // 处理中的数值
        switch (state_) {
        case State::kClearCs: { // CS 拉低，开始一次通信
            cs_->clear();
            state_ = State::kStartFirstByte;
            return false;
        }
        case State::kStartFirstByte: { // 发送 0x00，读取第一个字节
            spi_.start_byte(0x00);
            state_ = State::kStartSecondByte;
            return false;
        }
        case State::kStartSecondByte: { // 接收第一个字节，启动第二字节传输
            buffer_[0] = spi_.finish_byte();
            spi_.start_byte(0x00);
            state_ = State::kFinishSecondByte;
            return false;
        }
        case State::kFinishSecondByte: { // 接收第二个字节，CS 拉高
            buffer_[1] = spi_.finish_byte();
            cs_->set();

            if (n_ignored_samples_ < 1) {
                n_ignored_samples_++;
                state_ = State::kClearCs;
                return false;
            }

            value = ((static_cast<uint16_t>(buffer_[0]) << 8) | static_cast<uint16_t>(buffer_[1]));

            // Check parity - from page 2 of the datasheet:
            // https://www.sameskydevices.com/product/resource/amt22.pdf
            const bool received_even_parity = value >> 14 & 1; // 已接收偶奇偶校验
            const bool received_odd_parity = value >> 15 & 1; // 已接收奇奇偶校验

            // 计算所得奇奇偶校验
            const bool calculated_odd_parity = !((value >> 13 & 1) ^ (value >> 11 & 1) ^ (value >> 9 & 1) ^ (value >> 7 & 1) ^ (value >> 5 & 1) ^
                                                 (value >> 3 & 1) ^ (value >> 1 & 1));
            // 计算所得偶奇偶校验
            const bool calculated_even_parity = !((value >> 12 & 1) ^ (value >> 10 & 1) ^ (value >> 8 & 1) ^ (value >> 6 & 1) ^ (value >> 4 & 1) ^
                                                  (value >> 2 & 1) ^ (value >> 0 & 1));

            // 奇偶校验失败，等待下一次采样
            if (received_odd_parity != calculated_odd_parity || received_even_parity != calculated_even_parity) {
                // Parity failed, just wait for the next sample
                status->checksum_errors++;
                state_ = State::kClearCs;
                return false;
            }

            // 14bit数据有效，更新状态
            status->value = value & 0x3fff;
            status->active = true;
            status->nonce++;
            state_ = State::kClearCs;
            return true;
        }
        default: {
            MJ_ASSERT(false);
            return false;
        }
        }
    }

private:
    Stm32Spi spi_; // SPI 接口或其配置
    std::optional<Stm32DigitalOutput> cs_; // 片选

    enum class State {
        kClearCs,
        kStartFirstByte,
        kStartSecondByte,
        kFinishSecondByte,
    };

    State state_ = State::kClearCs; // 跨调用保留的运行状态
    uint8_t buffer_[2] = {}; // 接收或暂存本次传输的数据
    uint16_t n_ignored_samples_ = 0; // n 忽略样本
};

} // namespace moteus
