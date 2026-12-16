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

#include <atomic>

#include "mbed.h"

#include "fw/ccm.h"

namespace moteus
{

class AuxADC
{
public:
    struct PinConfig {
        int adc_num = -1; // ADC 数量
        int channel = -1; // 通道
    };

    static constexpr int kMaxAdcs = 3; // 最大 ADC 通道
    static constexpr int kMaxPins = 5; // 可保存采样结果的引脚槽位数

    struct AuxInfo {
        std::array<PinConfig, kMaxPins> config = {}; // 本模块使用的配置
        std::array<uint16_t, kMaxPins> value = {}; // 接收该引脚 ADC 采样计数的目标地址
        mjlib::base::inplace_function<void()> config_update; // 配置更改后调用的处理函数
    };

    // These structures are passed by reference to each of the AuxPort
    // instances.  They are responsible for filling in the config and
    // then invoking the "config_update" member.  Then they can read the
    // current values out of AuxInfo::value in the ISR.
    AuxInfo aux_info[2] = {}; // 两个辅助端口的模拟输入配置与结果

    // 初始化 AuxADC 实例
    AuxADC()
    {
        // 正在配置的辅助端口信息
        for (auto &info : aux_info) {
            info.config_update = std::bind(&AuxADC::UpdateConfig, this);
        }
    }

    void ISR_StartSample() MOTEUS_CCM_ATTRIBUTE
    { /* 启动 ADC 采样 */
        if (!any_adc_.load()) {
            return;
        }

        // Trigger injected channels using software mode
        // These are auxiliary measurements that don't require synchronized timing
        if (adc_configs_[0].num_channels) {
            ADC1->CR |= ADC_CR_JADSTART;
        }
        if (adc_configs_[1].num_channels) {
            ADC2->CR |= ADC_CR_JADSTART;
        }
        if (adc_configs_[2].num_channels) {
            ADC3->CR |= ADC_CR_JADSTART;
        }
        static_assert(kMaxAdcs == 3);
        // if (adc_configs_[3].num_channels) { ADC4->CR |= ADC_CR_JADSTART; }
        // if (adc_configs_[4].num_channels) { ADC5->CR |= ADC_CR_JADSTART; }
    }

    void ISR_EndSample() MOTEUS_CCM_ATTRIBUTE
    { /* 读取 ADC 结果 */
        if (!any_adc_.load()) {
            return;
        }

        // Maybe wait for EOC?

        // ADC 数量
        for (int adc_num = 0; adc_num < kMaxAdcs; adc_num++) {
            // 内层遍历的索引
            for (int j = 0; j < adc_configs_[adc_num].num_channels; j++) {
                const uint16_t data = (&adcs_[adc_num]->JDR1)[j]; // 供当前操作读取或更新的数据
                *adc_configs_[adc_num].result_store[j] = data;
            }
        }
    }

private:
    void UpdateConfig()
    { /* 配置 ADC */
        any_adc_.store(false);

        // Zero out our config.
        // 当前遍历位置的索引
        for (int i = 0; i < kMaxAdcs; i++) {
            adcs_[i]->JSQR = 0;
            adc_configs_[i] = {};
        }

        // Zero out our status.
        // 正在配置的辅助端口信息
        for (auto &info : aux_info) {
            info.value = {};
        }

        bool new_any_adc = false; // 本次重新配置后是否仍有活动的 ADC 通道

        // 将一个辅助端口的模拟输入分配到相应 ADC 的注入序列
        auto process_aux_config =
            // info：正在配置的辅助端口信息
            [&](AuxInfo *info) {
                // 遍历 info->config 的元素索引
                for (size_t i = 0; i < info->config.size(); i++) {
                    const auto &cfg = info->config[i]; // 当前辅助引脚指定的 ADC 和通道
                    auto *value = &info->value[i]; // 接收该引脚 ADC 采样计数的目标地址
                    if (cfg.adc_num < 0) {
                        continue;
                    }

                    if (cfg.adc_num >= static_cast<int>(adc_configs_.size())) {
                        mbed_die();
                    }

                    new_any_adc = true;

                    auto &this_adc = adc_configs_[cfg.adc_num]; // 当前 ADC 实例的通道和结果地址配置
                    // 当前注入通道编号在 JSQR 寄存器中的起始位
                    const int pos = this_adc.num_channels == 0   ? ADC_JSQR_JSQ1_Pos
                                    : this_adc.num_channels == 1 ? ADC_JSQR_JSQ2_Pos
                                    : this_adc.num_channels == 2 ? ADC_JSQR_JSQ3_Pos
                                    : this_adc.num_channels == 3 ? ADC_JSQR_JSQ4_Pos
                                                                 : 0;

                    adcs_[cfg.adc_num]->JSQR |= (cfg.channel << pos);
                    this_adc.result_store[this_adc.num_channels] = value;
                    this_adc.num_channels++;

                    // Each ADC only supports at most 4 injected channels.
                    if (this_adc.num_channels > 4) {
                        mbed_die();
                    }
                }
            };

        process_aux_config(&aux_info[0]);
        process_aux_config(&aux_info[1]);

        // Now set the injected length appropriately.

        // 当前遍历位置的索引
        for (int i = 0; i < kMaxAdcs; i++) {
            adcs_[i]->JSQR = adcs_[i]->JSQR | (((adc_configs_[i].num_channels - 1) & 0x03) << ADC_JSQR_JL_Pos);
        }

        // All ready to go!
        any_adc_.store(new_any_adc);
    }

    struct AdcConfig {
        int num_channels = 0; // 该 ADC 已分配的注入通道数
        std::array<uint16_t *, kMaxPins> result_store = {}; // 各注入通道对应的采样结果写入地址
    };

    std::array<AdcConfig, kMaxAdcs> adc_configs_ = {}; // ADC 配置

    std::atomic<bool> any_adc_{false}; // 至少有一个辅助引脚需要 ADC 采样时置位

    // 按硬件编号排列的 ADC 寄存器接口
    ADC_TypeDef *adcs_[5] = {
        ADC1, ADC2, ADC3, ADC4, ADC5,
    };
};

} // namespace moteus
