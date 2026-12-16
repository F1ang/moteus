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

/// Pre-calculate a thermistor table, then use it online to
/// efficiently determine the temperature given a thermistor ADC
/// reading.
class Thermistor
{
public:
    // Which side of the voltage divider holds the NTC thermistor.
    // The fixed resistor is on the opposite side.
    enum NtcSide {
        kHigh, // NTC on high side (toward Vcc), R on low side (toward GND)
        kLow, // NTC on low side (toward GND), R on high side (toward Vcc)
    };

    // 初始化 Thermistor 实例
    // ntc_side：NTC 在分压电路中位于电源侧还是接地侧
    Thermistor(NtcSide ntc_side = kHigh)
        : ntc_side_(ntc_side)
    {
    }

    // 根据热敏电阻的标称阻值重新生成温度查找表
    // resistance_ohm：电阻，单位为欧姆
    void Reset(float resistance_ohm)
    {
        // 遍历 table_ 的元素索引
        for (size_t i = 0; i < table_.size(); i++) {
            table_[i] = MakeTable(i * 4096 / table_.size(), resistance_ohm);
        }
    }

    // 对相邻表项做线性插值，将 ADC 读数换算为摄氏温度
    // adc_raw：ADC 原始
    float Calculate(uint16_t adc_raw) MOTEUS_CCM_ATTRIBUTE
    {
        constexpr int adc_max = 4096; // 12 位 ADC 的满量程刻度
        // 参与插值的左侧温度表项索引
        const size_t offset = std::max<size_t>(1, std::min<size_t>(table_.size() - 2, adc_raw * table_.size() / adc_max));
        const int16_t this_value = offset * adc_max / table_.size(); // 左侧表项对应的 ADC 计数
        const int16_t next_value = (offset + 1) * adc_max / table_.size(); // 右侧表项对应的 ADC 计数
        const float temp1 = table_[offset]; // 左侧表项的摄氏温度
        const float temp2 = table_[offset + 1]; // 右侧表项的摄氏温度
        return temp1 + (temp2 - temp1) * static_cast<float>(adc_raw - this_value) / static_cast<float>(next_value - this_value);
    }

private:
    // 由分压电路和 B 参数计算一个表项的温度
    // count：正在累计或遍历的数量
    // thermistor_value：热敏电阻在 25 摄氏度时的标称阻值
    float MakeTable(size_t count, float thermistor_value)
    {
        const float v = 3.3f * count / 4096.0f; // 根据 ADC 计数换算的分压点电压
        constexpr float B = 4050.0f; // 热敏电阻的 B 常数，单位为开尔文
        // 分压电路中固定电阻的阻值，单位为欧姆
        constexpr float R = 10000.0f; // The resistor divider pair.

        // 根据分压方向和电压反算的热敏电阻阻值
        const float r_t = (ntc_side_ == kHigh) ? (3.3f * R / v - R) : (R * v / (3.3f - v));
        return (1.0f / (1.0f / (273.15f + 25.0f) + (1.0f / B) * std::log(r_t / thermistor_value)) - 273.15f);
    }

    const NtcSide ntc_side_; // NTC 在分压电路中的连接方向
    std::array<float, 32> table_ = {}; // 按 ADC 计数等间距存储的温度查找表
};
} // namespace moteus
