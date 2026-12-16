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

#include "mbed.h"

#include "mjlib/micro/flash.h"

namespace moteus
{

class Stm32G4Flash : public mjlib::micro::FlashInterface
{
public:
    // 初始化 Stm32G4Flash 实例
    Stm32G4Flash() {}
    // 结束 Stm32G4Flash 实例的生命周期
    ~Stm32G4Flash() override {}

    // 返回固件记录的设备信息
    Info GetInfo() override
    {
        Info result; // 保存本次运算的结果
        // The final 4k of flash
        result.start = reinterpret_cast<char *>(0x807f000);
        result.end = result.start + 0x1000;
        return result;
    }

    // 擦除
    void Erase() override
    {
        uint32_t page_err = 0; // 页误差
        FLASH_EraseInitTypeDef erase_options{}; // 擦除选项
        erase_options.TypeErase = FLASH_TYPEERASE_PAGES;
        erase_options.Banks = FLASH_BANK_2;
        erase_options.Page = 126;
        erase_options.NbPages = 2;
        if (HAL_FLASHEx_Erase(&erase_options, &page_err) != HAL_OK) {
            mbed_die();
        }
        if (page_err != 0xffffffff) {
            mbed_die();
        }
    }

    // 解锁闪存以允许编程或擦除
    void Unlock() override
    {
        HAL_FLASH_Unlock();
    }

    // 锁定闪存写入接口
    void Lock() override
    {
        if (shadow_bits_) {
            FlushWord();
        }
        HAL_FLASH_Lock();
    }

    // 将一个字节写入指定的闪存地址
    // ptr：当前访问位置的指针
    // value：处理中的数值
    void ProgramByte(char *ptr, uint8_t value) override
    {
        const uint32_t intaddr = reinterpret_cast<uint32_t>(ptr); // 便于判断页和地址对齐的整数形式地址
        const uint32_t this_shadow = intaddr & ~(0x7); // 当前暂存
        const uint32_t offset = intaddr & 0x7; // 偏移量

        if (this_shadow != shadow_start_ && shadow_start_ != 0) {
            FlushWord();
        }

        shadow_start_ = this_shadow;

        shadow_ |= (static_cast<uint64_t>(value) << (offset * 8));
        shadow_bits_ |= (0xffull << (offset * 8));

        if (shadow_bits_ == 0xffffffffffffffffull) {
            FlushWord();
        }
    }

private:
    // 将暂存的字数据提交到闪存
    void FlushWord()
    {
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, shadow_start_, shadow_);
        shadow_start_ = 0;
        shadow_ = 0;
        shadow_bits_ = 0;
    }

    uint32_t shadow_start_ = 0; // 暂存起始
    uint64_t shadow_ = 0; // 暂存
    uint64_t shadow_bits_ = 0; // 暂存位
};

} // namespace moteus
