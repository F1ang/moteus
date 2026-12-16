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

#include <array>
#include <optional>

#include "mbed.h"

#include "mjlib/base/assert.h"

#include "fw/ccm.h"

namespace moteus
{

/// This is brain dead and fast.  It assumes that many pins will have
/// the same callback.  It may result in spurious callbacks.  Use
/// accordingly.
class Stm32GpioInterruptIn
{
public:
    using CallbackFunction = void (*)(uint32_t);

    struct Callback {
        CallbackFunction function = {}; // 功能
        uint32_t data = 0; // 供当前操作读取或更新的数据
        int ref_count = 0; // 参考计数

        // 初始化 Callback 实例
        Callback() {}
        // 初始化 Callback 实例
        // function_in：功能输入
        // data_in：数据输入
        Callback(CallbackFunction function_in, uint32_t data_in)
            : function(function_in)
            , data(data_in)
        {
        }
    };

    // 创建 GPIO 中断输入并登记回调
    // pin：当前配置或访问的硬件引脚
    // function：功能
    // data：供当前操作读取或更新的数据
    static std::optional<Stm32GpioInterruptIn> Make(PinName pin, CallbackFunction function, uint32_t data)
    {
        // See if something already has this interrupt channel claimed.
        const uint32_t pin_index = STM_PIN(pin); // 引脚索引
        if (EXTI->IMR1 & (1 << pin_index)) {
            // Something already has this channel. :(
            return {};
        }

        Callback *const entry = FindCallback(Callback{function, data}); // 条目
        if (!entry) {
            // We exhausted our entry table.
            return {};
        }

        return Stm32GpioInterruptIn{pin, entry};
    }

    // 初始化 Stm32GpioInterruptIn 实例
    // rhs：右操作数
    Stm32GpioInterruptIn(Stm32GpioInterruptIn &&rhs)
        : pin_(rhs.pin_)
        , entry_(rhs.entry_)
        , reg_in_(rhs.reg_in_)
        , mask_(rhs.mask_)
    {
        rhs.pin_ = NC;
    }

    // 接管另一个实例持有的 GPIO 中断资源
    // rhs：右操作数
    Stm32GpioInterruptIn &operator=(Stm32GpioInterruptIn &&rhs)
    {
        pin_ = rhs.pin_;
        entry_ = rhs.entry_;
        reg_in_ = rhs.reg_in_;
        mask_ = rhs.mask_;

        rhs.pin_ = NC;

        return *this;
    }

    // 初始化 Stm32GpioInterruptIn 实例
    // pin：当前配置或访问的硬件引脚
    // entry：条目
    Stm32GpioInterruptIn(PinName pin, Callback *entry)
        : pin_(pin)
        , entry_(entry)
    {
        // GPIO port clocks are enabled centrally in SetupClock(); only the
        // SYSCFG clock (for EXTI line muxing) is needed locally here.
        __HAL_RCC_SYSCFG_CLK_ENABLE();

        const uint32_t port_index = STM_PORT(pin); // 端口索引
        const uint32_t pin_index = STM_PIN(pin); // 引脚索引

        // GPIO 接口或其配置
        GPIO_TypeDef *gpio = reinterpret_cast<GPIO_TypeDef *>([&]() {
            switch (port_index) {
            case PortA:
                return GPIOA_BASE;
            case PortB:
                return GPIOB_BASE;
            case PortC:
                return GPIOC_BASE;
            case PortD:
                return GPIOD_BASE;
            case PortE:
                return GPIOE_BASE;
            case PortF:
                return GPIOF_BASE;
            }
            MJ_ASSERT(false);
            return GPIOA_BASE;
        }());
        reg_in_ = &gpio->IDR;
        mask_ = static_cast<uint32_t>(1 << (static_cast<uint32_t>(pin) & 0xf));

        entry_->ref_count++;

        // Set up as GPIO and input.
        pin_function(pin, STM_PIN_DATA(STM_MODE_INPUT, GPIO_NOPULL, 0));

        // Configure our port as the one for this pin.
        const auto shift = 4u * (pin_index & 0x03); // 移位量
        const auto original = SYSCFG->EXTICR[pin_index >> 2] & ~(0x0fu << shift); // 原始
        SYSCFG->EXTICR[pin_index >> 2] = original | (port_index << shift);

        // We want both rising and falling edges.
        EXTI->RTSR1 |= (1 << pin_index);
        EXTI->FTSR1 |= (1 << pin_index);

        // Enable the external interrupt.
        EXTI->IMR1 |= (1 << pin_index);

        const auto irq_index = FindIrqIndex(pin_); // 中断索引

        if (irq_count(irq_index) == 0) {
            // We need to configure and enable this IRQ.
            const auto irqn = FindIrqN(irq_index); // 该外设对应的中断号

            NVIC_SetVector(irqn, reinterpret_cast<uint32_t>(&Stm32GpioInterruptIn::ISR_Routine));
            HAL_NVIC_SetPriority(irqn, 1, 0);
            NVIC_EnableIRQ(irqn);
        }
        (irq_count(irq_index))++;
    }

    // 结束 Stm32GpioInterruptIn 实例的生命周期
    ~Stm32GpioInterruptIn()
    {
        // Check if we're in the "unspecified but valid state"
        // post-move-from.
        if (pin_ == NC) {
            return;
        }

        entry_->ref_count--;

        const auto pin_index = STM_PIN(pin_); // 引脚索引

        EXTI->IMR1 &= ~(1 << pin_index);

        const auto irq_index = FindIrqIndex(pin_); // 中断索引

        if (irq_count(irq_index) == 1) {
            // We need to disable this IRQ.
            const auto irqn = FindIrqN(irq_index); // 该外设对应的中断号
            NVIC_DisableIRQ(irqn);
            NVIC_ClearPendingIRQ(irqn);
        }
        irq_count(irq_index)--;

        if (entry_->ref_count == 0) {
            entry_->function = nullptr;
            entry_->data = 0;
        }
    }

    // 从当前接口读取数据
    bool read()
    {
        return (*reg_in_ & mask_) != 0;
    }

private:
    // 查找回调
    // cbk：回调
    static Callback *FindCallback(Callback cbk)
    {
        // First look for matches.
        // 条目
        for (auto &entry : entries_) {
            if (entry.function == cbk.function && entry.data == cbk.data) {
                return &entry;
            }
        }
        // Then look for empties.
        // 条目
        for (auto &entry : entries_) {
            if (entry.function == nullptr) {
                entry = cbk;
                return &entry;
            }
        }
        return nullptr;
    }

    // 查找中断索引
    // pin：当前配置或访问的硬件引脚
    static int FindIrqIndex(PinName pin)
    {
        const auto pin_index = STM_PIN(pin); // 引脚索引
        if (pin_index <= 4) {
            return pin_index;
        }
        if (pin_index <= 9) {
            return 5;
        }
        if (pin_index <= 15) {
            return 6;
        }
        return 0;
    }

    // 查找该输入线对应的中断号
    // index：索引，用于选择当前元素或通道
    static IRQn_Type FindIrqN(int index)
    {
        // 中断 N
        constexpr IRQn_Type kIrqN[7] = {
            EXTI0_IRQn, EXTI1_IRQn, EXTI2_IRQn, EXTI3_IRQn, EXTI4_IRQn, EXTI9_5_IRQn, EXTI15_10_IRQn,
        };
        return kIrqN[index];
    }

    // 分派当前 GPIO 中断并调用已注册的回调
    static void ISR_Routine() MOTEUS_CCM_ATTRIBUTE
    {
        // Clear everything in one fell swoop!
        EXTI->PR1 = 0x0000ffff;

        // 条目
        for (auto &entry : entries_) {
            if (!entry.function) {
                continue;
            }
            entry.function(entry.data);
        }
    }

    static constexpr int kMaxCallbacks = 5; // 最大回调

    static Callback entries_[kMaxCallbacks]; // 条目

    // There are at most 7 external IRQ lines.
    // 返回已触发的中断次数
    // i：当前遍历位置的索引
    static int &irq_count(int i)
    {
        static std::array<int, 7> data = {{}}; // 供当前操作读取或更新的数据
        return data[i];
    }

    PinName pin_; // 当前配置或访问的硬件引脚

    Callback *entry_ = nullptr; // 条目

    volatile uint32_t *reg_in_ = nullptr; // 寄存器输入
    uint32_t mask_ = 0; // 掩码
};

} // namespace moteus
