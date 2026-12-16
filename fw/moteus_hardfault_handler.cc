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

#include "fw/millisecond_timer.h"
#include "fw/moteus_hw.h"
#include "fw/stm32.h"

extern "C" {
// 硬件故障处理hardfault
// hardfault_args：硬件故障参数
void hard_fault_handler_c(unsigned int *hardfault_args)
{
    volatile unsigned int stacked_r0; // 异常入栈的 r0
    volatile unsigned int stacked_r1; // 异常入栈的 r1
    volatile unsigned int stacked_r2; // 异常入栈的 r2
    volatile unsigned int stacked_r3; // 异常入栈的 r3
    volatile unsigned int stacked_r12; // 异常入栈的 r12
    volatile unsigned int stacked_lr; // 异常入栈的 lr
    volatile unsigned int stacked_pc; // 异常入栈的 pc
    volatile unsigned int stacked_psr; // 异常入栈的 psr

    stacked_r0 = ((unsigned long)hardfault_args[0]);
    (void)stacked_r0;
    stacked_r1 = ((unsigned long)hardfault_args[1]);
    (void)stacked_r1;
    stacked_r2 = ((unsigned long)hardfault_args[2]);
    (void)stacked_r2;
    stacked_r3 = ((unsigned long)hardfault_args[3]);
    (void)stacked_r3;

    stacked_r12 = ((unsigned long)hardfault_args[4]);
    (void)stacked_r12;
    stacked_lr = ((unsigned long)hardfault_args[5]);
    (void)stacked_lr;
    stacked_pc = ((unsigned long)hardfault_args[6]);
    (void)stacked_pc;
    stacked_psr = ((unsigned long)hardfault_args[7]);
    (void)stacked_psr;

    // Do our best to disable the motor driver, so we cause fewer
    // explosions!  MoteusEnsureOff is documented to be safe to call from
    // here.
    moteus::MoteusEnsureOff();

    const auto debug_led = moteus::g_hw_pins.debug_led1; // 调试指示灯
    // io 端口
    volatile GPIO_TypeDef *io_port = (debug_led == PF_0) ? GPIOF : (debug_led == PB_15) ? GPIOB : GPIOF;
    // 用于选择目标位的掩码
    const uint32_t bitmask = (debug_led == PF_0) ? (1 << 0) : (debug_led == PB_15) ? (1 << 15) : (1 << 0);

    moteus::MillisecondTimer timer; // 提供时基的定时器

    while (1) {
        io_port->ODR &= ~bitmask;
        timer.wait_ms(200);
        io_port->ODR |= bitmask;
        timer.wait_ms(200);

        io_port->ODR &= ~bitmask;
        timer.wait_ms(200);
        io_port->ODR |= bitmask;
        timer.wait_ms(500);
    }
}
}
