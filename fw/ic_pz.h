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

#include "mjlib/base/inplace_function.h"

#include "fw/millisecond_timer.h"
#include "fw/stm32_spi.h"

/* ------------------------ 编码器驱动不只是读取位置，还要保证位置数据的实时性 ----------------------- */

namespace moteus
{
class IcPz
{
public:
    struct Options : Stm32Spi::Options {
        uint8_t resolution_bits = 24; // 24 位分辨率
    };

    // 初始化 IcPz 实例
    // options：初始化或执行本操作时采用的选项
    // timer：提供时基的定时器
    IcPz(const Options &options,
         MillisecondTimer *timer) // 立即执行的 Lambda
        : spi_([&]() {
            auto options_copy = options; // 选项副本
            options_copy.width = 8;
            options_copy.mode = 0;
            return options_copy;
        }())
        , timer_(timer)
    {
    }

    // 设置额外读取
    // bitfield：位域
    void SetExtraRead(uint8_t bitfield)
    {
        extra_read_ = bitfield;
    }

    // Issue the given command.
    // 向编码器发送内部命令
    // cmd：待解析或执行的命令
    void StartCommand(uint8_t cmd)
    {
        const auto mode = mode_.load(); // 模式
        // We can't do anything here.
        if (mode == kWarmup) {
            return;
        }

        ExitOperating();

        tx_buffer_[0] = kSpiWriteCommand;
        tx_buffer_[1] = cmd;
        DmaTransfer(2);

        command_active_ = true;

        EnterOperating();
    }

    // 每发送一个字节，同时接收一个字节
    // reg：访问的寄存器地址或编号
    // output：输出
    void ReadRegisters(uint8_t reg, mjlib::base::string_span output)
    {
        const auto mode = mode_.load(); // 模式
        if (mode == kWarmup) {
            return;
        }

        ExitOperating();

        tx_buffer_[0] = kSpiReadRegisters;
        tx_buffer_[1] = reg;
        tx_buffer_[2] = 0;
        MJ_ASSERT((output.size() + 3) < static_cast<int>(sizeof(tx_buffer_)));
        std::memset(&tx_buffer_[3], 0, output.size());

        DmaTransfer(3 + output.size());

        std::memcpy(&output[0], &rx_buffer_[3], output.size());

        EnterOperating();
    }

    // 写入寄存器组
    // reg：访问的寄存器地址或编号
    // data：本次传输使用的数据缓冲区
    void WriteRegisters(uint8_t reg, std::string_view data)
    {
        const auto mode = mode_.load(); // 模式
        if (mode == kWarmup) {
            return;
        }

        ExitOperating();

        tx_buffer_[0] = kSpiWriteRegisters;
        tx_buffer_[1] = reg;
        MJ_ASSERT((data.size() + 2) < static_cast<int>(sizeof(tx_buffer_)));
        std::memcpy(&tx_buffer_[2], &data[0], data.size());
        DmaTransfer(2 + data.size());

        EnterOperating();
    }

    // 执行每毫秒调度一次的维护工作
    void PollMillisecond()
    {
        const auto mode = mode_.load(); // 模式
        switch (mode) {
        case kWarmup: {
            if (timer_->read_ms() < 15) {
                return;
            }
            Initialize();
            mode_.store(kOperating);
            break;
        }
        case kOperating: {
            DoOperating();
            break;
        }
        case kCommand: {
            break;
        }
        }
    }

    // 发送命令
    //    ↓
    // command_active = true
    //    ↓
    // 周期性查询寄存器 0x76
    //    ↓
    // 检查 cmd
    //    ↓
    // cmd == 0
    //    ↓
    // command_active = false
    // 执行运行控制
    void DoOperating()
    {
        if ((timer_->read_ms() % 10) != 0) {
            return;
        }

        if (command_active_) {
            ExitOperating();

            tx_buffer_[0] = kSpiReadRegisters;
            tx_buffer_[1] = 0x76;
            tx_buffer_[2] = 0x00;
            tx_buffer_[3] = 0x00;
            tx_buffer_[4] = 0x00;

            DmaTransfer(5);

            status_.cmd_stat = rx_buffer_[3];
            status_.cmd = rx_buffer_[4];

            if (status_.cmd == 0x00) {
                command_active_ = false;
            }
            EnterOperating();
        }

        if (extra_read_ & 0x01) {
            ExitOperating();

            tx_buffer_[0] = kSpiReadDiagnosis;
            tx_buffer_[1] = 0x00;
            tx_buffer_[2] = 0x00;
            tx_buffer_[3] = 0x00;
            tx_buffer_[4] = 0x00;

            DmaTransfer(5);

            status_.dig_sat = (rx_buffer_[1] & 0x01) ? true : false;
            status_.led_cur_low = (rx_buffer_[1] & 0x02) ? true : false;
            status_.temp_not_steady = (rx_buffer_[1] & 0x04) ? true : false;
            status_.vddio_low = (rx_buffer_[1] & 0x08) ? true : false;
            status_.interp_err = (rx_buffer_[1] & 0x10) ? true : false;
            status_.abz_not_ready = (rx_buffer_[1] & 0x40) ? true : false;
            status_.uvw_not_ready = (rx_buffer_[1] & 0x80) ? true : false;

            status_.pos_alpha = (rx_buffer_[2] & 0x01) ? true : false;
            status_.pos_omega = (rx_buffer_[2] & 0x02) ? true : false;
            status_.dig_not_steady = (rx_buffer_[2] & 0x04) ? true : false;
            status_.prc_sync_failed = (rx_buffer_[2] & 0x08) ? true : false;
            status_.ana_bound = (rx_buffer_[2] & 0x10) ? true : false;
            status_.dig_bound = (rx_buffer_[2] & 0x20) ? true : false;
            status_.temp1 = (rx_buffer_[2] & 0x40) ? true : false;
            status_.temp2 = (rx_buffer_[2] & 0x80) ? true : false;

            status_.adi = rx_buffer_[3];
            status_.dig = rx_buffer_[4];

            EnterOperating();
        }

        if (extra_read_ & 0x02) {
            ExitOperating();

            WriteRegister(0x40, 0x01);

            tx_buffer_[0] = kSpiReadRegisters;
            tx_buffer_[1] = kAiPhases;
            tx_buffer_[2] = 0;
            memset(&tx_buffer_[3], 0, 4);

            DmaTransfer(3 + 4);

            // ai 相位整数
            const int16_t ai_phases_int = static_cast<int16_t>((rx_buffer_[4] << 8) | (rx_buffer_[3] << 0)) >> 6;

            status_.ai_phases = static_cast<float>(ai_phases_int) / 512.0f * 180.0f;

            // ai 缩放系数整数
            const int16_t ai_scales_int = static_cast<int16_t>((rx_buffer_[6] << 8) | (rx_buffer_[5] << 0)) >> 6;

            status_.ai_scales = static_cast<float>(ai_scales_int) / 1820.0f + 1.0f;

            EnterOperating();
        }
    }

    // 编码器运行状态
    struct Status {
        bool active = false; // 有效
        bool err = false; // 误差
        bool warn = false; // 警告
        uint32_t value = 0; // 处理中的数值
        uint8_t nonce = 0; // 每收到新样本时递增，用于区分连续两次读数
        uint8_t cmd = 0; // 待解析或执行的命令
        uint8_t cmd_stat = 0; // 指令状态

        float ai_phases = 0.0; // ai 相位
        float ai_scales = 0.0; // ai 缩放系数

        bool dig_sat = false; // 数字信号饱和
        bool led_cur_low = false; // 指示灯电流低
        bool temp_not_steady = false; // 温度未稳定
        bool vddio_low = false; // vddio 低
        bool interp_err = false; // 插值误差
        bool abz_not_ready = false; // abz 未就绪
        bool uvw_not_ready = false; // uvw 未就绪

        bool pos_alpha = false; // 位置 alpha
        bool pos_omega = false; // 位置角速度
        bool dig_not_steady = false; // 数字信号未稳定
        bool prc_sync_failed = false; // prc 同步失败
        bool ana_bound = false; // ana 界限
        bool dig_bound = false; // 数字信号界限
        bool temp1 = false; // 温度 1
        bool temp2 = false; // 温度 2

        uint8_t adi = 0; // adi 无符号数值
        uint8_t dig = 0; // 数字信号

        // 把状态变量注册到序列化系统
        template <typename Archive>
        // 通过归档器 a 逐项访问可序列化的字段
        void Serialize(Archive *a)
        {
            a->Visit(MJ_NVP(active));
            a->Visit(MJ_NVP(err));
            a->Visit(MJ_NVP(warn));
            a->Visit(MJ_NVP(value));
            a->Visit(MJ_NVP(nonce));
            a->Visit(MJ_NVP(cmd));
            a->Visit(MJ_NVP(cmd_stat));
            a->Visit(MJ_NVP(ai_phases));
            a->Visit(MJ_NVP(ai_scales));
            a->Visit(MJ_NVP(dig_sat));
            a->Visit(MJ_NVP(led_cur_low));
            a->Visit(MJ_NVP(temp_not_steady));
            a->Visit(MJ_NVP(vddio_low));
            a->Visit(MJ_NVP(interp_err));
            a->Visit(MJ_NVP(abz_not_ready));
            a->Visit(MJ_NVP(uvw_not_ready));
            a->Visit(MJ_NVP(pos_alpha));
            a->Visit(MJ_NVP(pos_omega));
            a->Visit(MJ_NVP(dig_not_steady));
            a->Visit(MJ_NVP(prc_sync_failed));
            a->Visit(MJ_NVP(ana_bound));
            a->Visit(MJ_NVP(dig_bound));
            a->Visit(MJ_NVP(temp1));
            a->Visit(MJ_NVP(temp2));
            a->Visit(MJ_NVP(adi));
            a->Visit(MJ_NVP(dig));
        }
    };

    // 在中断中启动下一次采样
    void ISR_StartSample() MOTEUS_CCM_ATTRIBUTE
    {
        const auto mode = mode_.load(); // 模式
        if (mode != kOperating) {
            return;
        } // 工作状态
        if (active_.load()) {
            return;
        } // 如果正在采样，则不再采样

        // 启动位置采样
        StartDma(6);
        active_.store(true);
    }

    // 采样完成后，读取数据
    void ISR_MaybeFinishSample() MOTEUS_CCM_ATTRIBUTE
    {
        if (!active_.load()) {
            return;
        } // 检查是否存在正在进行的 DMA
        if (!spi_.is_dma_finished()) {
            return;
        } // 检查 DMA 是否完成

        spi_.finish_dma_transfer(); // 结束 DMA

        // 解析24位位置
        status_.active = true;
        status_.value =
            (static_cast<uint32_t>(rx_buffer_[1]) << 16) | (static_cast<uint32_t>(rx_buffer_[2]) << 8) | (static_cast<uint32_t>(rx_buffer_[3]) << 0);

        // 解析错误和警告
        status_.err = (rx_buffer_[4] & 0x80) ? true : false;
        status_.warn = (rx_buffer_[4] & 0x40) ? true : false;
        status_.nonce += 1; // 数据更新计数器
        active_.store(false); // 释放 DMA 占用状态

        // TODO: verify CRC.
    }

    // 供调用方读取或更新的运行状态
    const Status &status()
    {
        return status_;
    }
    Status status_; // 供模块维护和上报的状态

private:
    struct ConfigValue {
        uint8_t bank = 0; // 存储区
        uint8_t address = 0; // 被访问的目标地址
        uint8_t value = 0; // 处理中的数值
    };

    // Bank, address, desired value
    static constexpr ConfigValue kDesiredRegisters[] = {
        // 寄存器配置表
        {
            0x00,
            0x01,
            0x01,
        }, // PORTX_DIS=0/0/0  VDDIOSEL=01 (3.3V)
        {
            0x07,
            0x08,
            0x18,
        }, // SPI_ST_PDL=24 (24 single turn position bits)
        {
            0x07,
            0x09,
            0x00,
        }, // SPI_MT_PDL=0 (0 multiturn position bits)
    };

    template <typename T>
    // 将地址转换为 DMA 寄存器所需的 32 位无符号整数
    // value：处理中的数值
    static uint32_t u32(T value)
    {
        return reinterpret_cast<uint32_t>(value);
    }

    // 退出正常运行状态
    void ExitOperating()
    {
        mode_.store(kCommand); // 停止新的位置读取任务
        while (active_.load())
            ; // 等待当前采样完成
    }

    // 写入编码器配置寄存器
    void Initialize()
    {
        // 配置数值
        for (const auto &config_value : kDesiredRegisters) {
            WriteConfigValue(config_value);
        }

        PopulateOperatingBuffer();
    }

    // 切换到正常运行状态
    void EnterOperating()
    {
        PopulateOperatingBuffer(); // 填充发送缓冲区
        mode_.store(kOperating); // 进入工作模式，允许新的位置读取任务
    }

    // buff发送
    void PopulateOperatingBuffer()
    {
        // All done.  From here on out, our transmit frame will always be
        // the same.
        tx_buffer_[0] = kSpiReadPosition;
        tx_buffer_[1] = 0x00;
        tx_buffer_[2] = 0x00;
        tx_buffer_[3] = 0x00;
        tx_buffer_[4] = 0x00;
        tx_buffer_[5] = 0x00;
    }

    // 写入配置数值
    // config_value：配置数值
    void WriteConfigValue(const ConfigValue &config_value)
    {
        WriteRegister(0x40, config_value.bank);
        WriteRegister(config_value.address, config_value.value);
    }

    // 写入单个寄存器
    // address：被访问的目标地址
    // value：处理中的数值
    void WriteRegister(uint8_t address, uint8_t value)
    {
        tx_buffer_[0] = 0xCF;
        tx_buffer_[1] = address;
        tx_buffer_[2] = value;

        DmaTransfer(3);
    }

    // DMA 传输
    // size：本次操作涉及的数据长度
    void DmaTransfer(int size)
    {
        StartDma(size);
        spi_.finish_dma_transfer();
    }

    // 启动 DMA
    // size：本次操作涉及的数据长度
    void StartDma(int size) MOTEUS_CCM_ATTRIBUTE
    {
        spi_.start_dma_transfer(std::string_view(reinterpret_cast<const char *>(&tx_buffer_[0]), size),
                                mjlib::base::string_span(reinterpret_cast<char *>(&rx_buffer_[0]), size));
    }

    uint8_t tx_buffer_[16] = {}; // 保存准备发送的字节
    uint8_t rx_buffer_[16] = {}; // 保存接收到的字节

    Stm32Spi spi_; // SPI 接口或其配置
    MillisecondTimer *const timer_; // 提供计时服务的定时器

    bool command_active_ = false; // 指令有效
    uint8_t extra_read_ = 0; // 额外读取

    enum Mode {
        kWarmup,
        kOperating, // 正常工作阶段
        kCommand,
    };
    // Only written from the program context.
    std::atomic<Mode> mode_{kWarmup}; // 原子变量，避免普通变量在并发访问时产生数据竞争

    ////////////////////////////////////
    /// To be accessed from ISR context.

    // True if a position read is currently outstanding.  Only written
    // from an ISR context.
    std::atomic<bool> active_{false}; // 有效

    ////////////////////////////////////
    /// Constants
    static constexpr uint8_t kSpiReadRegisters = 0x81; // 读取寄存器
    static constexpr uint8_t kSpiWriteRegisters = 0xCF; // 写入寄存器
    static constexpr uint8_t kSpiReadPosition = 0xA6; // 读取位置
    static constexpr uint8_t kSpiWriteCommand = 0xD9; // 写入命令
    static constexpr uint8_t kSpiReadDiagnosis = 0x9C; // 读取诊断

    // Ai 相位
    static constexpr uint8_t kAiPhases = 0x28; // bank 1
};
} // namespace moteus
