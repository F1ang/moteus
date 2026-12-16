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

#include <optional>

#include "mbed.h"

#include "hal/spi_api.h"

#include "mjlib/base/string_span.h"

#include "fw/ccm.h"
#include "fw/stm32_digital_output.h"
#include "fw/stm32_dma.h"

namespace moteus
{

class Stm32Spi
{
public:
    struct Options {
        PinName mosi = NC; // SPI 主发从收引脚
        PinName miso = NC; // SPI 主收从发引脚
        PinName sck = NC; // SPI 时钟引脚
        PinName cs = NC; // SPI 片选引脚
        int frequency = 10000000; // 频率
        int width = 16; // 宽度
        int mode = 1; // 模式
        uint16_t timeout = 20000; // 等待 SPI 传输完成的超时限制

        // Only necessary if DMA operations will be used.
        DMA_Channel_TypeDef *rx_dma = nullptr; // 接收 DMA
        DMA_Channel_TypeDef *tx_dma = nullptr; // 发送 DMA
    };

    // 初始化 Stm32Spi 实例
    // options：初始化或执行本操作时采用的选项
    Stm32Spi(const Options &options)
        : cs_(options.cs == NC ? std::nullopt : std::optional<Stm32DigitalOutput>(std::in_place, options.cs, 1))
        , options_(options)
    {

        spi_init(&spi_, options.mosi, options.miso, options.sck, NC);
        spi_format(&spi_, options.width, options.mode, 0);
        spi_frequency(&spi_, options.frequency);

        auto *const spi = spi_.spi.handle.Instance; // SPI 接口或其配置
        spi->CR1 &= ~SPI_CR1_SPE;

        if (options_.rx_dma || options_.tx_dma) {
            MJ_ASSERT(options_.rx_dma);
            MJ_ASSERT(options_.tx_dma);

            __HAL_RCC_DMAMUX1_CLK_ENABLE();
            __HAL_RCC_DMA1_CLK_ENABLE();
            __HAL_RCC_DMA2_CLK_ENABLE();

            dmamux_rx_ = Stm32Dma::SelectDmamux(options_.rx_dma);
            dmamux_tx_ = Stm32Dma::SelectDmamux(options_.tx_dma);

            options_.rx_dma->CCR =
                DMA_PERIPH_TO_MEMORY | DMA_PINC_DISABLE | DMA_MINC_ENABLE | DMA_PDATAALIGN_BYTE | DMA_MDATAALIGN_BYTE | DMA_PRIORITY_HIGH;
            options_.tx_dma->CCR =
                DMA_MEMORY_TO_PERIPH | DMA_PINC_DISABLE | DMA_MINC_ENABLE | DMA_PDATAALIGN_BYTE | DMA_MDATAALIGN_BYTE | DMA_PRIORITY_HIGH;
            dmamux_rx_->CCR = GetSpiRxRequest(spi) & DMAMUX_CxCR_DMAREQ_ID;
            dmamux_tx_->CCR = GetSpiTxRequest(spi) & DMAMUX_CxCR_DMAREQ_ID;

            options_.tx_dma->CPAR = u32(&spi->DR);
            options_.rx_dma->CPAR = u32(&spi->DR);
        }
    }

    // 设置片选
    // cs：SPI 片选引脚
    void set_cs(PinName cs)
    {
        // The SPI class may be used from an interrupt.  If we want to
        // change the CS line, we have to make sure no one can use it
        // while it is being changed.
        __disable_irq();
        cs_.emplace(cs, 1);
        __enable_irq();
    }

    // 将数据写入当前接口
    // value：处理中的数值
    uint16_t write(uint16_t value) MOTEUS_CCM_ATTRIBUTE
    {
        start_write(value);
        return finish_write();
    }

    // 启动一次 SPI 写事务
    // value：处理中的数值
    void start_write(uint16_t value) MOTEUS_CCM_ATTRIBUTE
    {
        auto *const spi = spi_.spi.handle.Instance; // SPI 接口或其配置
        if (cs_) {
            cs_->clear();
        }

        // This doesn't seem to be a whole lot faster than the HAL in
        // practice, but it doesn't hurt to do it ourselves and not have
        // to worry about the extra stuff the HAL does.
        uint16_t timeout = options_.timeout; // 等待 SPI 传输完成的超时限制
        while (((spi->SR & SPI_SR_BSY) != 0) && timeout) {
            timeout--;
        }

        // Ensure there is nothing in the FIFO.
        while (spi->SR & SPI_SR_RXNE) {
            (void)spi->DR;
        }
        spi->DR = value;
        spi->CR1 |= SPI_CR1_SPE;
    }

    // 结束当前 SPI 写事务
    uint16_t finish_write() MOTEUS_CCM_ATTRIBUTE
    {
        auto *const spi = spi_.spi.handle.Instance; // SPI 接口或其配置

        uint16_t timeout = options_.timeout; // 等待 SPI 传输完成的超时限制

        while (((spi->SR & SPI_SR_RXNE) == 0) && timeout) {
            timeout--;
        }
        const uint16_t result = spi->DR; // 保存本次运算的结果
        while (((spi->SR & SPI_SR_TXE) == 0) && timeout) {
            timeout--;
        }
        while (((spi->SR & SPI_SR_BSY) != 0) && timeout) {
            timeout--;
        }
        spi->CR1 &= ~(SPI_CR1_SPE);

        if (cs_) {
            cs_->set();
        }
        return result;
    }

    // These methods perform single byte transactions without manipulating CS.
    // They can be used to construct arbitrary length SPI transactions when
    // DMA can't be used and timing must be controlled.
    // 将一个字节提交到 SPI 发送端
    // value：处理中的数值
    void start_byte(uint8_t value) MOTEUS_CCM_ATTRIBUTE
    {
        auto *const spi = spi_.spi.handle.Instance; // SPI 接口或其配置

        uint16_t timeout = options_.timeout; // 等待 SPI 传输完成的超时限制
        while (((spi->SR & SPI_SR_BSY) != 0) && timeout) {
            timeout--;
        }

        while (spi->SR & SPI_SR_RXNE) {
            (void)spi->DR;
        }

        // Make sure to only write one byte to the data register
        *reinterpret_cast<volatile uint8_t *>(&(spi->DR)) = value;
        spi->CR1 |= SPI_CR1_SPE;
    }

    // 等待当前字节传输完成并取回读数
    uint8_t finish_byte() MOTEUS_CCM_ATTRIBUTE
    {
        auto *const spi = spi_.spi.handle.Instance; // SPI 接口或其配置

        uint16_t timeout = options_.timeout; // 等待 SPI 传输完成的超时限制

        while (((spi->SR & SPI_SR_RXNE) == 0) && timeout) {
            timeout--;
        }

        // Make sure to only read one byte from the data register
        const uint8_t result = *reinterpret_cast<volatile uint8_t *>(&(spi->DR)); // 保存本次运算的结果
        while (((spi->SR & SPI_SR_TXE) == 0) && timeout) {
            timeout--;
        }
        while (((spi->SR & SPI_SR_BSY) != 0) && timeout) {
            timeout--;
        }

        return result;
    }

    // 配置 DMA 缓冲区并开始传输
    // tx_buffer：发送缓冲区
    // rx_buffer：接收缓冲区
    void start_dma_transfer(std::string_view tx_buffer, mjlib::base::string_span rx_buffer) MOTEUS_CCM_ATTRIBUTE
    {
        if (cs_) {
            cs_->clear();
        }

        auto *const spi = spi_.spi.handle.Instance; // SPI 接口或其配置

        // Empty out the receive FIFO.
        while (spi->SR & SPI_SR_FRLVL_Msk) {
            (void)spi->DR;
        }

        // We should not have a transaction operating at the moment.
        // MJ_ASSERT((spi->CR2 & (SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN)) == 0);
        // MJ_ASSERT(tx_buffer.size() == static_cast<size_t>(rx_buffer.size()));

        options_.rx_dma->CNDTR = tx_buffer.size();
        options_.tx_dma->CNDTR = rx_buffer.size();

        options_.rx_dma->CMAR = u32(&rx_buffer[0]);
        options_.tx_dma->CMAR = u32(&tx_buffer[0]);

        spi->CR2 |= SPI_CR2_RXDMAEN;

        options_.tx_dma->CCR |= DMA_CCR_EN;
        options_.rx_dma->CCR |= DMA_CCR_EN;

        spi->CR2 |= SPI_CR2_TXDMAEN;

        spi->CR1 |= SPI_CR1_SPE;
    }

    // 检查本次 DMA 传输是否完成
    bool is_dma_finished() MOTEUS_CCM_ATTRIBUTE
    {
        auto *const spi = spi_.spi.handle.Instance; // SPI 接口或其配置

        return ((spi->SR & SPI_SR_BSY) == 0) && ((spi->SR & SPI_SR_FTLVL_Msk) == 0) && (options_.tx_dma->CNDTR == 0) && (options_.rx_dma->CNDTR == 0);
    }

    // 结束 DMA 传输并清理通道状态
    void finish_dma_transfer() MOTEUS_CCM_ATTRIBUTE
    {
        auto *const spi = spi_.spi.handle.Instance; // SPI 接口或其配置

        while (!is_dma_finished())
            ;

        options_.rx_dma->CCR &= ~(DMA_CCR_EN);
        options_.tx_dma->CCR &= ~(DMA_CCR_EN);

        spi->CR1 &= ~(SPI_CR1_SPE);

        spi->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN);

        if (cs_) {
            cs_->set();
        }
    }

private:
    // 获取 SPI 发送请求
    // spi：SPI 接口或其配置
    static uint32_t GetSpiTxRequest(SPI_TypeDef *spi)
    {
        switch (u32(spi)) {
        case SPI_1:
            return DMA_REQUEST_SPI1_TX;
        case SPI_2:
            return DMA_REQUEST_SPI2_TX;
        case SPI_3:
            return DMA_REQUEST_SPI3_TX;
        }
        mbed_die();
    }

    // 获取 SPI 接收请求
    // spi：SPI 接口或其配置
    static uint32_t GetSpiRxRequest(SPI_TypeDef *spi)
    {
        switch (u32(spi)) {
        case SPI_1:
            return DMA_REQUEST_SPI1_RX;
        case SPI_2:
            return DMA_REQUEST_SPI2_RX;
        case SPI_3:
            return DMA_REQUEST_SPI3_RX;
        }
        mbed_die();
    }

    template <typename T>
    // 将地址转换为 DMA 寄存器所需的 32 位无符号整数
    // value：处理中的数值
    static uint32_t u32(T value)
    {
        return reinterpret_cast<uint32_t>(value);
    }

    // We don't use the mbed SPI class because we want to be invokable
    // from an ISR.
    spi_t spi_; // SPI 接口或其配置
    std::optional<Stm32DigitalOutput> cs_; // 片选
    const Options options_; // 保留供后续操作使用的选项
    DMAMUX_Channel_TypeDef *dmamux_rx_ = nullptr; // DMA 请求复用器接收
    DMAMUX_Channel_TypeDef *dmamux_tx_ = nullptr; // DMA 请求复用器发送
};

} // namespace moteus
