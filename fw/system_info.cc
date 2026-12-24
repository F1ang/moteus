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

#include "fw/system_info.h"

#include "mbed.h"

#include "mjlib/base/inplace_function.h"
#include "mjlib/base/visitor.h"

#include "mjlib/micro/telemetry_manager.h"

namespace moteus
{

volatile uint32_t SystemInfo::idle_count = 0; // 空闲计数

namespace
{
// 系统运行时间	ms_count	运行时间监控
// 内存资源	pool_size	内存池规模
// 内存资源	pool_available	可用资源监控
// CPU 状态	idle_rate	空闲程度监控
// 系统错误	mem_error	Flash 编程错误累计
struct SystemInfoData {
    uint32_t pool_size = 0; // 内存池大小
    uint32_t pool_available = 0; // 内存池可用

    uint32_t idle_rate = 0; // 空闲速率
    uint32_t can_reset_count = 0; // CAN 复位计数

    // We deliberately start this counter near to int32 overflow so that
    // any applications that use it will likely have to handle it
    // properly.
    uint32_t ms_count = (1ull << 31) - 300000; // 毫秒计数

    uint32_t mem_error = 0; // 内存误差

    template <typename Archive>
    // 通过归档器 a 逐项访问可序列化的字段
    void Serialize(Archive *a)
    {
        a->Visit(MJ_NVP(pool_size));
        a->Visit(MJ_NVP(pool_available));
        a->Visit(MJ_NVP(idle_rate));
        a->Visit(MJ_NVP(can_reset_count));
        a->Visit(MJ_NVP(ms_count));
        a->Visit(MJ_NVP(mem_error));
    }
};
} // namespace

class SystemInfo::Impl
{
public:
    // 初始化 Impl 实例
    // pool：为长生命周期对象分配存储的内存池
    // telemetry：遥测
    Impl(mjlib::micro::Pool &pool, mjlib::micro::TelemetryManager &telemetry)
        : pool_(pool)
    {
        data_updater_ = telemetry.Register("system_info", &data_);
    }

    // 执行每毫秒调度一次的维护工作
    void PollMillsecond()
    {
        data_.ms_count++;
        ms_count_++;
        if (ms_count_ >= 10) {
            ms_count_ = 0;
        } else {
            return;
        }

        data_.pool_size = pool_.size();
        data_.pool_available = pool_.available();

        const auto this_idle_count = idle_count; // 当前空闲计数
        data_.idle_rate = this_idle_count - last_idle_count_;
        last_idle_count_ = this_idle_count;

        if (FLASH->SR & FLASH_SR_PGSERR_Msk) {
            data_.mem_error++;
            FLASH->SR |= FLASH_SR_PGSERR_Msk;
        }

        data_updater_();
    }

    // 设置 CAN 复位计数
    // value：处理中的数值
    void SetCanResetCount(uint32_t value)
    {
        data_.can_reset_count = value;
    }

    mjlib::micro::Pool &pool_; // 用于分配对象的内存池

    uint8_t ms_count_ = 0; // 毫秒计数
    uint32_t last_idle_count_ = 0; // 最近一次的空闲计数
    SystemInfoData data_; // 数据
    mjlib::base::inplace_function<void()> data_updater_; // 更新系统遥测数据
};

// 系统信息
// pool：为长生命周期对象分配存储的内存池
// telemetry：遥测
SystemInfo::SystemInfo(mjlib::micro::Pool &pool, mjlib::micro::TelemetryManager &telemetry)
    : impl_(&pool, pool, telemetry)
{
}

// 结束 SystemInfo 实例的生命周期
SystemInfo::~SystemInfo() {}

// 执行每毫秒调度一次的维护工作
void SystemInfo::PollMillisecond()
{
    impl_->PollMillsecond();
}

// 设置 CAN 复位计数
// value：处理中的数值
void SystemInfo::SetCanResetCount(uint32_t value)
{
    impl_->SetCanResetCount(value);
}

// 返回毫秒计数器
uint32_t SystemInfo::millisecond_counter() const
{
    return impl_->data_.ms_count;
}

} // namespace moteus
