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

#include "fw/uuid.h"

namespace moteus
{

// 一次性可编程存储区内的设备标识数据
const uint8_t *const g_otp_uuid = reinterpret_cast<const uint8_t *>(0x1fff7000);

// Uuid 的处理操作
// config：本模块使用的配置
Uuid::Uuid(mjlib::micro::PersistentConfig &config)
{
    config.Register("uuid", &data_, [this]() { this->Update(); });

    Update();
}

// 返回设备的唯一标识
const uint8_t *Uuid::uuid() const
{
    return &data_.uuid[0];
}

// 更新 uuid 的运行状态
void Uuid::Update()
{
    // If any of the UUID bytes are non- 0xff, then just force our UUID
    // to be that from OTP.
    // 出厂写入的设备标识是否有效
    const bool otp_uuid_valid = [&]() {
        // 遍历 data_.uuid 的元素索引
        for (size_t i = 0; i < data_.uuid.size(); i++) {
            if (g_otp_uuid[i] != 0xff) {
                return true;
            }
        }
        return false;
    }();

    if (!otp_uuid_valid) {
        return;
    }

    // 遍历 data_.uuid 的元素索引
    for (size_t i = 0; i < data_.uuid.size(); i++) {
        data_.uuid[i] = g_otp_uuid[i];
    }
}

} // namespace moteus
