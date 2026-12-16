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
#include <cstdint>

#include "mjlib/base/visitor.h"

namespace moteus
{

// Git 仓库
//    │
//    ├── Git Commit Hash
//    ├── Git Dirty 状态
//    └── Git 时间戳
//    │
//    ▼
// 构建系统（例如脚本 / CMake）
//    │
//    ▼
// 生成版本信息变量
//    │
//    ├── kGitHash[41]
//    ├── kGitDirty[10]
//    └── kGitTimestamp
//    │
//    ▼
// GitInfo::GitInfo()
//    │
//    ├── 字符串 Hash → 20 字节数组
//    ├── Dirty 字符串 → bool
//    └── 时间戳 → uint64_t
//    │
//    ▼
// GitInfo::Serialize()
//    │
//    ▼
// 固件版本查询 / 通信传输 / 调试

struct GitInfo {
    GitInfo(); // 保存 Git 版本信息

    std::array<uint8_t, 20> hash = {{}}; // 固定长度数组，保存 Git Commit Hash
    bool dirty = false; // 表示 Git 工作区是否存在未提交的修改
    uint64_t timestamp = 0; // 保存时间戳

    template <typename Archive>
    // a：逐项访问字段的归档器
    void Serialize(Archive *a)
    { // 将版本信息序列化，便于存储或通信
        a->Visit(MJ_NVP(hash));
        a->Visit(MJ_NVP(dirty));
        a->Visit(MJ_NVP(timestamp));
    }
};

extern char kGitHash[41]; // 构建所对应的 Git 提交哈希
extern char kGitDirty[10]; // 构建时记录的工作树修改状态
extern uint64_t kGitTimestamp; // 构建系统提供的时间戳

} // namespace moteus
