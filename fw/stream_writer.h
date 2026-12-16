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

#include "mjlib/base/assert.h"
#include "mjlib/micro/async_stream.h"
#include "mjlib/micro/async_types.h"

namespace moteus
{

/// Supports writing to a stream where the buffer passed to AsyncWrite
/// does not need to live past the call.  It does this through an
/// internal double buffer.
// Size：大小
// NumCallbacks：数量回调
template <size_t Size, size_t NumCallbacks = 14> class StreamWriter
{
public:
    // 初始化 StreamWriter 实例
    // stream：数据流
    StreamWriter(mjlib::micro::AsyncWriteStream *stream)
        : stream_(stream)
    {
    }

    // 异步写入
    // buffer：缓冲区
    // callback：操作完成或事件发生时调用的回调
    void AsyncWrite(const std::string_view &buffer, const mjlib::micro::ErrorCallback &callback)
    {
        // Verify we have sufficient room.
        MJ_ASSERT((current_offset_ + buffer.size()) <= Size);

        std::memcpy(&data_in_progress_->buffer[current_offset_], buffer.data(), buffer.size());
        current_offset_ += buffer.size();

        // 已登记回调
        const bool installed_callback = [&]() {
            // 回调持有者
            for (auto &cbk_holder : data_in_progress_->callbacks) {
                if (!cbk_holder) {
                    cbk_holder = callback;
                    return true;
                }
            }
            return false;
        }();
        MJ_ASSERT(installed_callback);

        MaybeStartWrite();
    }

private:
    // 检查发送条件，就绪时启动写操作
    void MaybeStartWrite()
    {
        if (write_outstanding_) {
            return;
        }
        if (current_offset_ == 0) {
            return;
        }

        // Swap our buffers and get ready to write.
        const size_t size_to_write = current_offset_; // 大小转为写入
        std::swap(data_in_progress_, data_writing_);
        current_offset_ = 0;

        write_outstanding_ = true;
        mjlib::micro::AsyncWrite(*stream_, std::string_view(data_writing_->buffer, size_to_write),
                                 std::bind(&StreamWriter::HandleWrite, this, std::placeholders::_1));
    }

    // 处理写入事件
    // ec：异步操作返回的错误码
    void HandleWrite(const mjlib::micro::error_code &ec)
    {
        write_outstanding_ = false;
        // 回调
        for (auto &cbk : data_writing_->callbacks) {
            if (!cbk) {
                continue;
            }
            auto copy = cbk; // 副本
            cbk = {};
            copy(ec);
        }

        MaybeStartWrite();
    }

    mjlib::micro::AsyncWriteStream *const stream_; // 数据流

    struct Data {
        char buffer[Size] = {}; // 缓冲区
        std::array<mjlib::micro::ErrorCallback, NumCallbacks> callbacks; // 回调
    };

    Data data1_; // 数据 1
    Data data2_; // 数据 2
    size_t current_offset_ = 0; // 当前偏移量

    Data *data_in_progress_ = &data1_; // 数据输入进行中
    Data *data_writing_ = &data2_; // 数据写入中

    bool write_outstanding_ = false; // 写入等待完成
};

} // namespace moteus
