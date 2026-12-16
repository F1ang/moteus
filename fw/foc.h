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

#include <algorithm>
#include <cmath>

#include "fw/math.h"

#ifdef TARGET_STM32G4
#include "stm32g4xx_ll_cordic.h"
#endif

namespace moteus
{

// A helper to cache the result of sin and cos on a given quantity.
struct SinCos {
    float s; // 角度的正弦值
    float c; // 角度的余弦值
};

class Cordic
{
public:
#ifdef TARGET_STM32G4
    // 初始化 Cordic 实例
    Cordic()
    {
        __HAL_RCC_CORDIC_CLK_ENABLE();
        LL_CORDIC_Config(CORDIC, LL_CORDIC_FUNCTION_COSINE, LL_CORDIC_PRECISION_5CYCLES, LL_CORDIC_SCALE_0, LL_CORDIC_NBWRITE_1, LL_CORDIC_NBREAD_2,
                         LL_CORDIC_INSIZE_32BITS, LL_CORDIC_OUTSIZE_32BITS);
    }

    // 返回给定定点角度的正弦和余弦
    // theta_q31：采用 Q31 定点格式表示的角度
    SinCos operator()(int32_t theta_q31) const
    {
        LL_CORDIC_WriteData(CORDIC, theta_q31);
        SinCos result; // 保存本次三角运算得到的正弦和余弦
        result.c = from_q31(LL_CORDIC_ReadData(CORDIC));
        result.s = from_q31(LL_CORDIC_ReadData(CORDIC));
        return result;
    };

    // 将 Q31 转回浮点数
    // val：数值
    static float from_q31(uint32_t val)
    {
        return static_cast<float>(static_cast<int32_t>(val)) * (1.0f / 2147483648.0f);
    }
#else
    // 初始化 Cordic 实例
    Cordic() {}

    // 返回给定定点角度的正弦和余弦
    // theta_q31：采用 Q31 定点格式表示的角度
    SinCos operator()(int32_t theta_q31) const
    {
        SinCos result; // 保存本次三角运算得到的正弦和余弦
        result.s = std::sin(static_cast<float>(theta_q31) * kPi * (1.0f / 2147483648.0f));
        result.c = std::cos(static_cast<float>(theta_q31) * kPi * (1.0f / 2147483648.0f));
        return result;
    }

    // 按弧度角计算正弦和余弦
    // theta：电角度
    SinCos radians(float theta) const
    {
        return (*this)(RadiansToQ31(theta));
    }
#endif
};

struct DqTransform { // 直接从 abc 转到 dq
    // 将三相量转换为同步旋转坐标系的 d、q 轴分量
    // sc：当前电角度的正弦与余弦
    // a：A 相分量
    // b：B 相分量
    // c：C 相分量
    DqTransform(const SinCos &sc, float a, float b, float c)
        : d((2.0f / 3.0f) * (a * sc.c + (kSqrt3_4 * sc.s - 0.5f * sc.c) * b + (-kSqrt3_4 * sc.s - 0.5f * sc.c) * c))
        , q((2.0f / 3.0f) * (-sc.s * a - (-kSqrt3_4 * sc.c - 0.5f * sc.s) * b - (kSqrt3_4 * sc.c - 0.5f * sc.s) * c))
    {
    }

    const float d; // 旋转坐标系中的直轴分量
    const float q; // 旋转坐标系中的交轴分量
};

struct InverseDqTransform {
    // 将同步旋转坐标系的分量还原为三相量
    // sc：当前电角度的正弦与余弦
    // d：旋转坐标系中的直轴分量
    // q：旋转坐标系中的交轴分量
    InverseDqTransform(const SinCos &sc, float d, float q)
        : a(sc.c * d - sc.s * q)
        , b((kSqrt3_4 * sc.s - 0.5f * sc.c) * d - (-kSqrt3_4 * sc.c - 0.5f * sc.s) * q)
        , c((-kSqrt3_4 * sc.s - 0.5f * sc.c) * d - (kSqrt3_4 * sc.c - 0.5f * sc.s) * q)
    {
    }

    const float a; // A 相分量
    const float b; // B 相分量
    const float c; // C 相分量
};

struct ClarkTransform {
    // 将三相量转换到静止的双轴坐标系
    // a：A 相分量
    // b：B 相分量
    // c：C 相分量
    ClarkTransform(float a, float b, float c)
        : x((2.0f * a - b - c) * (1.0f / 3.0f))
        , y((b - c) * (1.0f / kSqrt3))
    {
    }

    const float x; // 静止坐标系的第一轴分量
    const float y; // 静止坐标系的第二轴分量
};

struct InverseClarkTransform {
    // 将静止双轴坐标系分量还原为三相量
    // x：静止坐标系的第一轴分量
    // y：静止坐标系的第二轴分量
    InverseClarkTransform(float x, float y)
        : a(x)
        , b((-x + kSqrt3 * y) / 2.0f)
        , c((-x - kSqrt3 * y) / 2.0f)
    {
    }

    const float a; // A 相分量
    const float b; // B 相分量
    const float c; // C 相分量
};

struct ParkTransform {
    // 将静止坐标系分量投影到转子同步旋转的 d、q 轴
    // sc：当前电角度的正弦与余弦
    // x：静止坐标系的第一轴分量
    // y：静止坐标系的第二轴分量
    ParkTransform(const SinCos &sc, float x, float y)
        : d(sc.c * x + sc.s * y)
        , q(sc.c * y - sc.s * x)
    {
    }

    const float d; // 旋转坐标系中的直轴分量
    const float q; // 旋转坐标系中的交轴分量
};

struct InverseParkTransform {
    // 将 d、q 轴分量还原到静止坐标系
    // sc：当前电角度的正弦与余弦
    // d：旋转坐标系中的直轴分量
    // q：旋转坐标系中的交轴分量
    InverseParkTransform(const SinCos &sc, float d, float q)
        : x(sc.c * d - sc.s * q)
        , y(sc.c * q + sc.s * d)
    {
    }

    const float x; // 静止坐标系的第一轴分量
    const float y; // 静止坐标系的第二轴分量
};

} // namespace moteus
