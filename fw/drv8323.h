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

#include "PinNames.h"

#include "mjlib/base/visitor.h"

#include "mjlib/micro/persistent_config.h"
#include "mjlib/micro/pool_ptr.h"
#include "mjlib/micro/telemetry_manager.h"

#include "fw/ccm.h"
#include "fw/measured_hw_rev.h"
#include "fw/millisecond_timer.h"
#include "fw/motor_driver.h"
#include "fw/moteus_hw.h"
#include "fw/stm32_digital_output.h"

namespace moteus
{

// Determine the current-shunt amplifier settling time.  This is
// gain-dependent because the amp's closed-loop bandwidth scales
// inversely with gain.  The DRV8323/DRV8353 datasheet §7.5 (CSA,
// t_SET, V_O_step = 0.5 V) gives:
//
//     gain (V/V) | datasheet t_SET (0.5 V step)
//          5     |   250 ns
//         10     |   500 ns
//         20     |  1000 ns
//         40     |  2000 ns
//
// The 0.5 V test condition is ~3× smaller than what the amp actually
// sees in this application: the PWM ripple at the shunt is V_bus / (4
// × L × f_pwm) × R_shunt × G, which for a typical 24 V / 30 µH / 30
// kHz / 5 mΩ / 20 V/V combination is ~0.7 V — and worst-case
// high-current transients can push that several times higher.
// Empirically, with G=20 we needed ≥1.5 µs (a 500ns margin over the
// datasheet) to suppress the residual q_A bursts that remain after
// the limiter is switched to proportional clipping; below that the
// loop visibly hunts at the rail boundary.  We extend the same 500ns
// margin to the other gains as well.
//
// This is combined with kIsrSampleTime via std::max at the call site
// to produce the value that RateConfig bakes into min_pwm/max_pwm.
// csa_gain：电流检测放大器增益
constexpr float CsaSettlingTime(int csa_gain)
{ // 电流采样放大器建立时间TR
    switch (csa_gain) {
    case 5:
        return 0.75e-6f; // datasheet + 500ns
    case 10:
        return 1.00e-6f; // datasheet + 500ns
    case 20:
        return 1.50e-6f; // datasheet + 500ns
    case 40:
        return 2.50e-6f; // datasheet + 500ns
    }
    // Conservative fallback — covers any unrecognized csa_gain.
    return 3.00e-6f;
}

class Drv8323 : public MotorDriver
{
public:
    struct Options { // 引脚配置
        PinName mosi = NC; // SPI 主发从收引脚
        PinName miso = NC; // SPI 主收从发引脚
        PinName sck = NC; // SPI 时钟引脚
        PinName cs = NC; // SPI 片选引脚

        PinName enable = NC; // 驱动使能引脚
        PinName fault = NC; // 故障指示引脚
        PinName hiz = NC; // 高阻控制引脚
    };

    // 初始化 Drv8323 实例
    // persistent_config：负责注册和保存持久化参数
    // telemetry_manager：注册可供上位机读取的遥测数据
    // timer：提供时基的定时器
    Drv8323(mjlib::micro::Pool *, mjlib::micro::PersistentConfig *persistent_config, mjlib::micro::TelemetryManager *telemetry_manager,
            MillisecondTimer *timer, const Options &);
    // 结束 Drv8323 实例的生命周期
    ~Drv8323();

    // Turn on or off the driver.  When turning it on, all SPI
    // parameters are set from configuration and in this case it may not
    // be invoked from an interrupt context.
    //
    // Return true for success, false for failure.
    // 启动功率驱动器的使能或禁用序列
    EnableResult StartEnable(bool) override;

    // 启用输出功率级
    void PowerOn() override MOTEUS_CCM_ATTRIBUTE;
    // 关闭输出功率级
    void PowerOff() override MOTEUS_CCM_ATTRIBUTE;

    // 故障
    bool fault() override MOTEUS_CCM_ATTRIBUTE;

    // 执行每毫秒调度一次的维护工作
    void PollMillisecond();

    // The maximum voltage that can be observed at the sense resistor
    // while remaining within the range of the device (and its
    // configured gains).
    float max_sense_V() override; // 电阻电压范围

    // The current configured sense amplifier gain.
    float i_gain() override; // CSA 增益

    // The CSA settling time at the configured gain.
    float csa_settling_time() override; // CSA 建立时间

    // The physical gate drive currents currently configured.
    // 返回配置的栅极驱动拉、灌电流
    GateDriveCurrents gate_drive() override;

    // 设置配置更新回调
    void SetConfigUpdateCallback(mjlib::base::inplace_function<void()>) override;

    struct Status {
        // Fault Status Register 1
        bool fault = false; // 故障
        // 漏源电压监测触发的过流故障
        bool vds_ocp = false; // VDS monitor overcurrent fault
        // 栅极驱动故障标志
        bool gdf = false; // gate drive fault
        // 欠压锁定故障标志
        bool uvlo = false; // undervoltage lockout fault
        // 过温关断标志
        bool otsd = false; // overtemperature shutdown
        // A 相高侧功率管的漏源电压过流故障标志
        bool vds_ha = false; // vds overcurrent fault on A high
        // A 相低侧功率管的漏源电压过流故障标志
        bool vds_la = false; // vds overcurrent fault on A low
        // B 相高侧功率管的漏源电压过流故障标志
        bool vds_hb = false; // vds overcurrent fault on B high
        // B 相低侧功率管的漏源电压过流故障标志
        bool vds_lb = false; // vds overcurrent fault on B low
        // C 相高侧功率管的漏源电压过流故障标志
        bool vds_hc = false; // vds overcurrent fault on C high
        // C 相低侧功率管的漏源电压过流故障标志
        bool vds_lc = false; // vds overcurrent fault on C low

        uint16_t fsr1 = 0; // 第一个故障状态寄存器的原始读数

        // Fault Status Register 2
        // A 相电流检测放大器的过流标志
        bool sa_oc = false; // overcurrent on phase A sense amp
        // B 相电流检测放大器的过流标志
        bool sb_oc = false; // overcurrent on phase B sense amp
        // C 相电流检测放大器的过流标志
        bool sc_oc = false; // overcurrent on phase C sense amp
        // 过温预警标志
        bool otw = false; // overtemperature warning
        // 电荷泵欠压故障标志
        bool cpuv = false; // charge pump undervoltage fault
        // A 相高侧功率管的栅极驱动故障标志
        bool vgs_ha = false; // gate drive fault on A high
        // A 相低侧功率管的栅极驱动故障标志
        bool vgs_la = false; // gate drive fault on A low
        // B 相高侧功率管的栅极驱动故障标志
        bool vgs_hb = false; // gate drive fault on B high
        // B 相低侧功率管的栅极驱动故障标志
        bool vgs_lb = false; // gate drive fault on B low
        // C 相高侧功率管的栅极驱动故障标志
        bool vgs_hc = false; // gate drive fault on C high
        // C 相低侧功率管的栅极驱动故障标志
        bool vgs_lc = false; // gate drive fault on C low

        uint16_t fsr2 = 0; // 第二个故障状态寄存器的原始读数

        // Whether a fault was signaled over the hard-line.
        bool fault_line = false; // 独立故障引脚是否报告异常

        // Whether the motors are powered.
        bool power = false; // 功率

        // Whether the enable line is powered.
        bool enabled = false; // 已启用

        // Bitmask of configuration registers which could not be set.
        uint8_t fault_config = 0; // 配置寄存器写入校验失败的位图

        uint16_t config_count = 0; // 配置计数
        uint16_t status_count = 0; // 状态计数

        template <typename Archive>
        // a：逐项访问字段的归档器
        void Serialize(Archive *a)
        { // 数据可以通过 moteus 的遥测机制输出
            a->Visit(MJ_NVP(fault));
            a->Visit(MJ_NVP(vds_ocp));
            a->Visit(MJ_NVP(gdf));
            a->Visit(MJ_NVP(uvlo));
            a->Visit(MJ_NVP(otsd));
            a->Visit(MJ_NVP(vds_ha));
            a->Visit(MJ_NVP(vds_la));
            a->Visit(MJ_NVP(vds_hb));
            a->Visit(MJ_NVP(vds_lb));
            a->Visit(MJ_NVP(vds_hc));
            a->Visit(MJ_NVP(vds_lc));

            a->Visit(MJ_NVP(fsr1));

            a->Visit(MJ_NVP(sa_oc));
            a->Visit(MJ_NVP(sb_oc));
            a->Visit(MJ_NVP(sc_oc));
            a->Visit(MJ_NVP(otw));
            a->Visit(MJ_NVP(cpuv));
            a->Visit(MJ_NVP(vgs_ha));
            a->Visit(MJ_NVP(vgs_la));
            a->Visit(MJ_NVP(vgs_hb));
            a->Visit(MJ_NVP(vgs_lb));
            a->Visit(MJ_NVP(vgs_hc));
            a->Visit(MJ_NVP(vgs_lc));

            a->Visit(MJ_NVP(fsr2));

            a->Visit(MJ_NVP(fault_line));
            a->Visit(MJ_NVP(power));
            a->Visit(MJ_NVP(enabled));

            a->Visit(MJ_NVP(fault_config));
            a->Visit(MJ_NVP(config_count));
            a->Visit(MJ_NVP(status_count));
        }
    };

    // 供调用方读取或更新的运行状态
    const Status *status() const;

    // DRV8323 的工作模式配置
    enum PwmMode { k6x = 0x0, k3x = 0x1, k1x = 0x2, kIndependent = 0x3, kNumPwmModes = 4 };

    // 过流保护
    enum OcpMode {
        kLatchedFault,
        kAutomaticRetry,
        kReportNoAction,
        kIgnored,
        kNumOcpModes,
    };

    // The default values here will be assigned with PersistentConfig is
    // instructed to reset to defaults, so they should be appropriate
    // for the application.
    struct Config {
        // Driver Control Register
        // 是否屏蔽电荷泵欠压故障
        bool dis_cpuv = false; // Charge pump UVLO fault is disabled
        // 是否屏蔽栅极驱动故障
        bool dis_gdf = false; // Gate drive fault is disabled
        // 是否通过 nFAULT 引脚报告过温预警
        bool otw_rep = false; // OTW is reported on nFAULT

        PwmMode pwm_mode = PwmMode::k3x; // PWM 模式

        bool pwm_1x_asynchronous = false; // PWM1x 异步
        bool pwm_1x_dir = false; // PWM1x 方向

        // Gate Drive HS Register

        // hw rev 7 boards use a drv8353, which is sensitive to damage
        // ringing on the gate drives.  This version requires lower gate
        // drive strength to avoid damage.  hw rev 8 boards have a better
        // layout and an additional gate drive resistor which allows them
        // to go higher.
        // 上桥臂栅极驱动上拉电流
        uint16_t idrivep_hs_ma = g_measured_hw_family == 0   ? ((g_measured_hw_rev <= 6)   ? 370
                                                                : (g_measured_hw_rev <= 7) ? 50
                                                                                           : 100)
                                 : g_measured_hw_family == 1 ? 150
                                 : g_measured_hw_family == 2 ? 60
                                 : g_measured_hw_family == 3 ? 300
                                 : g_measured_hw_family == 4 ? 50
                                                             : invalid_int();

        // 上桥臂栅极驱动下拉电流
        uint16_t idriven_hs_ma = g_measured_hw_family == 0   ? ((g_measured_hw_rev <= 6)   ? 740
                                                                : (g_measured_hw_rev <= 7) ? 100
                                                                                           : 200)
                                 : g_measured_hw_family == 1 ? 200
                                 : g_measured_hw_family == 2 ? 20
                                 : g_measured_hw_family == 3 ? 200
                                 : g_measured_hw_family == 4 ? 100
                                                             : invalid_int();

        // Gate Drive LS Register
        // 是否使用逐周期的过流响应
        bool cbc = true; // Cycle-by cycle operation.
        // 栅极峰值驱动电流持续的纳秒数
        uint16_t tdrive_ns = 1000; // peak gate-current drive time
        // 低侧栅极驱动的拉电流，单位为毫安
        uint16_t idrivep_ls_ma = g_measured_hw_family == 0   ? ((g_measured_hw_rev <= 6)   ? 370
                                                                : (g_measured_hw_rev <= 7) ? 50
                                                                                           : 100)
                                 : g_measured_hw_family == 1 ? 150
                                 : g_measured_hw_family == 2 ? 60
                                 : g_measured_hw_family == 3 ? 850
                                 : g_measured_hw_family == 4 ? 50
                                                             : invalid_int();
        // 低侧栅极驱动的灌电流，单位为毫安
        uint16_t idriven_ls_ma = g_measured_hw_family == 0   ? ((g_measured_hw_rev <= 6)   ? 740
                                                                : (g_measured_hw_rev <= 7) ? 200
                                                                                           : 600)
                                 : g_measured_hw_family == 1 ? 100
                                 : g_measured_hw_family == 2 ? 20
                                 : g_measured_hw_family == 3 ? 1200
                                 : g_measured_hw_family == 4 ? 300
                                                             : invalid_int();

        // OCP Control Register
        // 过流保护及死区配置
        bool tretry = false; // false = 4ms, true = 50us
        // 上下桥臂切换时插入的死区时间，单位为纳秒
        uint16_t dead_time_ns = g_measured_hw_family == 0   ? ((g_measured_hw_rev <= 6)   ? 50
                                                               : (g_measured_hw_rev <= 7) ? 200
                                                                                          : 50)
                                : g_measured_hw_family == 1 ? 50
                                : g_measured_hw_family == 2 ? 50
                                : g_measured_hw_family == 3 ? 50
                                : g_measured_hw_family == 4 ? 50
                                                            : invalid_int();
        OcpMode ocp_mode = OcpMode::kLatchedFault; // 过流保护模式
        uint8_t ocp_deg_us = 4; // 过流检测消抖/滤波时间

        // hw rev 6 boards and later use a FET with roughly double the
        // Rdson.  We set a threshold that will trip only if we get well
        // over the rated 100A limit.
        // 漏源电压过流检测阈值
        uint16_t vds_lvl_mv = g_measured_hw_family == 0   ? ((g_measured_hw_rev <= 5)   ? 260
                                                             : (g_measured_hw_rev <= 7) ? 450
                                                                                        : 700)
                              : g_measured_hw_family == 1 ? 700
                              : g_measured_hw_family == 2 ? 940
                              : g_measured_hw_family == 3 ? 700
                              : g_measured_hw_family == 4 ? 700
                                                          : invalid_int();

        // CSA Control Register
        bool csa_fet = false; // csaMOS 管
        // vref 分频
        bool vref_div = true; // reference voltage is VREF / 2 (bi-directional)
        // 低侧参考
        bool ls_ref = false; // false = OCP for low side is measured SHx to SPx
                             // true = OCP is measured SHx to SNx
        // 电流检测放大器增益
        uint8_t csa_gain = 20; // 5, 10, 20, 40 are options
        // 禁用 sen
        bool dis_sen = false; // if true, disable sense overcurrent fault

        // 电流采样放大器的过流检测阈值，单位为毫伏
        uint16_t sen_lvl_mv = 500; // OCP level, (250, 500, 750, 1000)

        template <typename Archive>
        // 配置接口修改驱动参数
        // a：逐项访问字段的归档器
        void Serialize(Archive *a)
        {
            a->Visit(MJ_NVP(dis_cpuv));
            a->Visit(MJ_NVP(dis_gdf));
            a->Visit(MJ_NVP(otw_rep));
            a->Visit(MJ_NVP(pwm_mode));
            a->Visit(MJ_NVP(pwm_1x_asynchronous));
            a->Visit(MJ_NVP(pwm_1x_dir));

            a->Visit(MJ_NVP(idrivep_hs_ma));
            a->Visit(MJ_NVP(idriven_hs_ma));

            a->Visit(MJ_NVP(cbc));
            a->Visit(MJ_NVP(tdrive_ns));
            a->Visit(MJ_NVP(idrivep_ls_ma));
            a->Visit(MJ_NVP(idriven_ls_ma));

            a->Visit(MJ_NVP(tretry));
            a->Visit(MJ_NVP(dead_time_ns));
            a->Visit(MJ_NVP(ocp_mode));
            a->Visit(MJ_NVP(ocp_deg_us));
            a->Visit(MJ_NVP(vds_lvl_mv));

            a->Visit(MJ_NVP(csa_fet));
            a->Visit(MJ_NVP(vref_div));
            a->Visit(MJ_NVP(ls_ref));
            a->Visit(MJ_NVP(csa_gain));
            a->Visit(MJ_NVP(dis_sen));
            a->Visit(MJ_NVP(sen_lvl_mv));
        }

        // 无效整数
        static int invalid_int()
        {
            MJ_ASSERT(false);
            return 0;
        }
    };

private:
    class Impl;
    mjlib::micro::PoolPtr<Impl> impl_; // 封装模块实现及其运行状态

    Stm32DigitalOutput hiz_; // 高阻
};

} // namespace moteus

namespace mjlib
{
namespace base
{

template <> struct IsEnum<moteus::Drv8323::PwmMode> {
    static constexpr bool value = true; // 标记该类型满足当前编译期特征

    using P = moteus::Drv8323::PwmMode;
    // 映射
    static constexpr std::array<std::pair<P, const char *>, static_cast<int>(P::kNumPwmModes)> map()
    {
        return {{
            {P::k6x, "6x"},
            {P::k3x, "3x"},
            {P::k1x, "1x"},
            {P::kIndependent, "independent"},
        }};
    }
};

template <> struct IsEnum<moteus::Drv8323::OcpMode> {
    static constexpr bool value = true; // 标记该类型满足当前编译期特征

    using O = moteus::Drv8323::OcpMode;
    // 映射
    static constexpr std::array<std::pair<O, const char *>, static_cast<int>(O::kNumOcpModes)> map()
    {
        return {{
            {O::kLatchedFault, "latched_fault"},
            {O::kAutomaticRetry, "automatic_retry"},
            {O::kReportNoAction, "report_no_action"},
            {O::kIgnored, "ignored"},
        }};
    }
};

} // namespace base
} // namespace mjlib
