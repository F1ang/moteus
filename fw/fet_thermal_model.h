// Copyright 2026 mjbots Robotic Systems, LLC.  info@mjbots.com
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
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "mjlib/base/visitor.h"

#include "fw/math.h"

namespace moteus {

/* ---------------- 防止 MOSFET 过热，提前进行电机功率降额（Derating），避免功率管损坏 --------------- */

// (1)获取电机运行参数：三相电流、PWM 占空比、母线电压、PWM 频率、Gate 驱动电流。
// (2)计算六个 MOSFET 的 Rds(on)：根据当前结温修正导通电阻。
// (3)计算六个 MOSFET 的损耗：导通损耗、开关损耗、死区体二极管损耗。
// (4)更新热 RC 网络：计算结温、焊盘、热敏电阻铜箔、PCB 和环境之间的热传递。
// (5)估算六个 MOSFET 的结温：选择更保守的热模型结果。
// (6)计算最高结温：max_junction_C
// (7)计算降额比例：junction_derate_fraction
// (8)输出遥测数据：FetThermalStatus

/// The physical gate drive currents currently configured in the gate
/// driver, in amperes.
// Gate 驱动电流越大，MOSFET 通常切换得越快，电压和电流重叠的时间越短=>开关损耗与这个时间有关
struct GateDriveCurrents { // 栅极驱动电流
  float hs_source_A = 0.0f; // h充电电流
  float hs_sink_A = 0.0f; // h放电电流
  float ls_source_A = 0.0f; // l充电电流
  float ls_sink_A = 0.0f; // l放电电流
};

/// Per-board constants for the FET junction temperature estimator.
/// The silicon and package constants come from the FET datasheet.
/// The rest depend on board layout and are measured with a thermal
/// camera on each board design.
///
/// The model is the whole board, as rises over ambient: each of the 6
/// FETs has a junction node above a pad node (the copper under the
/// package), the pads conduct to each other, to ambient, and to the
/// copper at the thermistor, which conducts to ambient and to the bulk
/// of the board, and the thermistor reads that copper through a first
/// order lag:
///
///   L_i --> [junction i] --r_junction_pad_i--> [pad i]
///   c_j_i dJ_i/dt = L_i - q_i
///   c_pad dP_i/dt = q_i - g_amb_i P_i - g_th_i (P_i - T)
///                   - sum_j g_ij (P_i - P_j)
///   C_T dT/dt = sum_i g_th_i (P_i - T) - g_tb (T - B) - g_ta T
///   C_B dB/dt = g_tb (T - B) - g_ba B
///   lag dS/dt = T - S
///
/// where L_i is FET i's loss, q_i = (J_i - P_i) / r_junction_pad_i is
/// the heat its junction passes to its pad, and the junction's heat
/// capacity c_j_i is tau_junction_pad_i / r_junction_pad_i.
///
/// Each junction's estimate is the measured thermistor plus its
/// modeled rise over the modeled thermistor reading, J_i - S, which
/// does not depend on ambient, and never less than the thermistor.
/// The modeled rise can be negative, for a FET that sheds its heat to
/// ambient while its neighbours heat the thermistor, and for a minute
/// or so after the hot start below, while the heat leaving the pads
/// keeps the modeled reading above the cooling junctions.  Reading
/// the thermistor instead only errs high.
///
/// Optionally the board is run a second time with a heat spreader H on
/// its pads,
///
///   c_pad dP_i/dt = ... - g_ps (P_i - H)
///   C_H dH/dt = sum_i g_ps (P_i - H) - g_ha H
///
/// and each junction's estimate is the hotter of the two.  A board
/// without a spreader and one with a strong spreader are each worst
/// for different coolings and loads: the bare board when the pads
/// cannot shed their heat, the spreader when it carries heat from the
/// loaded FETs to the thermistor's far end.  Neither alone covers both
/// without reading far above the board.
///
/// The constants are fitted so that, for every cooling the fixture
/// measured and for simulated fans and heat spreaders on the FETs, the
/// estimate reads at or above the board in steady state and in its
/// response to a step of loss, and in closed loop with the default
/// derating keeps the true junction 10C or more below the FETs'
/// absolute maximum (see the mfg-moteus fixture tools).
///
/// The model starts hot: with nothing known of the FETs' state at
/// power up, every junction and pad starts at the start of derating,
/// and relaxes from there.  An estimate started at the thermistor
/// would let a board restarted while hot take a full cold board's
/// heating on top of hot FETs.  Since the estimate reads close to the
/// board, a board power cycled while driving its FETs into derating
/// can still restart with them hotter than that, which is accepted as
/// rare.  With Inputs::hot_start false, it instead starts with every
/// junction and pad at the thermistor's reading.
///
/// The 6 FETs are indexed as [channel * 2 + (0 = high side, 1 = low
/// side)], where "channel" is the physical current sense / PWM channel
/// number, 0-2.
///
/// If any field is invalid the model reports itself as not enabled
/// and produces no estimate; every board is expected to provide a
/// complete set.
struct FetThermalParams {
  // 数值无效或尚未初始化时使用的浮点标记。
  static constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

  // Incremented whenever the loss or thermal network model changes,
  // so that tools reading recorded telemetry can tell which model
  // produced it.
  uint8_t model_version = 12;  // 模型版本。

  // Silicon.
  float rds_on_25C_ohm = kNaN; // MOSFET 的导通电阻
  // Fractional increase in Rds(on) per degree C above 25C.
  float rds_on_tempco_per_C = 0.0f; // 导通电阻随温度变化的比例系数
  // Gate switch charge, Qsw = Qgs2 + Qgd, in coulombs.  The
  // voltage/current overlap time during a hard switching edge is
  // approximated as Qsw divided by the gate drive current.
  float gate_switch_charge_coulomb = kNaN; // MOSFET 的开关C

  // Junction to the pad node, per FET.  At its simplest this is the
  // datasheet Rth(ch-c) plus the solder joint, with the time constant
  // from the transient thermal impedance curve.  Measured on a board,
  // it also takes in the fast spreading into the copper right under
  // the package, which heats in a fraction of a second and differs
  // between FETs whose drain pad is on a large copper pour (high side,
  // on the bus) and on a small one (low side, the phase node).  Too
  // slow a time constant here is what lets a short, heavy pulse run
  // the silicon far ahead of the estimate.
  std::array<float, 6> r_junction_pad_C_per_W = { // FET 结温与 PCB 铜箔的热阻
    kNaN, kNaN, kNaN, kNaN, kNaN, kNaN };
  std::array<float, 6> tau_junction_pad_s = { // FET 结温与 PCB 铜箔的热时间常数
    kNaN, kNaN, kNaN, kNaN, kNaN, kNaN };

  // Each pad's conductance to the copper at the thermistor.  Dominated
  // by board layout; measured.  Zero for a pad that only reaches it
  // through its neighbours.
  std::array<float, 6> g_pad_thermistor_W_per_K = { // FET PCB 铜箔与热敏电阻的热导率
    kNaN, kNaN, kNaN, kNaN, kNaN, kNaN };
  // Each pad's conductance to ambient, in still air.
  std::array<float, 6> g_pad_ambient_W_per_K = { // FET PCB 铜箔与空气的热导率
    kNaN, kNaN, kNaN, kNaN, kNaN, kNaN };
  // Heat capacity of the pad node, the same for every FET.
  float c_pad_J_per_K = kNaN;  // 焊盘的热容量（焦耳/开尔文）。

  // The copper at the thermistor and the bulk of the board: their heat
  // capacities, the conductance between them and each one's to
  // ambient, and the lag of the thermistor reading behind its copper.
  float c_thermistor_J_per_K = kNaN; // 热敏电阻的热容量
  float c_board_J_per_K = kNaN; // 板的热容量
  float g_thermistor_board_W_per_K = kNaN; // 热敏电阻与 PCB 板的热导率
  float g_thermistor_ambient_W_per_K = kNaN; // 热敏电阻与空气的热导率
  float g_board_ambient_W_per_K = kNaN; // PCB 板与空气的热导率
  float thermistor_lag_s = kNaN; // 热敏电阻的热滞后时间常数

  // The heat spreader on the pads: each pad's conductance to it, its
  // conductance to ambient, and its heat capacity.  A conductance of
  // zero means the board is only run without one.
  float g_pad_spreader_W_per_K = 0.0f; // FET PCB 铜箔与散热器的热导率
  float g_spreader_ambient_W_per_K = 0.0f; // 散热器与空气的热导率
  float c_spreader_J_per_K = 0.0f; // 散热器的热容量

  // Calibration multiplier on the switching loss estimate.  The
  // Qsw / I_gate approximation is only good to a factor of ~1.5, but
  // the ratio between gate drive settings is much better than that.
  float switching_loss_scale = 1.0f; // 栅极开关损耗校准系数

  // The rest of the switching loss, as energies per PWM cycle, all
  // measured on the fixture and zero when not:
  //
  //  * In the FET that hard switches, energies that do not depend on
  //    the gate drive: switching_energy_J_per_V_A * bus_V * |i| (an
  //    overlap that the gate current does not set) and
  //    switching_energy_J_per_A2 * i^2 (stray inductance, a current
  //    dependent switching time).
  //  * In the other FET of the leg, its body diode conducting through
  //    the dead time at both edges: 2 * deadtime_diode_V_s * |i|, the
  //    diode's forward drop times the dead time.  It does not depend
  //    on the bus voltage, so it shows against the PWM rate.
  //  * Per leg, whatever the current, shared equally by its two FETs:
  //    switching_energy_J + switching_energy_J_per_V * bus_V (output
  //    capacitance and gate charge).
  float switching_energy_J_per_V_A = 0.0f; // 与母线电压和电流有关的开关能量系数
  float switching_energy_J_per_A2 = 0.0f; // 与电流平方有关的开关能量系数
  float deadtime_diode_V_s = 0.0f;// 死区期间体二极管损耗系数
  float switching_energy_J = 0.0f; // 每个 PWM 周期的基础开关能量
  float switching_energy_J_per_V = 0.0f; // 	随母线电压变化的开关能量系数

  // The hard switching FET's loss per edge, through the gate drive
  // and the first two energies above, grows with the PWM rate by
  // 1 + hard_switching_per_Hz * pwm_rate_hz.  On the x1 the hard
  // switching FETs read 10 to 20 percent hotter at 60 kHz than at 15
  // kHz against a loss proportional to the rate.
  float hard_switching_per_Hz = 0.0f; // 高频开关损耗修正系数

  // Additional series resistance added to Rds(on) in every FET's
  // conduction term.  It absorbs whatever dissipates as I^2 near the
  // FET beyond the datasheet Rds(on) and the shunt: copper in the
  // phase path, a higher effective Rds(on), and so on.  One value
  // for the board; the data does not resolve differences between
  // FETs, and any real difference is absorbed into that FET's pad
  // conductance.  Measured; zero means not yet calibrated.
  float r_extra_ohm = 0.0f; // MOSFET 额外串联电阻补偿

  // Conductances between pairs of pads (physical neighbours), the
  // first network_couplings of each array.  Fitted from fixture runs
  // that read every FET at once.
  // MOS间的热耦合
  static constexpr int kMaxCouplings = 8;
  uint8_t network_couplings = 0;  // 网络热耦合。
  std::array<uint8_t, kMaxCouplings> coupling_a = {};  // 耦合 a。
  std::array<uint8_t, kMaxCouplings> coupling_b = {};  // 耦合 b。
  std::array<float, kMaxCouplings> coupling_W_per_K = {};  // 耦合的热导（瓦特/开尔文）。

  // Published read-only as the "fet_model_params" telemetry struct
  // so that tools can record which constants a board is using.
  template <typename Archive>
  // 通过归档器 a 逐项访问可序列化的字段。
  void Serialize(Archive* a) {
    a->Visit(MJ_NVP(model_version));
    a->Visit(MJ_NVP(rds_on_25C_ohm));
    a->Visit(MJ_NVP(rds_on_tempco_per_C));
    a->Visit(MJ_NVP(gate_switch_charge_coulomb));
    a->Visit(MJ_NVP(r_junction_pad_C_per_W));
    a->Visit(MJ_NVP(tau_junction_pad_s));
    a->Visit(MJ_NVP(g_pad_thermistor_W_per_K));
    a->Visit(MJ_NVP(g_pad_ambient_W_per_K));
    a->Visit(MJ_NVP(c_pad_J_per_K));
    a->Visit(MJ_NVP(c_thermistor_J_per_K));
    a->Visit(MJ_NVP(c_board_J_per_K));
    a->Visit(MJ_NVP(g_thermistor_board_W_per_K));
    a->Visit(MJ_NVP(g_thermistor_ambient_W_per_K));
    a->Visit(MJ_NVP(g_board_ambient_W_per_K));
    a->Visit(MJ_NVP(thermistor_lag_s));
    a->Visit(MJ_NVP(g_pad_spreader_W_per_K));
    a->Visit(MJ_NVP(g_spreader_ambient_W_per_K));
    a->Visit(MJ_NVP(c_spreader_J_per_K));
    a->Visit(MJ_NVP(switching_loss_scale));
    a->Visit(MJ_NVP(switching_energy_J_per_V_A));
    a->Visit(MJ_NVP(switching_energy_J_per_A2));
    a->Visit(MJ_NVP(deadtime_diode_V_s));
    a->Visit(MJ_NVP(switching_energy_J));
    a->Visit(MJ_NVP(switching_energy_J_per_V));
    a->Visit(MJ_NVP(hard_switching_per_Hz));
    a->Visit(MJ_NVP(r_extra_ohm));
    a->Visit(MJ_NVP(network_couplings));
    a->Visit(MJ_NVP(coupling_a));
    a->Visit(MJ_NVP(coupling_b));
    a->Visit(MJ_NVP(coupling_W_per_K));
  }

  // The Rds(on) temperature feedback is only evaluated between these
  // temperatures.  Above the upper one the device is destroyed
  // anyway, and limiting it keeps the loop gain bounded for any
  // input.  The lower one is the bottom of the FETs' rated range.
  // With both, valid() can check that Rds(on) is never negative.
  static constexpr float kMinRdsTemp_C = -55.0f;  // 最小导通电阻温度，单位为摄氏度。
  static constexpr float kMaxRdsTemp_C = 200.0f;  // 最大导通电阻温度，单位为摄氏度。

  // 返回指定结温下的导通电阻，单位为欧姆。
  // junction_C：功率管结温，单位为摄氏度。
  float rds_on_ohm(float junction_C) const {
    // 钳位到导通电阻模型适用范围内的结温。
    const float t = std::clamp(junction_C, kMinRdsTemp_C, kMaxRdsTemp_C);
    return rds_on_25C_ohm * (1.0f + rds_on_tempco_per_C * (t - 25.0f));
  }

  // 参数有效性检查
  bool valid() const {
    // positive：检查参数是否为有限正数。
    // v：待检查有效性的模型参数。
    const auto positive = [](float v) { return v > 0.0f && std::isfinite(v); }; // 必须大于 0，并且不能是 NaN 或无穷大
    // A negative conductance would make the network unstable.
    // conductance：检查热导参数是否为有限的非负数。
    // v：待检查有效性的模型参数。
    const auto conductance = [](float v) { return v >= 0.0f && std::isfinite(v); }; // 热导允许为 0，但不能为负数
    // A negative loss would let the estimate cool the board.
    // loss：检查损耗参数是否为有限的非负数。
    // v：待检查有效性的模型参数。
    const auto loss = [](float v) { return v >= 0.0f && std::isfinite(v); }; // 损耗参数也不能为负数
    if (!loss(rds_on_25C_ohm) ||
        !std::isfinite(rds_on_tempco_per_C) ||
        !loss(gate_switch_charge_coulomb) ||
        !loss(switching_loss_scale) ||
        !positive(c_pad_J_per_K) ||
        !conductance(r_extra_ohm) ||
        !loss(switching_energy_J_per_V_A) ||
        !loss(switching_energy_J_per_A2) ||
        !loss(deadtime_diode_V_s) ||
        !loss(switching_energy_J) ||
        !loss(switching_energy_J_per_V) ||
        !loss(hard_switching_per_Hz) ||
        !positive(c_thermistor_J_per_K) ||
        !positive(c_board_J_per_K) ||
        !positive(thermistor_lag_s) ||
        !conductance(g_thermistor_board_W_per_K) ||
        !conductance(g_thermistor_ambient_W_per_K) ||
        !conductance(g_board_ambient_W_per_K) ||
        !conductance(g_pad_spreader_W_per_K) ||
        !conductance(g_spreader_ambient_W_per_K)) {
      return false;
    }
    // Rds(on) is linear in the temperature, so it is never negative
    // if it is non-negative at both ends of its range.
    if (!(rds_on_ohm(kMinRdsTemp_C) >= 0.0f) ||
        !(rds_on_ohm(kMaxRdsTemp_C) >= 0.0f)) { // 不出现负电阻
      return false;
    }
    if (has_spreader() && !positive(c_spreader_J_per_K)) { return false; }
    // 当前遍历位置的索引。
    for (int i = 0; i < 6; i++) {
      if (!positive(r_junction_pad_C_per_W[i]) ||
          !positive(tau_junction_pad_s[i]) ||
          !conductance(g_pad_thermistor_W_per_K[i]) ||
          !conductance(g_pad_ambient_W_per_K[i])) {
        return false;
      }
    }
    if (network_couplings > kMaxCouplings) { return false; }
    // 热耦合支路索引。
    for (int k = 0; k < network_couplings; k++) {
      if (coupling_a[k] >= 6 || coupling_b[k] >= 6 ||
          coupling_a[k] == coupling_b[k] ||
          !conductance(coupling_W_per_K[k])) {
        return false;
      }
    }
    // Every node must conduct to ambient, directly or through others,
    // or its temperature would grow without bound.  Nodes 0-5 are the
    // pads, 6 the thermistor's copper, 7 the board.  The spreader
    // is tied to every pad, so it then reaches ambient too.
    // 热网络传输
    std::array<bool, 8> reached = {};
    // 当前遍历位置的索引。
    for (int i = 0; i < 6; i++) {
      reached[i] = g_pad_ambient_W_per_K[i] > 0.0f;
    }
    reached[6] = g_thermistor_ambient_W_per_K > 0.0f;
    reached[7] = g_board_ambient_W_per_K > 0.0f;
    // join：标记通过正热导连接的节点。
    // a：热耦合的一个端点索引。
    // b：热耦合的另一个端点索引。
    // g：两端节点间的热导。
    const auto join = [&](int a, int b, float g) {
      if (!(g > 0.0f)) { return; }
      const bool either = reached[a] || reached[b];  // 两个耦合节点中是否至少一个已连通。
      reached[a] = either;
      reached[b] = either;
    };
    // 迭代。
    for (int pass = 0; pass < 8; pass++) {
      // 当前遍历位置的索引。
      for (int i = 0; i < 6; i++) { join(i, 6, g_pad_thermistor_W_per_K[i]); }
      // 热耦合支路索引。
      for (int k = 0; k < network_couplings; k++) {
        join(coupling_a[k], coupling_b[k], coupling_W_per_K[k]);
      }
      join(6, 7, g_thermistor_board_W_per_K);
    }
    // 节点是否已连通。
    for (const bool r : reached) {
      if (!r) { return false; }
    }
    return true;
  }

  // 检查该热网络是否包含散热片节点。
  bool has_spreader() const { return g_pad_spreader_W_per_K > 0.0f; }
};

/// All state of the estimator, published as the "fet_model"
/// telemetry struct.
struct FetThermalStatus {
  bool enabled = false; // 热模型是否有效

  // Estimated dissipation in each FET.
  std::array<float, 6> loss_W = {}; // 六个 MOSFET 的估算损耗
  // Estimated junction temperature of each FET.
  std::array<float, 6> junction_C = {}; // 六个 MOSFET 的估算结温
  // Estimated temperature of the copper under each FET, from the run
  // (with or without the spreader) that gives its junction estimate.
  std::array<float, 6> pad_C = {}; // 六个 MOSFET 焊盘温度估计
  // The modeled rise of the thermistor's reading over ambient, in the
  // run with the hottest junction.  The estimates are the measured
  // thermistor plus each node's rise over this.
  float reading_rise_C = 0.0f; // 热敏电阻模型相对环境的温升

  float max_junction_C = 0.0f; // 六个 MOSFET 中最高结温

  // How far the hottest junction is through its derating band: 0 at
  // the start of derating, 1 at the fault temperature.  With a
  // margin of 0 or less there is no band, and this is -infinity
  // below the fault temperature and +infinity above it.  NaN if the
  // model is disabled or the fault temperature is NaN.
  float junction_derate_fraction = std::numeric_limits<float>::quiet_NaN(); // 当前结温处于降额区间的比例

  template <typename Archive>
  // 通过归档器 a 逐项访问可序列化的字段。
  void Serialize(Archive* a) {
    a->Visit(MJ_NVP(enabled));
    a->Visit(MJ_NVP(loss_W));
    a->Visit(MJ_NVP(junction_C));
    a->Visit(MJ_NVP(pad_C));
    a->Visit(MJ_NVP(reading_rise_C));
    a->Visit(MJ_NVP(max_junction_C));
    a->Visit(MJ_NVP(junction_derate_fraction));
  }
};

/// Estimate the junction temperature of each FET in a three phase
/// bridge from the per-phase currents and the board thermistor.
///
/// This is intended to be run at a slow rate (~1kHz) outside of the
/// control ISR.  The fastest mode of any board's network is about
/// 4.5ms, on the moteus-x1, whose FET 0 pad is tied closely to the
/// thermistor's copper; on the other boards it is the 20ms thermistor
/// lag.  A 1ms explicit Euler step is within the stability limit of
/// twice that, and stays within 0.3C of an exact solution through
/// steps and pulses of loss.
class FetThermalModel {
 public:
  struct Inputs {
    float dt_s = 0.001f; // 本次热模型计算的时间间隔
    float thermistor_C = 0.0f; // 热敏电阻实际测量温度
    float bus_V = 0.0f;  // 母线电压，单位为伏特。
    float pwm_rate_hz = 0.0f;  // PWM 的开关频率，单位为赫兹。

    // Physical channel currents.  Positive is current flowing out of
    // the phase node into the motor.
    std::array<float, 3> phase_A = {}; // 三相电流:正电流表示电流从电机相节点流向电机
    // High side on-fraction of each physical channel, 0-1.
    std::array<float, 3> duty = {};  // 占空比。

    // If true, phase_A and duty are ignored, and each FET's loss is
    // instead its average over an electrical revolution of a
    // sinusoidal phase current with this amplitude.
    bool averaged = false;  // 高频运行时是否采用整圈平均损耗估算。
    float current_amplitude_A = 0.0f;  // 电流幅值，单位为安培。

    GateDriveCurrents gate; // 栅极驱动电流

    // The low side current sense shunt resistance.  It is in series
    // with the low side FET's source, so it dissipates i^2 * R while
    // that FET conducts, right next to its pad.  That heat is
    // attributed to the low side FET.
    float shunt_ohm = 0.0f; // 电流采样电阻

    // The junction derating thresholds.
    float junction_fault_C = 0.0f; // 结温故障阈值
    float junction_margin_C = 0.0f; // 提前降额的温度区间

    // If true, the model (re)initializes with every junction and pad
    // at the start of derating, otherwise at the thermistor's reading.
    bool hot_start = true;  // 是否按降额起点初始化结温，供热启动时保守估算。

    // Above this electrical frequency the losses are averaged over a
    // revolution.  The phase currents are sampled once per update, so
    // near multiples of the update rate those samples would see a
    // nearly frozen electrical angle, and the model a locked rotor at
    // an arbitrary angle.  Well above the reciprocal of the junction
    // time constant the average is what the junction sees anyway, so
    // the two agree where they switch over.
    // 超过 50Hz 电气频率后，采用平均损耗模型
    static constexpr float kAveragedAboveHz = 50.0f;

    // Fill phase_A and duty, which are per physical channel so that
    // each FET's position on the board is fixed, from servo_stats
    // cur1_A-cur3_A and the logical phase PWM (a, b, c).  Logical
    // phases b and c drive physical channels 3 and 2, or 2 and 3 with
    // phase_invert, and servo_stats has already swapped cur2_A and
    // cur3_A when phase_invert is set.  See ISR_CalculateCurrentState
    // and DoPwmControl.
    //
    // Above kAveragedAboveHz electrical, the averaged model is used
    // instead, with the amplitude from the d and q currents (which are
    // amplitude invariant).
    //
    // When the bridge is off the current sense amplifiers are
    // disabled and their readings are meaningless (they sit at the
    // full negative range), and there is no loss either.
    // 三相电流和占空比
    // bridge_on：桥臂导通。
    // phase_invert：是否交换两个相通道以改变相序。
    // cur1_A：电流 1，单位为安培。
    // cur2_A：电流 2，单位为安培。
    // cur3_A：电流 3，单位为安培。
    // pwm_a：A 相 PWM 占空比。
    // pwm_b：B 相 PWM 占空比。
    // pwm_c：C 相 PWM 占空比。
    // electrical_hz：电气，单位为赫兹。
    // d_A：d 轴电流，单位为安培。
    // q_A：q 轴电流，单位为安培。
    void SetPhases(bool bridge_on, bool phase_invert,
                   float cur1_A, float cur2_A, float cur3_A,
                   float pwm_a, float pwm_b, float pwm_c,
                   float electrical_hz, float d_A, float q_A) {
      averaged = false;
      current_amplitude_A = 0.0f;
      if (!bridge_on) { // 电机桥关闭
        phase_A = {};
        duty = {};
        return;
      }

      // 高频时切换平均模型
      if (std::abs(electrical_hz) > kAveragedAboveHz) {
        averaged = true;
        current_amplitude_A = std::sqrt(d_A * d_A + q_A * q_A);
      }
      phase_A = { cur1_A,
                  phase_invert ? cur3_A : cur2_A,
                  phase_invert ? cur2_A : cur3_A };
      duty = { pwm_a,
               phase_invert ? pwm_b : pwm_c,
               phase_invert ? pwm_c : pwm_b };
    }
  };

  // 热模型入口
  // 1、参数有效性检查:检查热阻、热导、热容量等参数
  // 2、初始化热状态:根据 hot_start 设置初始温度
  // 3、计算 MOSFET 损耗:导通损耗 + 开关损耗 + 死区损耗
  // 4、更新热网络:通过 Step() 进行热传导数值计算
  // 5、计算六个 MOSFET 结温:输出结温、焊盘温度、最高结温
  // 6、计算温度降额比例:输出 junction_derate_fraction
  // 热敏电阻温度	 模型温差	最终结温 => 保证估算结温永远不会低于热敏电阻的实测温度。
  // params：参数。
  // in：当前时间步的电流、占空比与测温输入。
  // out：输出。
  void Update(const FetThermalParams& params,
              const Inputs& in,
              FetThermalStatus* out) {
    // The constants are fixed for the life of the firmware, so they
    // are checked when the model (re)initializes rather than on every
    // step, where the checks cost as much as the thermal network.
    if (!initialized_) { // 1、参数有效性检查:检查热阻、热导、热容量等参数
      valid_ = params.valid();
      if (valid_) {
        // With the constants fixed, the divisions of the junction
        // node are done once here rather than every step.
        // 当前遍历位置的索引。
        for (int i = 0; i < 6; i++) {
          g_junction_pad_[i] = 1.0f / params.r_junction_pad_C_per_W[i];
          junction_rate_[i] =
              params.r_junction_pad_C_per_W[i] / params.tau_junction_pad_s[i];
        }
      }
    }
    if (!valid_ || !std::isfinite(in.thermistor_C)) {
      *out = {};
      initialized_ = false;
      return;
    }

    const int runs = params.has_spreader() ? 2 : 1;  // 需要推进的热模型分支数。

    if (!initialized_) { // 2、初始化热状态:根据 hot_start 设置初始温度
      // Start hot, at the start of derating (see FetThermalParams):
      // every junction and pad that far above the thermistor's
      // reading, and everything else at ambient.  Or, without a hot
      // start, everything at ambient.
      // 起始，单位为摄氏度。
      const float start_C = in.junction_fault_C - std::max(0.0f, in.junction_margin_C);
      // 温升。
      const float rise = (in.hot_start && std::isfinite(start_C)) ?
          std::max(0.0f, start_C - in.thermistor_C) : 0.0f;
      // 本次迭代使用的热模型状态。
      for (auto& st : state_) {
        st = {};
        // 模型刚启动时，就假设功率管处于开始降额的温度，避免重新上电后低估结温
        st.junction_rise.fill(rise);
        st.pad_rise.fill(rise);
      }
      initialized_ = true;
    }

    // Each FET's estimate, the hotter of the runs, from the state at
    // the start of the step; the losses' Rds(on) uses it.
    std::array<float, 6> junction_C = {};  // 功率管结温，单位为摄氏度。
    // 当前遍历位置的索引。
    for (int i = 0; i < 6; i++) {
      junction_C[i] = junction(in, 0, i);
      if (runs > 1) { junction_C[i] = std::max(junction_C[i], junction(in, 1, i)); }
    }

    const float bus_V = std::isfinite(in.bus_V) ? in.bus_V : 0.0f;  // 母线电压，单位为伏特。

    // First, the losses.
    //
    // When averaged over a revolution, the mean of i^2 is I^2 / 2,
    // and each FET conducts for half of it.  Each FET hard switches
    // for the half revolution where the current has its sign, during
    // which the mean of |i| is 2 I / pi and of i^2 is I^2 / 2, and
    // its body diode conducts in the dead time for the other half.
    // Only Rds(on) differs between FETs, so the rest is computed once.
    //
    // A leg that switches loses this much in each of its FETs
    // whatever the current.
    // 3、计算 MOSFET 损耗:导通损耗 + 开关损耗 + 死区损耗
    // 桥臂，单位为瓦特。
    const float leg_W = 0.5f * in.pwm_rate_hz *
        (params.switching_energy_J + params.switching_energy_J_per_V * bus_V); // 每个桥臂的基础开关损耗
    float averaged_i2 = 0.0f;  // 平均 i2。
    float averaged_hs_W = 0.0f;  // 平均高侧，单位为瓦特。
    float averaged_ls_W = 0.0f;  // 平均低侧，单位为瓦特。
    if (in.averaged) {
      const float i = in.current_amplitude_A;  // 桥臂相电流。
      averaged_i2 = 0.25f * i * i; // 正弦电流的电气周期 I^2 / 4, the mean of i^2 over a half cycle
      const float other_W = DiodeLoss(params, in.pwm_rate_hz, i / kPi) + leg_W; // 正弦电流的平均绝对值
      averaged_hs_W = SwitchingLoss(
          params, bus_V, in.pwm_rate_hz, i / kPi, averaged_i2,
          in.gate.hs_source_A, in.gate.hs_sink_A) + other_W;
      averaged_ls_W = SwitchingLoss(
          params, bus_V, in.pwm_rate_hz, i / kPi, averaged_i2,
          in.gate.ls_source_A, in.gate.ls_sink_A) + other_W;
    }

    std::array<float, 6> loss_W = {};  // 六个功率管各自的耗散功率，单位为瓦特。
    // 通道。
    for (int channel = 0; channel < 3; channel++) {
      const int hs = channel * 2;  // 当前桥臂高侧功率管的数组索引。
      const int ls = hs + 1;  // 当前桥臂低侧功率管的数组索引。
      // 分别计算高侧和低侧的等效导通电阻
      const float rds_hs =
          params.rds_on_ohm(junction_C[hs]) + params.r_extra_ohm;
      // 估算低侧导通损耗所用的总电阻。
      const float rds_ls =
          params.rds_on_ohm(junction_C[ls]) + params.r_extra_ohm + in.shunt_ohm;

      if (in.averaged) {
        loss_W[hs] = averaged_i2 * rds_hs + averaged_hs_W;
        loss_W[ls] = averaged_i2 * rds_ls + averaged_ls_W;
        continue;
      }

      // 将电流平方，并限制占空比范围在 0～1  P=I^2*R*(1-D)
      const float i = in.phase_A[channel];
      const float i2 = i * i;  // 相电流的平方，用于估算导通损耗。
      const float duty = std::max(0.0f, std::min(1.0f, in.duty[channel]));  // 占空比。

      loss_W[hs] = i2 * rds_hs * duty;
      loss_W[ls] = i2 * rds_ls * (1.0f - duty);

      // Only one FET in each leg hard switches, the other has its
      // body diode conducting during the dead time and thus switches
      // at zero voltage, losing only the diode's conduction.  A leg
      // held fully on or off (as when braking) does not switch at
      // all.
      // 判断电流正负
      if (duty > 0.0f && duty < 1.0f) {
        const bool hs_hard = (i >= 0.0f);  // 高侧硬。
        const float abs_i = std::abs(i);  // 当前遍历位置的索引的绝对值。
        loss_W[hs_hard ? hs : ls] += SwitchingLoss( // 计算一个 MOSFET 的开关损耗
            params, bus_V, in.pwm_rate_hz, abs_i, i2,
            hs_hard ? in.gate.hs_source_A : in.gate.ls_source_A,
            hs_hard ? in.gate.hs_sink_A : in.gate.ls_sink_A);
        loss_W[hs_hard ? ls : hs] += DiodeLoss(params, in.pwm_rate_hz, abs_i);
        loss_W[hs] += leg_W;
        loss_W[ls] += leg_W;
      }
    }

    // A non-finite loss, from a NaN current sample say, would poison
    // the state for good, since the bounds in Step() do not catch NaN.
    // Treat it like a missing thermistor: no estimate for this step,
    // and a hot start once the inputs are good again.
    // 单个功率管的损耗，单位为瓦特。
    for (const float w : loss_W) {
      if (!std::isfinite(w)) {
        *out = {};
        initialized_ = false;
        return;
      }
    }

    // 4、更新热网络:通过 Step() 进行热传导数值计算
    // 将真实电路板抽象为热 RC 网络，并通过 MCU 进行实时温度估算
    for (int r = 0; r < runs; r++) {
      Step(params, r == 1, in.dt_s, loss_W, &state_[r]); // 1,普通 PCB 热模型 2,带散热器的 PCB 热模型
    }

    // 计算所选功率管的结温上限，单位为摄氏度。
    float max_junction_C = -std::numeric_limits<float>::infinity();
    int hottest = 0;  // 最高温。
    // 当前遍历位置的索引。
    for (int i = 0; i < 6; i++) {
      int from = 0;  // 来源。
      out->junction_C[i] = junction(in, 0, i);
      if (runs > 1 && junction(in, 1, i) > out->junction_C[i]) {
        out->junction_C[i] = junction(in, 1, i);
        from = 1;
      }
      const auto& st = state_[from];  // 本次迭代使用的热模型状态。
      out->pad_C[i] = in.thermistor_C + st.pad_rise[i] - st.reading_rise;
      if (out->junction_C[i] > max_junction_C) {
        max_junction_C = out->junction_C[i];
        hottest = from;
      }
    }

    out->enabled = true;
    out->loss_W = loss_W;
    out->reading_rise_C = state_[hottest].reading_rise;
    out->max_junction_C = max_junction_C;

    // 6、计算温度降额比例:输出 junction_derate_fraction
    out->junction_derate_fraction = DerateFraction(
        max_junction_C, in.junction_fault_C, in.junction_margin_C);
  }

  // How far `temp_C` is through the derating band that ends at
  // `fault_C`: 0 at `fault_C - margin_C`, 1 at `fault_C`.  With a
  // margin of 0 or less there is no band, only a cutoff at `fault_C`,
  // so the result is -infinity below it and +infinity above.
  // 温度降额计算
  // temp_C：温度，单位为摄氏度。
  // fault_C：故障，单位为摄氏度。
  // margin_C：裕量，单位为摄氏度。
  static float DerateFraction(float temp_C, float fault_C, float margin_C) {
    if (margin_C > 0.0f) {
      return (temp_C - (fault_C - margin_C)) / margin_C; // 按比例降额 0~1
    }
    if (std::isnan(temp_C) || std::isnan(fault_C)) {
      return std::numeric_limits<float>::quiet_NaN();
    }
    return (temp_C > fault_C) ?
        std::numeric_limits<float>::infinity() :
        -std::numeric_limits<float>::infinity();
  }

 private:
  static constexpr float kMaxTemp_C = 1000.0f;  // 最大温度，单位为摄氏度。

  // The loss of hard switching `abs_current_A` at every PWM edge, in
  // the FET that does: the voltage/current overlap through the gate
  // drive, with its time approximated as Qsw divided by the gate
  // drive current, and the energies that do not depend on the gate
  // drive, the second with `i2_A2` the square of the current, all
  // growing with the PWM rate by hard_switching_per_Hz.
  // 研究 MOSFET 开关损耗如何受到 PWM 频率、母线电压、相电流和 Gate 驱动电流影响
  // params：参数。
  // bus_V：母线电压，单位为伏特。
  // pwm_rate_hz：PWM 的开关频率，单位为赫兹。
  // abs_current_A：电流的绝对值，单位为安培。
  // i2_A2：用于估算开关损耗的电流平方。
  // source_A：来源，单位为安培。
  // sink_A：灌电流，单位为安培。
  static float SwitchingLoss(const FetThermalParams& params,
                             float bus_V, float pwm_rate_hz,
                             float abs_current_A, float i2_A2,
                             float source_A, float sink_A) {
    // 含频率修正的开关频率因子。
    const float rate_W = pwm_rate_hz *
        (1.0f + params.hard_switching_per_Hz * pwm_rate_hz);
    // 其他，单位为瓦特。
    const float other_W = rate_W *
        (params.switching_energy_J_per_V_A * bus_V * abs_current_A +
         params.switching_energy_J_per_A2 * i2_A2);
    if (!(source_A > 0.0f && sink_A > 0.0f)) { return other_W; }
    // Gate 充电和放电过程的时间估算
    const float overlap_s = params.gate_switch_charge_coulomb *
        (1.0f / source_A + 1.0f / sink_A);
    return 0.5f * bus_V * abs_current_A * overlap_s * rate_W *
        params.switching_loss_scale + other_W;
  }

  // The body diode of the FET that does not hard switch, conducting
  // `abs_current_A` through the dead time at both PWM edges.
  // 死区体二极管损耗
  // params：参数。
  // pwm_rate_hz：PWM 的开关频率，单位为赫兹。
  // abs_current_A：电流的绝对值，单位为安培。
  static float DiodeLoss(const FetThermalParams& params,
                         float pwm_rate_hz, float abs_current_A) {
    return 2.0f * pwm_rate_hz * params.deadtime_diode_V_s * abs_current_A;
  }

  // The state of one run of the board, as rises over ambient.
  struct State {
    std::array<float, 6> junction_rise = {}; // 芯片结温温升
    std::array<float, 6> pad_rise = {}; // 焊盘温升
    float thermistor_rise = 0.0f; // 热敏电阻周围铜箔温升
    float board_rise = 0.0f; // PCB 板温升
    float spreader_rise = 0.0f; // 散热器温升
    float reading_rise = 0.0f; // 热敏电阻测量温升
  };

  // Propagate one run, every flow from the state at the start of the
  // step.
  // 按一段采样时间内的发热和节点间热流推进热模型。
  // params：参数。
  // spreader：当前模型分支是否包括散热片。
  // dt_s：时间步长，单位为秒。
  // loss_W：六个功率管各自的耗散功率，单位为瓦特。
  // st：本次迭代使用的热模型状态。
  void Step(const FetThermalParams& params, bool spreader, float dt_s,
            const std::array<float, 6>& loss_W, State* st) const {
    // First the heat leaving each pad other than to its junction.
    std::array<float, 6> q_pad_out = {};  // 从各焊盘流出的净热流。
    float q_into_thermistor = 0.0f;  // 各焊盘流入热敏电阻节点的总热流。
    float q_into_spreader = 0.0f;  // 各焊盘流入散热片的总热流。
    for (int i = 0; i < 6; i++) { // 焊盘传递到热敏电阻铜箔的热流(温差越大，热流越大)
      // 从焊盘流向热敏电阻节点的热流。
      const float q_th =
          params.g_pad_thermistor_W_per_K[i] * (st->pad_rise[i] - st->thermistor_rise);
      q_into_thermistor += q_th;
      q_pad_out[i] = q_th + params.g_pad_ambient_W_per_K[i] * st->pad_rise[i]; // 加上焊盘直接向环境散热的部分
      if (spreader) { // 多焊盘间的热耦合(热量守恒)
        // 从焊盘流向散热片的热流。
        const float q_sp =
            params.g_pad_spreader_W_per_K * (st->pad_rise[i] - st->spreader_rise);
        q_into_spreader += q_sp;
        q_pad_out[i] += q_sp;
      }
    }
    // 热耦合支路索引。
    for (int k = 0; k < params.network_couplings; k++) {
      const int a = params.coupling_a[k];  // 热耦合的一个端点索引。
      const int b = params.coupling_b[k];  // 热耦合的另一个端点索引。
      // 从节点 a 流向节点 b 的热流。
      const float q = params.coupling_W_per_K[k] * (st->pad_rise[a] - st->pad_rise[b]);
      q_pad_out[a] += q;
      q_pad_out[b] -= q;
    }
    // 从热敏电阻节点流向电路板的热流。
    const float q_board =
        params.g_thermistor_board_W_per_K * (st->thermistor_rise - st->board_rise);

    const float pad_step = dt_s / params.c_pad_J_per_K;  // 焊盘步长。
    for (int i = 0; i < 6; i++) { // 结温到焊盘的热流
      // 从芯片结流向焊盘的热流。
      const float q_junction_pad =
          (st->junction_rise[i] - st->pad_rise[i]) * g_junction_pad_[i];

      // 热模型的核心微分方程
      // 显式欧拉法（Explicit Euler）进行数值积分
      st->junction_rise[i] +=
          dt_s * junction_rate_[i] * (loss_W[i] - q_junction_pad);
      st->pad_rise[i] += pad_step * (q_junction_pad - q_pad_out[i]); // 焊盘温度变化
    }
    // 读数步长。
    const float reading_step =
        dt_s / params.thermistor_lag_s * (st->thermistor_rise - st->reading_rise); // 热敏电阻自身的响应滞后
    st->thermistor_rise += dt_s / params.c_thermistor_J_per_K * (
        q_into_thermistor - q_board -
        params.g_thermistor_ambient_W_per_K * st->thermistor_rise); // 6 热敏电阻与 PCB 整体温度
    st->board_rise += dt_s / params.c_board_J_per_K * (
        q_board - params.g_board_ambient_W_per_K * st->board_rise);
    if (spreader) {
      st->spreader_rise += dt_s / params.c_spreader_J_per_K * (
          q_into_spreader - params.g_spreader_ambient_W_per_K * st->spreader_rise);
    }
    st->reading_rise += reading_step;

    // Bound the state so that a bogus input (for instance current
    // sense readings while the driver is disabled) can never make the
    // estimate diverge or wrap.
    // 温度限幅
    for (int i = 0; i < 6; i++) {
      st->junction_rise[i] = std::clamp(st->junction_rise[i], -kMaxTemp_C, kMaxTemp_C);
      st->pad_rise[i] = std::clamp(st->pad_rise[i], -kMaxTemp_C, kMaxTemp_C);
    }
    st->thermistor_rise = std::clamp(st->thermistor_rise, -kMaxTemp_C, kMaxTemp_C);
    st->board_rise = std::clamp(st->board_rise, -kMaxTemp_C, kMaxTemp_C);
    st->spreader_rise = std::clamp(st->spreader_rise, -kMaxTemp_C, kMaxTemp_C);
    st->reading_rise = std::clamp(st->reading_rise, -kMaxTemp_C, kMaxTemp_C);
  }

  // A junction's estimate from one run: the measured thermistor plus
  // its modeled rise over the modeled thermistor reading, but never
  // less than the thermistor (see FetThermalParams).
  // 5、计算六个 MOSFET 结温:输出结温、焊盘温度、最高结温
  // in：当前时间步的电流、占空比与测温输入。
  // run：运行。
  // i：功率管索引。
  float junction(const Inputs& in, int run, int i) const {
    const float rise = state_[run].junction_rise[i] - state_[run].reading_rise;  // 温升。
    return in.thermistor_C + std::max(0.0f, rise); // 保证估算结温永远不会低于热敏电阻的实测温度
  }


  bool initialized_ = false;  // 已初始化。
  // Whether the constants are usable, as of the last initialization.
  bool valid_ = false;  // 最近一次初始化时模型参数是否有效。
  // 1 / r_junction_pad and 1 / junction heat capacity, per FET.
  std::array<float, 6> g_junction_pad_ = {};  // g 结温焊盘。
  std::array<float, 6> junction_rate_ = {};  // 结温速率。
  // Without, then with the spreader.
  std::array<State, 2> state_ = {};  // 跨调用保留的运行状态。
};

}
