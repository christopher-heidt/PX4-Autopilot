/****************************************************************************
 *
 *   Copyright (c) 2026 FSR, TU Darmstadt. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file BatteryLeakModel.hpp
 *
 * Battery electronic leakage, ported from the ADP Gazebo battery model
 * (adp_anomaly_integration, stepFromMotorPowerAndLeak()).
 *
 * Equivalent circuit: Rint battery model with a leak resistance R_leak in parallel to the
 * electrical load (motors):
 *   k      = 1 + R / R_leak
 *   V_t    = (OCV + sqrt(OCV^2 - 4 R k P)) / (2 k)
 *   I_mot  = P / V_t
 *   I_leak = V_t / R_leak
 *   I      = I_mot + I_leak
 *
 * On the real vehicle the measured voltage and current contain no leak. The open-circuit
 * voltage and the motor power are reconstructed from the measurement
 *   OCV = V_meas + R * I_meas,   P = V_meas * I_meas
 * and the faulted measurement (V_t, I) is computed with the same equations as the plugin.
 * Only the measurement seen by PX4 is changed, the real battery is not discharged faster.
 */

#pragma once

namespace fault_injection
{
namespace battery
{

struct LeakResult {
	float voltage_v{0.f};          ///< faulted terminal voltage
	float current_a{0.f};          ///< faulted total current (motor + leak)
	float motor_current_a{0.f};
	float leak_current_a{0.f};
	float ocv_v{0.f};              ///< reconstructed open-circuit voltage
	bool power_limited{false};     ///< requested power above the maximum transferable power
	bool valid{false};             ///< false: invalid input, result = measurement
};

/** BatteryFaultModel::SetLeak() validity: finite and > 0. */
bool isValidLeakResistance(float resistance_ohm);

/**
 * @param voltage_v measured battery voltage (without leak)
 * @param current_a measured battery current (without leak), discharge positive
 * @param internal_resistance_ohm pack internal resistance (R_cell * n_cells)
 * @param leak_resistance_ohm leak resistance
 */
LeakResult applyLeak(float voltage_v, float current_a, float internal_resistance_ohm, float leak_resistance_ohm);

} // namespace battery
} // namespace fault_injection
