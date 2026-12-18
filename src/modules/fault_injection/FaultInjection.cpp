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

#include "FaultInjection.hpp"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <px4_platform_common/log.h>
#include <px4_platform_common/posix.h>
#include <systemlib/mavlink_log.h>
#include <px4_platform_common/px4_config.h>
#include <parameters/param.h>
#include <commander/px4_custom_mode.h>
#include <lib/mathlib/mathlib.h>
#include <lib/matrix/matrix/math.hpp>

using cmd_s = fault_injection_command_s;
using state_s = fault_injection_state_s;

namespace
{

// Same activity threshold as motor_fault_model::IsFaultActive() of the Gazebo plugin.
constexpr float EFFECTIVENESS_EPS = 1e-6f;

bool isFinite3(const float v[3])
{
	return PX4_ISFINITE(v[0]) && PX4_ISFINITE(v[1]) && PX4_ISFINITE(v[2]);
}

const char *resultName(uint8_t result)
{
	switch (result) {
	case state_s::RESULT_ACCEPTED: return "accepted";

	case state_s::RESULT_REJECTED_DISABLED: return "rejected: SYS_FAILURE_EN = 0";

	case state_s::RESULT_REJECTED_RANGE: return "rejected: value out of range (see FI_* limits)";

	case state_s::RESULT_REJECTED_DISARMED: return "rejected: vehicle disarmed (FI_ALLOW_DISARM = 0)";

	case state_s::RESULT_UNSUPPORTED: return "rejected: unsupported command";

	case state_s::RESULT_REJECTED_LOCKED: return "rejected: locked by the safety concept until disarm (FI_SAF_LOCK)";

	default: return "unknown";
	}
}

} // namespace

FaultInjection::FaultInjection() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
	clearUnit(cmd_s::UNIT_ALL);
	_state.enabled = (_param_sys_failure_en.get() == 1);
}

FaultInjection::~FaultInjection()
{
	perf_free(_cycle_perf);
}

bool FaultInjection::init()
{
	_state_pub.advertise();
	publishState(hrt_absolute_time());

	if (!_command_sub.registerCallback()) {
		PX4_ERR("command callback registration failed");
		return false;
	}

	// vehicle_status is published at >= 2 Hz and acts as a watchdog wake-up for the gap detection below.
	_vehicle_status_sub.registerCallback();

	ScheduleOnInterval(RUN_INTERVAL);
	return true;
}

void FaultInjection::updateParams()
{
	ModuleParams::updateParams();
	_state.enabled = (_param_sys_failure_en.get() == 1);
}

void FaultInjection::Run()
{
	if (should_exit()) {
		_command_sub.unregisterCallback();
		_vehicle_status_sub.unregisterCallback();
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	perf_begin(_cycle_perf);

	const hrt_abstime now = hrt_absolute_time();

	// Callbacks only add runs. If the interval is alive, two runs are never much more than RUN_INTERVAL apart,
	// so a long gap means the periodic callout was lost: re-arm it.
	if (_last_run != 0 && now > _last_run + SCHEDULE_GAP_MAX) {
		_last_gap = now - _last_run;
		_schedule_rearm_count++;
		ScheduleClear();
		ScheduleOnInterval(RUN_INTERVAL);
		PX4_WARN("scheduling gap %.3f s, interval re-armed (%" PRIu32 ")", (double)(_last_gap * 1e-6),
			 _schedule_rearm_count);
	}

	_last_run = now;

	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		const bool was_enabled = _state.enabled;
		updateParams();
		_state_changed |= (was_enabled != _state.enabled);
	}

	// Disabling fault injection at runtime removes all active faults immediately.
	if (!_state.enabled && anyFaultActive()) {
		clearUnit(cmd_s::UNIT_ALL);
		mavlink_log_info(&_mavlink_log_pub, "FI: SYS_FAILURE_EN = 0, all faults cleared");
	}

	if (_vehicle_status_sub.update(&_vehicle_status)) {
		const bool armed = (_vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);

		if (_armed && !armed && _param_fi_disarm_clr.get() && anyFaultActive()) {
			clearUnit(cmd_s::UNIT_ALL);
			mavlink_log_info(&_mavlink_log_pub, "FI: disarmed, all faults cleared");
		}

		_armed = armed;
	}

	fault_injection_command_s cmd;

	while (_command_sub.update(&cmd)) {
		const uint8_t result = handleCommand(cmd, now);
		_state.last_sequence = cmd.sequence;
		_state.last_result = result;
		_state.command_count++;
		_state_changed = true;

		if (result != state_s::RESULT_ACCEPTED) {
			mavlink_log_warning(&_mavlink_log_pub, "FI: %s command %s", unitName(cmd.unit), resultName(result));
		}
	}

	// Automatic clear after the requested duration (per unit).
	for (uint8_t unit = cmd_s::UNIT_MOTOR; unit < cmd_s::UNIT_COUNT; unit++) {
		if (_state.clear_time[unit] != 0 && now >= _state.clear_time[unit]) {
			clearUnit(unit);
			mavlink_log_info(&_mavlink_log_pub, "FI: %s faults cleared (duration elapsed)", unitName(unit));
		}
	}

	// Safety concept: monitor, react, stabilize, abort.
	updateSafety(now, _vehicle_status);

	if (_state_changed || (now - _last_publish) >= PUBLISH_INTERVAL) {
		publishState(now);
	}

	perf_end(_cycle_perf);
}

uint8_t FaultInjection::handleCommand(const fault_injection_command_s &cmd, hrt_abstime now)
{
	if (cmd.unit >= cmd_s::UNIT_COUNT) {
		return state_s::RESULT_UNSUPPORTED;
	}

	// Clearing is always allowed, independent of SYS_FAILURE_EN and arming state.
	if (cmd.type == cmd_s::TYPE_CLEAR) {
		clearUnit(cmd.unit);
		mavlink_log_info(&_mavlink_log_pub, "FI: %s faults cleared", unitName(cmd.unit));
		return state_s::RESULT_ACCEPTED;
	}

	if (cmd.unit == cmd_s::UNIT_ALL) {
		return state_s::RESULT_UNSUPPORTED;
	}

	if (!_state.enabled) {
		return state_s::RESULT_REJECTED_DISABLED;
	}

	if (!_armed && !_param_fi_allow_disarm.get()) {
		return state_s::RESULT_REJECTED_DISARMED;
	}

	// Block 5 of the safety concept: no new faults after a trigger until disarm.
	if (_safety.locked()) {
		return state_s::RESULT_REJECTED_LOCKED;
	}

	// Duration: 0 = until cleared, but never longer than FI_DUR_MAX (if FI_DUR_MAX > 0).
	const float dur_max = _param_fi_dur_max.get();

	if (!PX4_ISFINITE(cmd.duration_s) || cmd.duration_s < 0.f
	    || (dur_max > 0.f && cmd.duration_s > dur_max)) {
		return state_s::RESULT_REJECTED_RANGE;
	}

	float duration_s = cmd.duration_s;

	if (duration_s <= 0.f && dur_max > 0.f) {
		duration_s = dur_max;
	}

	uint8_t result = state_s::RESULT_UNSUPPORTED;

	switch (cmd.unit) {
	case cmd_s::UNIT_MOTOR: result = handleMotorCommand(cmd); break;

	case cmd_s::UNIT_IMU: result = handleImuCommand(cmd); break;

	case cmd_s::UNIT_GPS: result = handleGpsCommand(cmd); break;

	case cmd_s::UNIT_BATTERY: result = handleBatteryCommand(cmd); break;
	}

	if (result == state_s::RESULT_ACCEPTED) {
		_state.clear_time[cmd.unit] = (duration_s > 0.f) ? now + static_cast<hrt_abstime>(duration_s * 1e6f) : 0;
	}

	return result;
}

/**
 * Motor faults compiled into this firmware (MotorFaultConfig.hpp, Kconfig
 * FAULT_INJECTION_MOTOR_*). A compiled-out fault is rejected as unsupported,
 * so its state value always stays neutral.
 */
static bool motorFaultCompiled(uint8_t type)
{
	switch (type) {
	case cmd_s::TYPE_MOTOR_LOE: return FI_MOTOR_LOE;

	case cmd_s::TYPE_MOTOR_ROTOR_SPEED_LOSS: return FI_MOTOR_ROTOR_SPEED_LOSS;

	case cmd_s::TYPE_MOTOR_ROTOR_SPEED_LIMIT: return FI_MOTOR_ROTOR_SPEED_LIMIT;

	case cmd_s::TYPE_MOTOR_DELAY: return FI_MOTOR_RESPONSE_LAG;

	case cmd_s::TYPE_MOTOR_DEAD_TIME: return FI_MOTOR_DEAD_TIME;

	default: return false;
	}
}

uint8_t FaultInjection::handleMotorCommand(const fault_injection_command_s &cmd)
{
	const bool all = (cmd.instance == cmd_s::INSTANCE_ALL);

	if (!motorFaultCompiled(cmd.type)) {
		PX4_ERR("motor fault type %u is not compiled into this firmware (CONFIG_FAULT_INJECTION_MOTOR_*)", cmd.type);
		return state_s::RESULT_UNSUPPORTED;
	}

	if (!all && cmd.instance >= state_s::NUM_MOTORS) {
		return state_s::RESULT_UNSUPPORTED;
	}

	const uint8_t first = all ? 0 : cmd.instance;
	const uint8_t last = all ? state_s::NUM_MOTORS - 1 : cmd.instance;
	const float v0 = cmd.value[0];

	// Stability limits from the simulation series (FI_MST_*). Only adds a warning or a
	// rejection, the range checks and the fault values below are unchanged.
	if (checkMotorStabilityLimit(cmd) != state_s::RESULT_ACCEPTED) {
		return state_s::RESULT_REJECTED_RANGE;
	}

	switch (cmd.type) {
	case cmd_s::TYPE_MOTOR_LOE:
	case cmd_s::TYPE_MOTOR_ROTOR_SPEED_LOSS:
	case cmd_s::TYPE_MOTOR_ROTOR_SPEED_LIMIT: {
			// motor_fault_model::IsValidEffectiveness(): finite and within [0, 1],
			// additionally limited by FI_MOT_EFF_MIN for flight safety.
			if (!PX4_ISFINITE(v0) || v0 > 1.f || v0 < 0.f) {
				return state_s::RESULT_REJECTED_RANGE;
			}

			const bool active = v0 < 1.f - EFFECTIVENESS_EPS;

			if (active && v0 < _param_fi_mot_eff_min.get()) {
				return state_s::RESULT_REJECTED_RANGE;
			}

			const float value = active ? v0 : 1.f;
			float *target = (cmd.type == cmd_s::TYPE_MOTOR_LOE) ? _state.motor_loe
					: (cmd.type == cmd_s::TYPE_MOTOR_ROTOR_SPEED_LOSS) ? _state.motor_speed_loss
					: _state.motor_speed_limit;

			for (uint8_t i = first; i <= last; i++) {
				target[i] = value;
			}

			const char *name = (cmd.type == cmd_s::TYPE_MOTOR_LOE) ? "LoE"
					   : (cmd.type == cmd_s::TYPE_MOTOR_ROTOR_SPEED_LOSS) ? "rotor-speed loss" : "rotor-speed limit";

			if (all) {
				mavlink_log_info(&_mavlink_log_pub, "FI: all motors %s %.2f", name, (double)value);

			} else {
				mavlink_log_info(&_mavlink_log_pub, "FI: motor %u %s %.2f", cmd.instance, name, (double)value);
			}

			break;
		}

	case cmd_s::TYPE_MOTOR_DELAY: {
			// motor_delay::IsValidFaultTimeConstant(): 0 (clear) or >= nominal motor time constant.
			const float tau_up = v0;
			const float tau_down = (PX4_ISFINITE(cmd.value[1]) && cmd.value[1] > 0.f) ? cmd.value[1] : tau_up;
			const float tau_nom = _param_fi_mot_tau_nom.get();
			const float tau_max = _param_fi_mot_tau_max.get();

			if (!PX4_ISFINITE(tau_up) || tau_up < 0.f) {
				return state_s::RESULT_REJECTED_RANGE;
			}

			if (tau_up > 0.f) {
				if (tau_up < tau_nom || tau_down < tau_nom || tau_up > tau_max || tau_down > tau_max) {
					return state_s::RESULT_REJECTED_RANGE;
				}
			}

			for (uint8_t i = first; i <= last; i++) {
				_state.motor_lag_tau_up_s[i] = tau_up;
				_state.motor_lag_tau_down_s[i] = (tau_up > 0.f) ? tau_down : 0.f;
			}

			mavlink_log_info(&_mavlink_log_pub, "FI: motor %u response lag tau %.3f/%.3f s (255 = all)",
					 cmd.instance, (double)tau_up, (double)((tau_up > 0.f) ? tau_down : 0.f));
			break;
		}

	case cmd_s::TYPE_MOTOR_DEAD_TIME: {
			// motor_delay::IsValidDeadTime(): finite and >= 0, plus buffer / safety limit.
			const float dt_max = fminf(_param_fi_mot_dt_max.get(), DEAD_TIME_BUFFER_MAX_S);

			if (!PX4_ISFINITE(v0) || v0 < 0.f || v0 > dt_max) {
				return state_s::RESULT_REJECTED_RANGE;
			}

			for (uint8_t i = first; i <= last; i++) {
				_state.motor_dead_time_s[i] = v0;
			}

			mavlink_log_info(&_mavlink_log_pub, "FI: motor %u dead time %.3f s (255 = all)", cmd.instance, (double)v0);
			break;
		}

	default:
		return state_s::RESULT_UNSUPPORTED;
	}

	updateMotorActiveMask();
	return state_s::RESULT_ACCEPTED;
}

uint8_t FaultInjection::checkMotorStabilityLimit(const fault_injection_command_s &cmd)
{
	const bool all = (cmd.instance == cmd_s::INSTANCE_ALL);
	const float v0 = cmd.value[0];
	float limit = 0.f;
	bool beyond = false;
	const char *name = "";

	switch (cmd.type) {
	case cmd_s::TYPE_MOTOR_ROTOR_SPEED_LOSS:
		name = "rotor-speed loss";
		limit = all ? _param_fi_mst_rsl_a.get() : _param_fi_mst_rsl.get();
		beyond = v0 < limit; // smaller = more severe
		break;

	case cmd_s::TYPE_MOTOR_LOE:
		name = "LoE";
		limit = all ? _param_fi_mst_loe_a.get() : _param_fi_mst_loe.get();
		beyond = v0 < limit;
		break;

	case cmd_s::TYPE_MOTOR_ROTOR_SPEED_LIMIT:
		name = "rotor-speed limit";
		limit = all ? _param_fi_mst_lim_a.get() : _param_fi_mst_lim.get();
		beyond = v0 < limit;
		break;

	case cmd_s::TYPE_MOTOR_DEAD_TIME:
		name = "dead time";
		limit = all ? _param_fi_mst_dt_a.get() : _param_fi_mst_dt.get();
		beyond = v0 > limit; // larger = more severe
		break;

	case cmd_s::TYPE_MOTOR_DELAY: {
			name = "response lag";
			limit = all ? _param_fi_mst_tau_a.get() : _param_fi_mst_tau.get();
			const float tau_down = (PX4_ISFINITE(cmd.value[1]) && cmd.value[1] > 0.f) ? cmd.value[1] : v0;
			beyond = (v0 > 0.f) && (v0 > limit || tau_down > limit);
			break;
		}

	default:
		return state_s::RESULT_ACCEPTED;
	}

	const bool reject = (_param_fi_mst_en.get() == 1);

	// The limits hold for ONE motor fault at a time: two faults that are each within their
	// limit can together be unstable (Gazebo 17.12.2026: delay all 0.1 s + dead time all
	// 0.016 s rocked up to 57-63 deg). A second motor fault is therefore treated like a value
	// beyond the limit. Clearing (neutral value) is always allowed.
	const bool activating = (cmd.type == cmd_s::TYPE_MOTOR_DEAD_TIME || cmd.type == cmd_s::TYPE_MOTOR_DELAY)
				? (v0 > 0.f) : (v0 < 1.f - EFFECTIVENESS_EPS);

	if (activating && _state.motor_active_mask != 0) {
		mavlink_log_warning(&_mavlink_log_pub, "FI: %s while another motor fault is active%s", name,
				    reject ? ", rejected (FI_MST_EN, clear first)" : ", test only");

		if (reject) {
			return state_s::RESULT_REJECTED_RANGE;
		}
	}

	if (!beyond) {
		return state_s::RESULT_ACCEPTED;
	}

	mavlink_log_warning(&_mavlink_log_pub, "FI: %s %.3f beyond stability limit %.3f (%s)%s",
			    name, (double)v0, (double)limit, all ? "all motors" : "1 motor",
			    reject ? ", rejected (FI_MST_EN)" : ", test only");
	return reject ? state_s::RESULT_REJECTED_RANGE : state_s::RESULT_ACCEPTED;
}

uint8_t FaultInjection::handleImuCommand(const fault_injection_command_s &cmd)
{
	if (cmd.type != cmd_s::TYPE_IMU_GYRO_BIAS) {
		return state_s::RESULT_UNSUPPORTED;
	}

	if (cmd.instance != cmd_s::INSTANCE_ALL && cmd.instance >= MAX_IMU_INSTANCES) {
		return state_s::RESULT_UNSUPPORTED;
	}

	if (!isFinite3(cmd.value)) {
		return state_s::RESULT_REJECTED_RANGE;
	}

	const float bias_max = _param_fi_gyr_bias_max.get();

	for (int i = 0; i < 3; i++) {
		if (fabsf(cmd.value[i]) > bias_max) {
			return state_s::RESULT_REJECTED_RANGE;
		}
	}

	// imu_fault_model::IsActive(): any axis non-zero. A zero bias clears the fault.
	const bool active = fabsf(cmd.value[0]) > 0.f || fabsf(cmd.value[1]) > 0.f || fabsf(cmd.value[2]) > 0.f;

	if (active) {
		_state.imu_instance = cmd.instance;

		for (int i = 0; i < 3; i++) {
			_state.gyro_bias[i] = cmd.value[i];
		}

		mavlink_log_info(&_mavlink_log_pub, "FI: IMU %u gyro bias [%.3f %.3f %.3f] rad/s", cmd.instance,
				 (double)cmd.value[0], (double)cmd.value[1], (double)cmd.value[2]);

	} else {
		clearUnit(cmd_s::UNIT_IMU);
		mavlink_log_info(&_mavlink_log_pub, "FI: IMU gyro bias cleared");
	}

	return state_s::RESULT_ACCEPTED;
}

/**
 * GPS faults compiled into this firmware (Kconfig FAULT_INJECTION_GPS_*).
 * A compiled-out fault is rejected as unsupported, so the GPS mode always stays off.
 */
static bool gpsFaultCompiled(uint8_t type)
{
	switch (type) {
#if defined(CONFIG_FAULT_INJECTION_GPS_STUCK)
	case cmd_s::TYPE_GPS_STUCK: return true;
#endif

#if defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
	case cmd_s::TYPE_GPS_SPOOFING: return true;
#endif

	default: return false;
	}
}

uint8_t FaultInjection::handleGpsCommand(const fault_injection_command_s &cmd)
{
	if (!gpsFaultCompiled(cmd.type)) {
		PX4_ERR("gps fault type %u is not compiled into this firmware (CONFIG_FAULT_INJECTION_GPS_*)", cmd.type);
		return state_s::RESULT_UNSUPPORTED;
	}

	if (cmd.instance != cmd_s::INSTANCE_ALL && cmd.instance >= MAX_GPS_INSTANCES) {
		return state_s::RESULT_UNSUPPORTED;
	}

	switch (cmd.type) {
	case cmd_s::TYPE_GPS_STUCK:
		_state.gps_mode = state_s::GPS_MODE_STUCK;
		_state.gps_instance = cmd.instance;
		_state.gps_spoof_velocity_ned[0] = 0.f;
		_state.gps_spoof_velocity_ned[1] = 0.f;
		_state.gps_spoof_velocity_ned[2] = 0.f;
		mavlink_log_info(&_mavlink_log_pub, "FI: GPS %u stuck", cmd.instance);
		break;

	case cmd_s::TYPE_GPS_SPOOFING: {
			if (!isFinite3(cmd.value)) {
				return state_s::RESULT_REJECTED_RANGE;
			}

			const float speed = sqrtf(cmd.value[0] * cmd.value[0] + cmd.value[1] * cmd.value[1] + cmd.value[2] * cmd.value[2]);

			if (speed > _param_fi_gps_spf_vmax.get()) {
				return state_s::RESULT_REJECTED_RANGE;
			}

			// GpsSpoofingFault::SetVelocity(): velocity may not change while spoofing is active.
			if (_state.gps_mode == state_s::GPS_MODE_SPOOFING) {
				return state_s::RESULT_REJECTED_RANGE;
			}

			_state.gps_mode = state_s::GPS_MODE_SPOOFING;
			_state.gps_instance = cmd.instance;

			for (int i = 0; i < 3; i++) {
				_state.gps_spoof_velocity_ned[i] = cmd.value[i];
			}

			mavlink_log_info(&_mavlink_log_pub, "FI: GPS %u spoofing v_NED [%.2f %.2f %.2f] m/s", cmd.instance,
					 (double)cmd.value[0], (double)cmd.value[1], (double)cmd.value[2]);
			break;
		}

	default:
		return state_s::RESULT_UNSUPPORTED;
	}

	return state_s::RESULT_ACCEPTED;
}

uint8_t FaultInjection::handleBatteryCommand(const fault_injection_command_s &cmd)
{
	if (cmd.type != cmd_s::TYPE_BATTERY_LEAK) {
		return state_s::RESULT_UNSUPPORTED;
	}

	// Battery indices are 1-based (BAT1, BAT2, ...), as in lib/battery.
	if (cmd.instance != cmd_s::INSTANCE_ALL && (cmd.instance < 1 || cmd.instance > MAX_BATTERY_INDEX)) {
		return state_s::RESULT_UNSUPPORTED;
	}

	// BatteryFaultModel::SetLeak(): finite and > 0, plus safety limit.
	const float r_leak = cmd.value[0];

	if (!PX4_ISFINITE(r_leak) || r_leak <= 0.f || r_leak < _param_fi_bat_rlk_min.get()) {
		return state_s::RESULT_REJECTED_RANGE;
	}

	_state.battery_index = cmd.instance;
	_state.battery_leak_resistance_ohm = r_leak;
	mavlink_log_info(&_mavlink_log_pub, "FI: battery %u electronic leakage %.2f Ohm", cmd.instance, (double)r_leak);
	return state_s::RESULT_ACCEPTED;
}

void FaultInjection::clearUnit(uint8_t unit)
{
	const bool all = (unit == cmd_s::UNIT_ALL);

	if (all || unit == cmd_s::UNIT_MOTOR) {
		for (int i = 0; i < state_s::NUM_MOTORS; i++) {
			_state.motor_loe[i] = 1.f;
			_state.motor_speed_loss[i] = 1.f;
			_state.motor_speed_limit[i] = 1.f;
			_state.motor_lag_tau_up_s[i] = 0.f;
			_state.motor_lag_tau_down_s[i] = 0.f;
			_state.motor_dead_time_s[i] = 0.f;
		}

		_state.motor_active_mask = 0;
		_state.clear_time[cmd_s::UNIT_MOTOR] = 0;
	}

	if (all || unit == cmd_s::UNIT_IMU) {
		_state.imu_instance = 255; // 255 = none, see FaultInjectionState
		_state.gyro_bias[0] = 0.f;
		_state.gyro_bias[1] = 0.f;
		_state.gyro_bias[2] = 0.f;
		_state.clear_time[cmd_s::UNIT_IMU] = 0;
	}

	if (all || unit == cmd_s::UNIT_GPS) {
		_state.gps_mode = state_s::GPS_MODE_OFF;
		_state.gps_instance = cmd_s::INSTANCE_ALL;
		_state.gps_spoof_velocity_ned[0] = 0.f;
		_state.gps_spoof_velocity_ned[1] = 0.f;
		_state.gps_spoof_velocity_ned[2] = 0.f;
		_state.clear_time[cmd_s::UNIT_GPS] = 0;
	}

	if (all || unit == cmd_s::UNIT_BATTERY) {
		_state.battery_index = cmd_s::INSTANCE_ALL;
		_state.battery_leak_resistance_ohm = 0.f;
		_state.clear_time[cmd_s::UNIT_BATTERY] = 0;
	}

	_state_changed = true;
}

void FaultInjection::updateMotorActiveMask()
{
	uint8_t mask = 0;

	for (int i = 0; i < state_s::NUM_MOTORS; i++) {
		if (_state.motor_loe[i] < 1.f || _state.motor_speed_loss[i] < 1.f || _state.motor_speed_limit[i] < 1.f
		    || _state.motor_lag_tau_up_s[i] > 0.f || _state.motor_dead_time_s[i] > 0.f) {
			mask |= (1u << i);
		}
	}

	_state.motor_active_mask = mask;
}

bool FaultInjection::anyFaultActive() const
{
	// imu_instance 255 means "none" and "all IMUs", so check the bias itself
	return _state.motor_active_mask != 0
	       || fabsf(_state.gyro_bias[0]) > 0.f || fabsf(_state.gyro_bias[1]) > 0.f || fabsf(_state.gyro_bias[2]) > 0.f
	       || _state.gps_mode != state_s::GPS_MODE_OFF
	       || _state.battery_leak_resistance_ohm > 0.f;
}

// ---------------------------------------------------------------------------------------------------------------
// Safety concept (blocks 3 to 5 and abort layer). Logic in lib/fault_injection/SafetyMonitor.
// ---------------------------------------------------------------------------------------------------------------

namespace
{
constexpr hrt_abstime SAFETY_DATA_TIMEOUT{200_ms};
constexpr hrt_abstime GPS_DATA_TIMEOUT{1_s};

bool fresh(hrt_abstime timestamp, hrt_abstime now, hrt_abstime timeout)
{
	return timestamp != 0 && now >= timestamp && (now - timestamp) < timeout;
}

/** Angle between the body z axis and the vertical [rad]. */
float tiltAngle(const matrix::Quatf &q)
{
	const matrix::Vector3f z_body = matrix::Dcmf(q).col(2);
	return acosf(math::constrain(z_body(2), -1.f, 1.f));
}

bool autonomousMode(uint8_t nav_state)
{
	switch (nav_state) {
	case vehicle_status_s::NAVIGATION_STATE_OFFBOARD:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_RTL:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_LAND:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF:
		return true;

	default:
		return false;
	}
}
} // namespace

fault_injection::safety::Limits FaultInjection::safetyLimits() const
{
	fault_injection::safety::Limits lim;
	lim.enabled = _param_fi_saf_en.get();
	lim.tilt = math::radians(_param_fi_saf_tilt.get());
	lim.att_error = math::radians(_param_fi_saf_att_err.get());
	lim.rate_error = math::radians(_param_fi_saf_rate_err.get());
	lim.velocity = _param_fi_saf_vel_max.get();
	lim.sink_rate = _param_fi_saf_vz_max.get();
	lim.ref_tilt = math::radians(_param_fi_saf_ref_tilt.get());
	lim.trigger_time = _param_fi_saf_trig_t.get();
	lim.use_failsafe = _param_fi_saf_fs.get();
	lim.use_battery = _param_fi_saf_bat.get();
	lim.use_sticks = _param_fi_saf_stick.get();
	lim.calm_att = math::radians(_param_fi_saf_calm_att.get());
	lim.calm_rate = math::radians(_param_fi_saf_calm_rate.get());
	lim.calm_time = _param_fi_saf_calm_t.get();
	lim.lock_until_disarm = _param_fi_saf_lock.get();
	lim.abort_tilt = math::radians(_param_fi_abt_tilt.get());
	lim.abort_tilt_time = _param_fi_abt_tilt_t.get();
	lim.abort_estop = _param_fi_abt_estop.get();
	lim.abort_geofence = _param_fi_abt_gf.get();
	return lim;
}

bool FaultInjection::referenceTilt(hrt_abstime now, float &tilt)
{
	_ref_ekf_instance = -1;

	// Only for a gyro fault on one IMU. "All IMUs" (255) leaves no clean reference.
	const bool gyro_fault = fabsf(_state.gyro_bias[0]) > 0.f || fabsf(_state.gyro_bias[1]) > 0.f
				|| fabsf(_state.gyro_bias[2]) > 0.f;

	if (!gyro_fault || _state.imu_instance >= MAX_REF_EKF) {
		return false;
	}

	sensor_gyro_s gyro{};

	if (!_sensor_gyro_subs[_state.imu_instance].copy(&gyro) || gyro.device_id == 0) {
		return false;
	}

	for (uint8_t i = 0; i < MAX_REF_EKF; i++) {
		estimator_status_s status{};
		vehicle_attitude_s att{};

		if (_estimator_status_subs[i].copy(&status) && status.gyro_device_id != 0
		    && status.gyro_device_id != gyro.device_id && status.filter_fault_flags == 0
		    && _estimator_attitude_subs[i].copy(&att) && fresh(att.timestamp, now, SAFETY_DATA_TIMEOUT)) {
			tilt = tiltAngle(matrix::Quatf{att.q});

			if (PX4_ISFINITE(tilt)) {
				_ref_ekf_instance = i;
				return true;
			}
		}
	}

	return false;
}

fault_injection::safety::Inputs FaultInjection::collectSafetyInputs(hrt_abstime now,
		const vehicle_status_s &vehicle_status)
{
	_vehicle_attitude_sub.update(&_vehicle_attitude);
	_vehicle_attitude_setpoint_sub.update(&_vehicle_attitude_setpoint);
	_vehicle_angular_velocity_sub.update(&_vehicle_angular_velocity);
	_vehicle_rates_setpoint_sub.update(&_vehicle_rates_setpoint);
	_vehicle_control_mode_sub.update(&_vehicle_control_mode);
	_vehicle_land_detected_sub.update(&_vehicle_land_detected);
	_sensor_gps_sub.update(&_sensor_gps);
	_manual_control_setpoint_sub.update(&_manual_control_setpoint);
	_failsafe_flags_sub.update(&_failsafe_flags);

	fault_injection::safety::Inputs in;
	in.armed = _armed;
	in.landed = _vehicle_land_detected.timestamp == 0 || _vehicle_land_detected.landed;
	in.faults_active = anyFaultActive();

	// Attitude watchdog: estimated attitude (falsified by an IMU fault, see FI_SAF_TILT).
	const matrix::Quatf q{_vehicle_attitude.q};
	in.attitude_valid = fresh(_vehicle_attitude.timestamp, now, SAFETY_DATA_TIMEOUT);

	if (in.attitude_valid) {
		in.tilt = tiltAngle(q);
	}

	// Attitude error: roll/pitch only (angle between actual and desired body z axis),
	// so that yaw setpoint steps do not trigger.
	if (in.attitude_valid && _vehicle_control_mode.flag_control_attitude_enabled
	    && fresh(_vehicle_attitude_setpoint.timestamp, now, SAFETY_DATA_TIMEOUT)) {
		const matrix::Quatf q_d{_vehicle_attitude_setpoint.q_d};
		const matrix::Vector3f z = matrix::Dcmf(q).col(2);
		const matrix::Vector3f z_d = matrix::Dcmf(q_d).col(2);
		in.att_error = acosf(math::constrain(z.dot(z_d), -1.f, 1.f));
		in.att_error_valid = PX4_ISFINITE(in.att_error);
	}

	const matrix::Vector3f rate{_vehicle_angular_velocity.xyz};
	in.rate_valid = fresh(_vehicle_angular_velocity.timestamp, now, SAFETY_DATA_TIMEOUT);

	if (in.rate_valid) {
		in.rate_norm = rate.norm();

		if (_vehicle_control_mode.flag_control_rates_enabled
		    && fresh(_vehicle_rates_setpoint.timestamp, now, SAFETY_DATA_TIMEOUT)) {
			const matrix::Vector3f rate_sp{_vehicle_rates_setpoint.roll, _vehicle_rates_setpoint.pitch, _vehicle_rates_setpoint.yaw};
			in.rate_error = (rate - rate_sp).norm();
			in.rate_error_valid = PX4_ISFINITE(in.rate_error);
		}
	}

	// Velocity from the raw GPS: sensor_gps is not modified by the GPS fault hook
	// (the hook works on a copy in VehicleGPSPosition).
	if (fresh(_sensor_gps.timestamp, now, GPS_DATA_TIMEOUT) && _sensor_gps.vel_ned_valid && _sensor_gps.fix_type >= 3) {
		in.velocity = matrix::Vector2f{_sensor_gps.vel_n_m_s, _sensor_gps.vel_e_m_s}.norm();
		in.velocity_valid = PX4_ISFINITE(in.velocity);
		// sink rate (loss of thrust, e.g. motor faults on all motors): vel_d > 0 = down
		in.sink_rate = _sensor_gps.vel_d_m_s;
		in.sink_rate_valid = PX4_ISFINITE(in.sink_rate);
	}

	// Tilt of the reference EKF (other IMU), not falsified by the gyro fault.
	in.ref_tilt_valid = referenceTilt(now, in.ref_tilt);

	// Reset switch on AUXn (FI_RST_AUX).
	const int aux = _param_fi_rst_aux.get();

	if (aux >= 1 && aux <= 6 && _manual_control_setpoint.valid
	    && fresh(_manual_control_setpoint.timestamp, now, 1_s)) {
		const float aux_values[6] {_manual_control_setpoint.aux1, _manual_control_setpoint.aux2, _manual_control_setpoint.aux3,
					   _manual_control_setpoint.aux4, _manual_control_setpoint.aux5, _manual_control_setpoint.aux6
					  };
		in.reset_switch = aux_values[aux - 1] > 0.5f;
	}

	// PX4 itself: rising edges of failsafe / failure detector, RC loss and battery warning.
	const bool px4_failsafe = vehicle_status.failsafe || vehicle_status.failure_detector_status != 0;
	const bool rc_lost = _failsafe_flags.manual_control_signal_lost;

	bool battery_warning = false;

	for (auto &battery_sub : _battery_status_subs) {
		battery_status_s battery;

		if (battery_sub.copy(&battery) && battery.connected && battery.warning >= battery_status_s::WARNING_LOW) {
			battery_warning = true;
		}
	}

	in.px4_failsafe = _armed && px4_failsafe && !_px4_failsafe_prev;
	in.rc_lost = _armed && rc_lost && !_rc_lost_prev;
	in.battery_warning = _armed && battery_warning && !_battery_warning_prev;
	_px4_failsafe_prev = px4_failsafe;
	_rc_lost_prev = rc_lost;
	_battery_warning_prev = battery_warning;

	// Sticks: only in autonomous modes; in manual modes stick input is normal flying.
	in.sticks_override = _manual_control_setpoint.valid && fresh(_manual_control_setpoint.timestamp, now, 1_s)
			     && _manual_control_setpoint.sticks_moving && autonomousMode(vehicle_status.nav_state);

	// Placeholders of the abort layer (team decision).
	in.estop = readEmergencyStop();
	in.geofence_breach = readGeofenceBreach();

	return in;
}

void FaultInjection::updateSafety(hrt_abstime now, const vehicle_status_s &vehicle_status)
{
	using namespace fault_injection::safety;

	const float dt = (_last_safety_update != 0 && now > _last_safety_update) ? (now - _last_safety_update) * 1e-6f : 0.f;
	_last_safety_update = now;

	const Inputs in = collectSafetyInputs(now, vehicle_status);
	const Output out = _safety.update(in, safetyLimits(), dt);

	// Abort layer
	if (out.abort != Abort::None) {
		if (out.clear_faults) {
			clearUnit(cmd_s::UNIT_ALL);
		}

		const char *reason = (out.abort == Abort::Tilt) ? "tilt above FI_ABT_TILT"
				     : (out.abort == Abort::EmergencyStop) ? "emergency stop" : "geofence";
		mavlink_log_critical(&_mavlink_log_pub, "FI: ABORT (%s), motors off", reason);
		forceDisarm(vehicle_status);
	}

	// Block 4: react
	if (out.clear_faults && out.abort == Abort::None) {
		clearUnit(cmd_s::UNIT_ALL);
		char text[96];
		triggerText(out.triggers, text, sizeof(text));
		mavlink_log_critical(&_mavlink_log_pub, "FI: safety trigger (%s), all faults cleared", text);
	}

	// Block 5: stabilize
	if (out.request_stabilize && out.abort == Abort::None) {
		requestStabilizingMode(vehicle_status);
	}

	if (out.became_calm) {
		mavlink_log_info(&_mavlink_log_pub, "FI: vehicle calm, pilot has control (faults locked until disarm)");
	}

	const uint8_t phase = static_cast<uint8_t>(_safety.phase());
	const bool locked = _safety.locked();
	const uint16_t triggers = _safety.lastTriggers();
	const uint8_t abort = static_cast<uint8_t>(_safety.lastAbort());

	if (phase != _state.safety_phase || locked != _state.safety_locked || triggers != _state.safety_triggers
	    || abort != _state.safety_abort) {
		_state.safety_phase = phase;
		_state.safety_locked = locked;
		_state.safety_triggers = triggers;
		_state.safety_abort = abort;
		_state_changed = true;
	}
}

void FaultInjection::requestStabilizingMode(const vehicle_status_s &vehicle_status)
{
	int mode = _param_fi_saf_mode.get();

	if (mode != 1 && mode != 2) {
		return;
	}

	// Stabilized needs a pilot: without valid manual control PX4 would reject it.
	if (mode == 1 && !(_manual_control_setpoint.valid
			   && fresh(_manual_control_setpoint.timestamp, hrt_absolute_time(), 1_s))) {
		mode = 2;
		mavlink_log_warning(&_mavlink_log_pub, "FI: no RC for Stabilized, requesting Hold");
	}

	vehicle_command_s cmd{};
	cmd.command = vehicle_command_s::VEHICLE_CMD_DO_SET_MODE;
	cmd.param1 = 1.f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED

	if (mode == 1) {
		cmd.param2 = static_cast<float>(PX4_CUSTOM_MAIN_MODE_STABILIZED);

	} else {
		cmd.param2 = static_cast<float>(PX4_CUSTOM_MAIN_MODE_AUTO);
		cmd.param3 = static_cast<float>(PX4_CUSTOM_SUB_MODE_AUTO_LOITER);
	}

	publishVehicleCommand(cmd, vehicle_status);
	mavlink_log_info(&_mavlink_log_pub, "FI: switching to %s", (mode == 1) ? "Stabilized" : "Hold");
}

void FaultInjection::forceDisarm(const vehicle_status_s &vehicle_status)
{
	vehicle_command_s cmd{};
	cmd.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
	cmd.param1 = static_cast<float>(vehicle_command_s::ARMING_ACTION_DISARM);
	cmd.param2 = 21196.f; // force disarm in flight
	publishVehicleCommand(cmd, vehicle_status);
}

void FaultInjection::publishVehicleCommand(vehicle_command_s &cmd, const vehicle_status_s &vehicle_status)
{
	cmd.timestamp = hrt_absolute_time();
	cmd.source_system = vehicle_status.system_id;
	cmd.source_component = vehicle_status.component_id;
	cmd.target_system = vehicle_status.system_id;
	cmd.target_component = vehicle_status.component_id;
	cmd.confirmation = false;
	cmd.from_external = false;
	_vehicle_command_pub.publish(cmd);
}

void FaultInjection::triggerText(uint16_t triggers, char *buf, size_t len)
{
	using namespace fault_injection::safety;

	static constexpr struct {
		uint16_t bit;
		const char *name;
	} names[] = {
		{TRIGGER_RESET_SWITCH, "reset switch"},
		{TRIGGER_TILT, "tilt"},
		{TRIGGER_ATT_ERROR, "attitude error"},
		{TRIGGER_RATE_ERROR, "rate error"},
		{TRIGGER_VELOCITY, "velocity"},
		{TRIGGER_PX4_FAILSAFE, "PX4 failsafe"},
		{TRIGGER_RC_LOSS, "RC loss"},
		{TRIGGER_BATTERY, "battery warning"},
		{TRIGGER_STICKS, "pilot sticks"},
		{TRIGGER_REF_TILT, "reference tilt"},
		{TRIGGER_SINK_RATE, "sink rate"},
	};

	buf[0] = '\0';
	size_t pos = 0;

	for (const auto &n : names) {
		if ((triggers & n.bit) && pos < len) {
			const int written = snprintf(buf + pos, len - pos, "%s%s", pos > 0 ? ", " : "", n.name);

			if (written > 0) {
				pos += static_cast<size_t>(written);
			}
		}
	}
}

void FaultInjection::publishState(hrt_abstime now)
{
	_state.timestamp = now;
	_state_pub.publish(_state);
	_last_publish = now;
	_state_changed = false;
}

const char *FaultInjection::unitName(uint8_t unit)
{
	switch (unit) {
	case cmd_s::UNIT_ALL: return "all";

	case cmd_s::UNIT_MOTOR: return "motor";

	case cmd_s::UNIT_IMU: return "imu";

	case cmd_s::UNIT_GPS: return "gps";

	case cmd_s::UNIT_BATTERY: return "battery";

	default: return "unknown";
	}
}

int FaultInjection::print_status()
{
	const hrt_abstime now = hrt_absolute_time();

	PX4_INFO("enabled (SYS_FAILURE_EN): %s, armed: %s", _state.enabled ? "yes" : "no", _armed ? "yes" : "no");
	PX4_INFO("commands processed: %" PRIu32 ", last result: %s", _state.command_count, resultName(_state.last_result));

	for (uint8_t unit = cmd_s::UNIT_MOTOR; unit < cmd_s::UNIT_COUNT; unit++) {
		if (_state.clear_time[unit] != 0) {
			PX4_INFO("%s: auto clear in %.1f s", unitName(unit),
				 (double)((_state.clear_time[unit] > now) ? (_state.clear_time[unit] - now) * 1e-6f : 0.f));
		}
	}

	PX4_INFO("motor faults compiled in:%s%s%s%s%s%s",
		 FI_MOTOR_ROTOR_SPEED_LOSS ? " rotor-speed-loss" : "", FI_MOTOR_ROTOR_SPEED_LIMIT ? " rotor-speed-limit" : "",
		 FI_MOTOR_DEAD_TIME ? " deadtime" : "", FI_MOTOR_RESPONSE_LAG ? " delay" : "", FI_MOTOR_LOE ? " loe" : "",
		 FI_MOTOR_DEBUG ? " (+ debug topic)" : "");

	PX4_INFO("gps faults compiled in:%s%s",
		 gpsFaultCompiled(cmd_s::TYPE_GPS_STUCK) ? " stuck" : "",
		 gpsFaultCompiled(cmd_s::TYPE_GPS_SPOOFING) ? " spoofing" : "");

	for (int i = 0; i < state_s::NUM_MOTORS; i++) {
		if (_state.motor_active_mask & (1u << i)) {
			PX4_INFO("motor %d: LoE %.2f, speed loss %.2f, speed limit %.2f, lag %.3f/%.3f s, dead time %.3f s", i,
				 (double)_state.motor_loe[i], (double)_state.motor_speed_loss[i], (double)_state.motor_speed_limit[i],
				 (double)_state.motor_lag_tau_up_s[i], (double)_state.motor_lag_tau_down_s[i],
				 (double)_state.motor_dead_time_s[i]);
		}
	}

	if (fabsf(_state.gyro_bias[0]) > 0.f || fabsf(_state.gyro_bias[1]) > 0.f || fabsf(_state.gyro_bias[2]) > 0.f) {
		PX4_INFO("imu %u: gyro bias [%.3f %.3f %.3f] rad/s", _state.imu_instance,
			 (double)_state.gyro_bias[0], (double)_state.gyro_bias[1], (double)_state.gyro_bias[2]);
	}

	if (_state.gps_mode == state_s::GPS_MODE_STUCK) {
		PX4_INFO("gps %u: stuck", _state.gps_instance);

	} else if (_state.gps_mode == state_s::GPS_MODE_SPOOFING) {
		PX4_INFO("gps %u: spoofing v_NED [%.2f %.2f %.2f] m/s", _state.gps_instance,
			 (double)_state.gps_spoof_velocity_ned[0], (double)_state.gps_spoof_velocity_ned[1],
			 (double)_state.gps_spoof_velocity_ned[2]);
	}

	if (_state.battery_leak_resistance_ohm > 0.f) {
		PX4_INFO("battery %u: leakage %.2f Ohm", _state.battery_index, (double)_state.battery_leak_resistance_ohm);
	}

	if (!anyFaultActive()) {
		PX4_INFO("no active faults");
	}

	static constexpr const char *phase_names[] {"idle", "recovering (waiting until calm)", "calm (pilot has control)"};
	char triggers[96];
	triggerText(_state.safety_triggers, triggers, sizeof(triggers));
	PX4_INFO("safety concept: %s, phase %s, %s, last triggers: %s", _param_fi_saf_en.get() ? "on" : "OFF",
		 phase_names[math::min<uint8_t>(_state.safety_phase, 2)], _state.safety_locked ? "LOCKED until disarm" : "unlocked",
		 triggers[0] ? triggers : "none");

	if (_ref_ekf_instance >= 0) {
		PX4_INFO("reference tilt from EKF2 instance %d (unfaulted IMU)", _ref_ekf_instance);
	}

	if (_schedule_rearm_count > 0) {
		PX4_INFO("scheduling interval re-armed %" PRIu32 " times (last gap %.3f s)", _schedule_rearm_count,
			 (double)(_last_gap * 1e-6));
	}

	perf_print_counter(_cycle_perf);
	return 0;
}

namespace
{

/** Read a parameter as float (int32 parameters are converted). Returns false if it does not exist. */
bool readParam(const char *name, float &value)
{
	const param_t handle = param_find(name);

	if (handle == PARAM_INVALID) {
		return false;
	}

	if (param_type(handle) == PARAM_TYPE_INT32) {
		int32_t v = 0;
		param_get(handle, &v);
		value = static_cast<float>(v);

	} else {
		param_get(handle, &value);
	}

	return true;
}

} // namespace

/**
 * Block 1 of the safety concept: pre-flight check of the configuration.
 * Checks consistency rules, not fixed values: the values themselves are set in
 * params/sicherheitskonzept.params.
 */
int FaultInjection::checkConfiguration()
{
	int errors = 0;
	int warnings = 0;

	auto get = [](const char *name) {
		float v = NAN;

		if (!readParam(name, v)) {
			PX4_ERR("parameter %s not found", name);
		}

		return v;
	};

	auto require = [&](bool ok, const char *text) {
		if (ok) {
			PX4_INFO("[ ok ] %s", text);

		} else {
			PX4_ERR("[FAIL] %s", text);
			errors++;
		}
	};

	auto recommend = [&](bool ok, const char *text) {
		if (ok) {
			PX4_INFO("[ ok ] %s", text);

		} else {
			PX4_WARN("[warn] %s", text);
			warnings++;
		}
	};

	PX4_INFO("limits: gyro bias <= %.3f rad/s, battery leak >= %.1f Ohm, duration <= %.0f s",
		 (double)get("FI_GYR_BIAS_MAX"), (double)get("FI_BAT_RLK_MIN"), (double)get("FI_DUR_MAX"));
	PX4_INFO("limits: motor effectiveness >= %.2f, GPS spoofing <= %.1f m/s (GPS: TODO from simulation)",
		 (double)get("FI_MOT_EFF_MIN"), (double)get("FI_GPS_SPF_VMAX"));
	PX4_INFO("motor stability limits (1 motor / all): loss %.3f/%.3f, LoE %.3f/%.3f, limit %.3f/%.3f, "
		 "dead time %.3f/%.3f s, lag %.3f/%.3f s",
		 (double)get("FI_MST_RSL"), (double)get("FI_MST_RSL_A"), (double)get("FI_MST_LOE"), (double)get("FI_MST_LOE_A"),
		 (double)get("FI_MST_LIM"), (double)get("FI_MST_LIM_A"), (double)get("FI_MST_DT"), (double)get("FI_MST_DT_A"),
		 (double)get("FI_MST_TAU"), (double)get("FI_MST_TAU_A"));

	// Block 1/2: injection and limits
	require(get("SYS_FAILURE_EN") > 0.5f, "SYS_FAILURE_EN = 1 (fault injection enabled)");
	require(get("FI_DUR_MAX") > 0.f, "FI_DUR_MAX > 0 (time limit active)");
	require(get("FI_DISARM_CLR") > 0.5f, "FI_DISARM_CLR = 1 (clear on disarm)");
	recommend(get("FI_ALLOW_DISARM") < 0.5f, "FI_ALLOW_DISARM = 0 (no faults on the ground)");
	recommend(get("FI_MST_EN") > 0.5f,
		  "FI_MST_EN = 1 (motor faults beyond the stability limit rejected; 0 = test only)");

	// Block 3: monitor
	require(get("FI_SAF_EN") > 0.5f, "FI_SAF_EN = 1 (safety concept active)");

	const int reset_aux = static_cast<int>(get("FI_RST_AUX"));

	if (reset_aux >= 1 && reset_aux <= 6) {
		char name[16];
		snprintf(name, sizeof(name), "RC_MAP_AUX%d", reset_aux);
		recommend(get(name) > 0.5f, "reset switch: RC_MAP_AUXn mapped to an RC channel");

	} else {
		recommend(false, "reset switch: FI_RST_AUX not set (no pilot reset switch)");
	}

	recommend(get("FI_SAF_TILT") > 0.f, "FI_SAF_TILT > 0 (tilt watchdog)");
	recommend(get("FI_SAF_ATT_ERR") > 0.f, "FI_SAF_ATT_ERR > 0 (attitude error watchdog)");
	recommend(get("FI_SAF_RATE_ERR") > 0.f, "FI_SAF_RATE_ERR > 0 (rate error watchdog)");
	recommend(get("FI_SAF_VEL_MAX") > 0.f, "FI_SAF_VEL_MAX > 0 (velocity watchdog, raw GPS)");
	recommend(get("FI_SAF_VZ_MAX") > 0.f, "FI_SAF_VZ_MAX > 0 (sink rate watchdog, raw GPS)");
	recommend(get("FI_SAF_VZ_MAX") <= 0.f || get("FI_SAF_VZ_MAX") > get("MPC_Z_VEL_MAX_DN"),
		  "FI_SAF_VZ_MAX > MPC_Z_VEL_MAX_DN (normal descent does not trigger)");
	recommend(get("FI_SAF_REF_TILT") > 0.f && get("EKF2_MULTI_IMU") >= 2.f && get("SENS_IMU_MODE") < 0.5f,
		  "reference tilt: FI_SAF_REF_TILT > 0, EKF2_MULTI_IMU >= 2, SENS_IMU_MODE = 0");
	recommend(get("EKF2_MULTI_IMU") < 2.f
		  || (get("EKF2_SEL_IMU_RAT") >= 100.f && get("EKF2_SEL_IMU_ANG") >= 100.f && get("EKF2_SEL_ERR_RED") >= 100.f),
		  "EKF2_SEL_IMU_RAT/_ANG/_ERR_RED >= 100 (selector keeps the faulted EKF, test like Gazebo)");
	recommend(get("FI_SAF_FS") > 0.5f, "FI_SAF_FS = 1 (PX4 failsafes clear faults)");
	recommend(get("FI_SAF_BAT") > 0.5f, "FI_SAF_BAT = 1 (battery warning clears faults)");
	recommend(get("FI_SAF_STICK") > 0.5f, "FI_SAF_STICK = 1 (pilot sticks clear faults)");

	const int rc_override = static_cast<int>(get("COM_RC_OVERRIDE"));
	recommend((rc_override & 2) != 0, "COM_RC_OVERRIDE bit 1 (pilot can take over in offboard)");

	// Block 5: stabilize
	recommend(get("FI_SAF_MODE") > 0.5f, "FI_SAF_MODE != 0 (stabilizing mode after a trigger)");
	recommend(get("FI_SAF_LOCK") > 0.5f, "FI_SAF_LOCK = 1 (no new faults until disarm)");

	// Abort
	const float saf_tilt = get("FI_SAF_TILT");
	const float abt_tilt = get("FI_ABT_TILT");
	recommend(abt_tilt > 0.f, "FI_ABT_TILT > 0 (kill on excessive tilt)");
	require(!(abt_tilt > 0.f && saf_tilt > 0.f) || saf_tilt < abt_tilt,
		"FI_SAF_TILT < FI_ABT_TILT (faults are cleared before the kill)");
	recommend(static_cast<int>(get("NAV_RCL_ACT")) != 2, "NAV_RCL_ACT != 2 (no return, concept: land)");
	recommend((static_cast<int>(get("COM_RCL_EXCEPT")) & 4) == 0, "COM_RCL_EXCEPT: RC loss failsafe also in offboard");
	recommend(static_cast<int>(get("COM_LOW_BAT_ACT")) != 3, "COM_LOW_BAT_ACT != 3 (no return)");

	PX4_INFO("emergency stop (FI_ABT_ESTOP) and geofence kill (FI_ABT_GF): placeholders, not implemented");

	PX4_INFO("result: %d error(s), %d warning(s)", errors, warnings);
	return errors == 0 ? PX4_OK : PX4_ERROR;
}

int FaultInjection::task_spawn(int argc, char *argv[])
{
	FaultInjection *instance = new FaultInjection();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

namespace
{

bool parseFloat(const char *str, float &out)
{
	if (str == nullptr) {
		return false;
	}

	char *end = nullptr;
	out = strtof(str, &end);
	return end != str && *end == '\0' && PX4_ISFINITE(out);
}

bool parseInstance(const char *str, uint8_t &out)
{
	if (str == nullptr) {
		return false;
	}

	if (strcmp(str, "all") == 0) {
		out = cmd_s::INSTANCE_ALL;
		return true;
	}

	char *end = nullptr;
	const long val = strtol(str, &end, 10);

	if (end == str || *end != '\0' || val < 0 || val > 255) {
		return false;
	}

	out = static_cast<uint8_t>(val);
	return true;
}

bool parseUnit(const char *str, uint8_t &unit)
{
	if (str == nullptr || strcmp(str, "all") == 0) { unit = cmd_s::UNIT_ALL; return true; }

	if (strcmp(str, "motor") == 0) { unit = cmd_s::UNIT_MOTOR; return true; }

	if (strcmp(str, "imu") == 0) { unit = cmd_s::UNIT_IMU; return true; }

	if (strcmp(str, "gps") == 0) { unit = cmd_s::UNIT_GPS; return true; }

	if (strcmp(str, "battery") == 0) { unit = cmd_s::UNIT_BATTERY; return true; }

	return false;
}

} // namespace

int FaultInjection::custom_command(int argc, char *argv[])
{
	if (argc < 1) {
		return print_usage("missing command");
	}

	// Split positional arguments and options (-d <duration_s>, -i <instance>).
	static constexpr int MAX_POS = 8;
	const char *pos[MAX_POS] {};
	int npos = 0;
	float duration_s = 0.f;
	bool instance_option = false;
	uint8_t instance_opt = cmd_s::INSTANCE_ALL;

	for (int i = 0; i < argc; i++) {
		if (strcmp(argv[i], "-d") == 0) {
			if (i + 1 >= argc || !parseFloat(argv[++i], duration_s) || duration_s < 0.f) {
				return print_usage("invalid duration (-d)");
			}

		} else if (strcmp(argv[i], "-i") == 0) {
			if (i + 1 >= argc || !parseInstance(argv[++i], instance_opt)) {
				return print_usage("invalid instance (-i)");
			}

			instance_option = true;

		} else if (npos < MAX_POS) {
			pos[npos++] = argv[i];

		} else {
			return print_usage("too many arguments");
		}
	}

	fault_injection_command_s cmd{};
	cmd.instance = cmd_s::INSTANCE_ALL;
	cmd.duration_s = duration_s;

	if (npos > 0 && strcmp(pos[0], "check") == 0) {
		return checkConfiguration();
	}

	const char *unit_str = pos[0];
	const char *type_str = (npos > 1) ? pos[1] : nullptr;

	auto need = [&](int n) { return npos >= n; };

	if (strcmp(unit_str, "clear") == 0) {
		if (!parseUnit((npos > 1) ? pos[1] : nullptr, cmd.unit)) {
			return print_usage("unknown unit for clear");
		}

		cmd.type = cmd_s::TYPE_CLEAR;

	} else if (strcmp(unit_str, "motor") == 0) {
		cmd.unit = cmd_s::UNIT_MOTOR;

		if (type_str && strcmp(type_str, "clear") == 0) {
			cmd.type = cmd_s::TYPE_CLEAR;

		} else {
			if (!need(4) || !parseInstance(pos[2], cmd.instance) || !parseFloat(pos[3], cmd.value[0])) {
				return print_usage("usage: motor <type> <ID|all> <value>");
			}

			if (strcmp(type_str, "loe") == 0) {
				cmd.type = cmd_s::TYPE_MOTOR_LOE;

			} else if (strcmp(type_str, "rotor-speed-loss") == 0) {
				cmd.type = cmd_s::TYPE_MOTOR_ROTOR_SPEED_LOSS;

			} else if (strcmp(type_str, "rotor-speed-limit") == 0) {
				cmd.type = cmd_s::TYPE_MOTOR_ROTOR_SPEED_LIMIT;

			} else if (strcmp(type_str, "delay") == 0) {
				cmd.type = cmd_s::TYPE_MOTOR_DELAY;

				if (npos > 4 && !parseFloat(pos[4], cmd.value[1])) {
					return print_usage("invalid TAU_DOWN_S");
				}

			} else if (strcmp(type_str, "deadtime") == 0) {
				cmd.type = cmd_s::TYPE_MOTOR_DEAD_TIME;

			} else {
				return print_usage("unknown motor fault type");
			}
		}

	} else if (strcmp(unit_str, "imu") == 0) {
		cmd.unit = cmd_s::UNIT_IMU;

		if (type_str && strcmp(type_str, "clear") == 0) {
			cmd.type = cmd_s::TYPE_CLEAR;

		} else if (type_str && strcmp(type_str, "gyro-bias") == 0) {
			cmd.type = cmd_s::TYPE_IMU_GYRO_BIAS;

			if (!need(6) || !parseInstance(pos[2], cmd.instance) || !parseFloat(pos[3], cmd.value[0])
			    || !parseFloat(pos[4], cmd.value[1]) || !parseFloat(pos[5], cmd.value[2])) {
				return print_usage("usage: imu gyro-bias <IMU_ID|all> <BX> <BY> <BZ>");
			}

		} else {
			return print_usage("unknown imu fault type");
		}

	} else if (strcmp(unit_str, "gps") == 0) {
		cmd.unit = cmd_s::UNIT_GPS;
		cmd.instance = instance_option ? instance_opt : cmd_s::INSTANCE_ALL;

		if (type_str && strcmp(type_str, "clear") == 0) {
			cmd.type = cmd_s::TYPE_CLEAR;

		} else if (type_str && strcmp(type_str, "stuck") == 0) {
			if (!need(3) || (strcmp(pos[2], "on") != 0 && strcmp(pos[2], "off") != 0)) {
				return print_usage("usage: gps stuck on|off");
			}

			cmd.type = (strcmp(pos[2], "on") == 0) ? cmd_s::TYPE_GPS_STUCK : cmd_s::TYPE_CLEAR;

		} else if (type_str && strcmp(type_str, "spoof") == 0) {
			cmd.type = cmd_s::TYPE_GPS_SPOOFING;

			if (!need(5) || !parseFloat(pos[2], cmd.value[0]) || !parseFloat(pos[3], cmd.value[1])
			    || !parseFloat(pos[4], cmd.value[2])) {
				return print_usage("usage: gps spoof <VN> <VE> <VD>");
			}

		} else {
			return print_usage("unknown gps fault type");
		}

	} else if (strcmp(unit_str, "battery") == 0) {
		cmd.unit = cmd_s::UNIT_BATTERY;
		cmd.instance = instance_option ? instance_opt : cmd_s::INSTANCE_ALL;

		if (type_str && strcmp(type_str, "clear") == 0) {
			cmd.type = cmd_s::TYPE_CLEAR;

		} else if (type_str && strcmp(type_str, "leak") == 0) {
			cmd.type = cmd_s::TYPE_BATTERY_LEAK;

			if (!need(3) || !parseFloat(pos[2], cmd.value[0])) {
				return print_usage("usage: battery leak <R_OHM>");
			}

		} else {
			return print_usage("unknown battery fault type");
		}

	} else {
		return print_usage("unknown command");
	}

	if (!is_running()) {
		PX4_ERR("module not running (start with 'fault_injection start', requires SYS_FAILURE_EN = 1)");
		return PX4_ERROR;
	}

	// Remember the current acknowledgement counter, publish and wait for the ack.
	uORB::Subscription state_sub{ORB_ID(fault_injection_state)};
	fault_injection_state_s state{};
	state_sub.copy(&state);
	const uint32_t count_before = state.command_count;

	cmd.sequence = static_cast<uint16_t>(hrt_absolute_time() / 1000);
	cmd.timestamp = hrt_absolute_time();

	uORB::Publication<fault_injection_command_s> command_pub{ORB_ID(fault_injection_command)};
	command_pub.publish(cmd);

	for (int i = 0; i < 50; i++) {
		px4_usleep(20_ms);

		if (state_sub.update(&state) && state.command_count != count_before && state.last_sequence == cmd.sequence) {
			if (state.last_result == state_s::RESULT_ACCEPTED) {
				PX4_INFO("%s", resultName(state.last_result));
				return PX4_OK;
			}

			PX4_ERR("%s", resultName(state.last_result));
			return PX4_ERROR;
		}
	}

	PX4_ERR("no acknowledgement from fault_injection");
	return PX4_ERROR;
}

int FaultInjection::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Fault injection for flight tests. Emulates the faults of the ADP Gazebo fault plugins
(adp_anomaly_integration) on the real vehicle: motor loss of effectiveness, rotor-speed loss/limit,
response lag and dead time, IMU gyro bias, GPS stuck/spoofing and battery electronic leakage.

The module validates commands (SYS_FAILURE_EN, FI_* limits, arming state), handles durations
and clears all faults on disarm (FI_DISARM_CLR). The active set is published as fault_injection_state.

WARNING: Only use with a safety pilot who can take over at any time.

### Examples
Motor 0 thrust effectiveness 0.8 for 2 s:
$ fault_injection motor loe 0 0.8 -d 2

Gyro bias on IMU 0, 0.05 rad/s around x:
$ fault_injection imu gyro-bias 0 0.05 0 0

Freeze GPS for 5 s:
$ fault_injection gps stuck on -d 5

Clear everything:
$ fault_injection clear all
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("fault_injection", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("motor", "Motor fault: loe|rotor-speed-loss|rotor-speed-limit <ID|all> <VALUE>, "
					 "delay <ID|all> <TAU_S> [<TAU_DOWN_S>], deadtime <ID|all> <TD_S>, clear");
	PRINT_MODULE_USAGE_COMMAND_DESCR("imu", "IMU fault: gyro-bias <IMU_ID|all> <BX> <BY> <BZ> [rad/s, FRD], clear");
	PRINT_MODULE_USAGE_COMMAND_DESCR("gps", "GPS fault: stuck on|off, spoof <VN> <VE> <VD> [m/s], clear");
	PRINT_MODULE_USAGE_COMMAND_DESCR("battery", "Battery fault: leak <R_OHM>, clear");
	PRINT_MODULE_USAGE_COMMAND_DESCR("clear", "Clear faults: [motor|imu|gps|battery|all]");
	PRINT_MODULE_USAGE_COMMAND_DESCR("check", "Pre-flight check of the safety concept configuration");
	PRINT_MODULE_USAGE_PARAM_FLOAT('d', 0.f, 0.f, 3600.f, "Fault duration [s], 0 = until cleared (max FI_DUR_MAX)", true);
	PRINT_MODULE_USAGE_PARAM_STRING('i', "all", "<instance>|all", "GPS instance / battery index (BATn)", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int fault_injection_main(int argc, char *argv[])
{
	return FaultInjection::main(argc, argv);
}
