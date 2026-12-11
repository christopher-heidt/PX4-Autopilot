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

	vehicle_status_s vehicle_status;

	if (_vehicle_status_sub.update(&vehicle_status)) {
		const bool armed = (vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);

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
	return _state.motor_active_mask != 0
	       || _state.imu_instance != 255
	       || _state.gps_mode != state_s::GPS_MODE_OFF
	       || _state.battery_leak_resistance_ohm > 0.f;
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

	if (_state.imu_instance != 255) {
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

	if (_schedule_rearm_count > 0) {
		PX4_INFO("scheduling interval re-armed %" PRIu32 " times (last gap %.3f s)", _schedule_rearm_count,
			 (double)(_last_gap * 1e-6));
	}

	perf_print_counter(_cycle_perf);
	return 0;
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
	PRINT_MODULE_USAGE_PARAM_FLOAT('d', 0.f, 0.f, 3600.f, "Fault duration [s], 0 = until cleared (max FI_DUR_MAX)", true);
	PRINT_MODULE_USAGE_PARAM_STRING('i', "all", "<instance>|all", "GPS instance / battery index (BATn)", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int fault_injection_main(int argc, char *argv[])
{
	return FaultInjection::main(argc, argv);
}
