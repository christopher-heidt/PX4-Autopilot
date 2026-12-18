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

#include "SafetyMonitor.hpp"

namespace fault_injection
{
namespace safety
{

void SafetyMonitor::reset()
{
	_phase = Phase::Idle;
	_locked = false;
	_last_triggers = TRIGGER_NONE;
	_last_abort = Abort::None;
	_abort_sent = false;
	_tilt_timer.reset();
	_att_error_timer.reset();
	_rate_error_timer.reset();
	_velocity_timer.reset();
	_sink_rate_timer.reset();
	_ref_tilt_timer.reset();
	_calm_timer.reset();
	_abort_tilt_timer.reset();
}

uint16_t SafetyMonitor::evaluateTriggers(const Inputs &in, const Limits &lim, float dt)
{
	uint16_t triggers = TRIGGER_NONE;

	// Reset switch: rising edge only. The first sample only initializes the edge detector,
	// so a switch that is already high at start-up does not fire.
	if (_reset_switch_init && in.reset_switch && !_reset_switch_prev) {
		triggers |= TRIGGER_RESET_SWITCH;
	}

	_reset_switch_prev = in.reset_switch;
	_reset_switch_init = true;

	// Attitude watchdog. Each check needs fresh data and a limit > 0.
	if (_tilt_timer.update(in.attitude_valid && lim.tilt > 0.f && in.tilt > lim.tilt, dt, lim.trigger_time)) {
		triggers |= TRIGGER_TILT;
	}

	if (_att_error_timer.update(in.att_error_valid && lim.att_error > 0.f && in.att_error > lim.att_error,
				    dt, lim.trigger_time)) {
		triggers |= TRIGGER_ATT_ERROR;
	}

	if (_rate_error_timer.update(in.rate_error_valid && lim.rate_error > 0.f && in.rate_error > lim.rate_error,
				     dt, lim.trigger_time)) {
		triggers |= TRIGGER_RATE_ERROR;
	}

	if (_velocity_timer.update(in.velocity_valid && lim.velocity > 0.f && in.velocity > lim.velocity,
				   dt, lim.trigger_time)) {
		triggers |= TRIGGER_VELOCITY;
	}

	if (_sink_rate_timer.update(in.sink_rate_valid && lim.sink_rate > 0.f && in.sink_rate > lim.sink_rate,
				    dt, lim.trigger_time)) {
		triggers |= TRIGGER_SINK_RATE;
	}

	if (_ref_tilt_timer.update(in.ref_tilt_valid && lim.ref_tilt > 0.f && in.ref_tilt > lim.ref_tilt,
				   dt, lim.trigger_time)) {
		triggers |= TRIGGER_REF_TILT;
	}

	// PX4 itself.
	if (lim.use_failsafe && in.px4_failsafe) { triggers |= TRIGGER_PX4_FAILSAFE; }

	if (lim.use_failsafe && in.rc_lost) { triggers |= TRIGGER_RC_LOSS; }

	if (lim.use_battery && in.battery_warning) { triggers |= TRIGGER_BATTERY; }

	if (lim.use_sticks && in.sticks_override) { triggers |= TRIGGER_STICKS; }

	return triggers;
}

Abort SafetyMonitor::evaluateAbort(const Inputs &in, const Limits &lim, float dt)
{
	const bool flying = in.armed && !in.landed;

	// Placeholders: emergency stop and geofence kill are a team decision and stay off
	// until FI_ABT_ESTOP / FI_ABT_GF are enabled and their inputs are wired.
	if (flying && lim.abort_estop && in.estop) {
		return Abort::EmergencyStop;
	}

	if (flying && lim.abort_geofence && in.geofence_breach) {
		return Abort::Geofence;
	}

	// Prefer the reference tilt (unfaulted IMU) when available, else the estimated tilt.
	const bool tilt_valid = in.ref_tilt_valid || in.attitude_valid;
	const float tilt = in.ref_tilt_valid ? in.ref_tilt : in.tilt;

	if (_abort_tilt_timer.update(flying && tilt_valid && lim.abort_tilt > 0.f && tilt > lim.abort_tilt,
				     dt, lim.abort_tilt_time)) {
		return Abort::Tilt;
	}

	return Abort::None;
}

Output SafetyMonitor::update(const Inputs &in, const Limits &lim, float dt)
{
	Output out{};

	if (dt < 0.f) {
		dt = 0.f;
	}

	// Abort layer: always evaluated, independent of FI_SAF_EN and of the phases.
	// Sent once per arming cycle; the caller keeps the vehicle disarmed afterwards.
	const Abort abort = evaluateAbort(in, lim, dt);

	if (abort != Abort::None && !_abort_sent) {
		out.abort = abort;
		out.clear_faults = in.faults_active;
		_last_abort = abort;
		_abort_sent = true;
	}

	if (!in.armed) {
		// Disarm ends the sequence and releases the lock (block 5, "Sperre bis Disarm").
		if (_phase != Phase::Idle || _locked || _abort_sent) {
			reset();
		}

		_reset_switch_prev = in.reset_switch;
		_reset_switch_init = true;
		return out;
	}

	if (!lim.enabled) {
		return out;
	}

	// Block 3: monitor. Evaluated every cycle so that the hold timers stay consistent.
	const uint16_t triggers = evaluateTriggers(in, lim, dt);

	// Block 4: react. Any trigger while a fault is active clears all faults.
	if (triggers != TRIGGER_NONE && in.faults_active) {
		out.triggers = triggers;
		out.clear_faults = true;
		_last_triggers = triggers;

		if (lim.lock_until_disarm) {
			_locked = true;
		}

		// Block 5: stabilize, but only from Idle so that a second trigger during the
		// recovery does not switch the mode again.
		if (_phase == Phase::Idle) {
			out.request_stabilize = true;
			_phase = Phase::Recovering;
			_calm_timer.reset();
		}
	}

	// Block 5: wait until estimator and controller are calm: attitude tracking error and
	// angular rate small for calm_time. The tilt itself may be large while the stabilizing
	// mode flies back, so it is only used when no attitude setpoint is available.
	if (_phase == Phase::Recovering) {
		const bool att_calm = in.att_error_valid ? (in.att_error < lim.calm_att)
				      : (in.attitude_valid && in.tilt < lim.calm_att);
		const bool calm = att_calm && in.rate_valid && in.rate_norm < lim.calm_rate;

		if (_calm_timer.update(calm, dt, lim.calm_time)) {
			_phase = Phase::Calm;
			out.became_calm = true;
		}
	}

	return out;
}

} // namespace safety
} // namespace fault_injection
