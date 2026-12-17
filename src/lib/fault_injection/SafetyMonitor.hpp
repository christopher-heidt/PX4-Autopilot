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
 * @file SafetyMonitor.hpp
 *
 * Safety concept for fault-injection flight tests (blocks 3 to 5 and the abort layer
 * of "Ablauf beim Flugversuch"). Pure logic without uORB, so it can be unit tested:
 *
 *   3 Monitor:     reset switch, attitude watchdog (tilt, attitude error, rate error,
 *                  velocity from raw GPS, tilt of a reference EKF on an unfaulted IMU) and PX4 itself (failsafe, RC loss, battery
 *                  warning, pilot sticks in an autonomous mode).
 *   4 React:       any trigger while a fault is active -> clear all faults.
 *   5 Stabilize:   request a stabilizing mode, wait until estimator and controller are
 *                  calm (small attitude error and rate), then hand over to the pilot;
 *                  new faults stay locked until disarm.
 *   Abort:         kill on excessive tilt, independent of the phases above.
 *                  Emergency stop and geofence kill are placeholders (team decision).
 *
 * The caller (fault_injection module) fills Inputs from uORB, calls update() every
 * cycle and executes the returned Output (clear faults, mode switch, disarm).
 */

#pragma once

#include <stdint.h>

namespace fault_injection
{
namespace safety
{

/** Trigger bits (Output::triggers, FaultInjectionState::safety_triggers). */
enum Trigger : uint16_t {
	TRIGGER_NONE         = 0,
	TRIGGER_RESET_SWITCH = 1u << 0,  ///< pilot pressed the reset switch
	TRIGGER_TILT         = 1u << 1,  ///< estimated tilt above limit
	TRIGGER_ATT_ERROR    = 1u << 2,  ///< attitude setpoint tracking error above limit
	TRIGGER_RATE_ERROR   = 1u << 3,  ///< rate setpoint tracking error above limit
	TRIGGER_VELOCITY     = 1u << 4,  ///< ground speed from raw GPS above limit
	TRIGGER_PX4_FAILSAFE = 1u << 5,  ///< PX4 failsafe or failure detector active
	TRIGGER_RC_LOSS      = 1u << 6,  ///< RC signal lost
	TRIGGER_BATTERY      = 1u << 7,  ///< battery warning
	TRIGGER_STICKS       = 1u << 8,  ///< pilot moved the sticks in an autonomous mode
	TRIGGER_REF_TILT     = 1u << 9,  ///< tilt of the reference EKF (unfaulted IMU) above limit
	TRIGGER_SINK_RATE    = 1u << 10, ///< sink rate from raw GPS above limit (loss of thrust)
};

/** Phases of the safety sequence (FaultInjectionState::SAFETY_PHASE_*). */
enum class Phase : uint8_t {
	Idle       = 0,  ///< no trigger since arming
	Recovering = 1,  ///< faults cleared, waiting until the vehicle is calm
	Calm       = 2,  ///< vehicle calm, pilot has control
};

/** Abort reasons (FaultInjectionState::ABORT_*). */
enum class Abort : uint8_t {
	None           = 0,
	Tilt           = 1,  ///< tilt above the kill limit
	EmergencyStop  = 2,  ///< placeholder, not implemented yet
	Geofence       = 3,  ///< placeholder, not implemented yet
};

/**
 * Limits and switches, filled from the FI_SAF_* / FI_ABT_* parameters.
 * Angles in rad, rates in rad/s, times in s. A limit <= 0 disables that check.
 */
struct Limits {
	bool enabled{true};             ///< FI_SAF_EN: blocks 3 to 5 active

	float tilt{0.f};                ///< FI_SAF_TILT
	float att_error{0.f};           ///< FI_SAF_ATT_ERR
	float rate_error{0.f};          ///< FI_SAF_RATE_ERR
	float velocity{0.f};            ///< FI_SAF_VEL_MAX [m/s]
	float sink_rate{0.f};           ///< FI_SAF_VZ_MAX [m/s], 0 = off
	float ref_tilt{0.f};            ///< FI_SAF_REF_TILT
	float trigger_time{0.f};        ///< FI_SAF_TRIG_T: condition must hold this long

	bool use_failsafe{true};        ///< FI_SAF_FS
	bool use_battery{true};         ///< FI_SAF_BAT
	bool use_sticks{true};          ///< FI_SAF_STICK

	float calm_att{0.f};            ///< FI_SAF_CALM_ATT
	float calm_rate{0.f};           ///< FI_SAF_CALM_RATE
	float calm_time{0.f};           ///< FI_SAF_CALM_T

	bool lock_until_disarm{true};   ///< FI_SAF_LOCK

	float abort_tilt{0.f};          ///< FI_ABT_TILT, 0 = off
	float abort_tilt_time{0.f};     ///< FI_ABT_TILT_T
	bool abort_estop{false};        ///< FI_ABT_ESTOP (placeholder)
	bool abort_geofence{false};     ///< FI_ABT_GF (placeholder)
};

/** Measurements of one cycle. A *_valid flag false means "no fresh data": that check is skipped. */
struct Inputs {
	bool armed{false};
	bool landed{true};
	bool faults_active{false};

	bool attitude_valid{false};
	float tilt{0.f};                ///< angle between body z and vertical [rad]

	bool att_error_valid{false};
	float att_error{0.f};           ///< rotation angle between attitude and setpoint [rad]

	bool rate_valid{false};
	float rate_norm{0.f};           ///< |angular velocity| [rad/s]
	bool rate_error_valid{false};
	float rate_error{0.f};          ///< |rate - rate setpoint| [rad/s]

	bool velocity_valid{false};
	float velocity{0.f};            ///< horizontal ground speed from raw GPS [m/s]
	bool sink_rate_valid{false};
	float sink_rate{0.f};           ///< downward speed from raw GPS (vel_d) [m/s], positive = sinking

	/// Tilt from an EKF2 instance that runs on an IMU without injected fault (multi-EKF).
	/// Not falsified by a gyro fault; preferred by the tilt kill when valid.
	bool ref_tilt_valid{false};
	float ref_tilt{0.f};            ///< [rad]

	bool reset_switch{false};       ///< reset switch position (high = pressed), edge detected here
	bool px4_failsafe{false};
	bool rc_lost{false};
	bool battery_warning{false};
	bool sticks_override{false};    ///< sticks moving while in an autonomous mode

	bool estop{false};              ///< placeholder input, see Abort::EmergencyStop
	bool geofence_breach{false};    ///< placeholder input, see Abort::Geofence
};

struct Output {
	uint16_t triggers{TRIGGER_NONE};  ///< triggers that fired in this cycle
	bool clear_faults{false};         ///< block 4: clear all injected faults now
	bool request_stabilize{false};    ///< block 5: switch to the stabilizing mode now
	bool became_calm{false};          ///< block 5: vehicle calm, pilot can take over
	Abort abort{Abort::None};         ///< abort layer: kill the vehicle now
};

/** Condition that has to hold for a minimum time. */
class HoldTimer
{
public:
	/** @return true once the condition has been true for at least hold_s. */
	bool update(bool condition, float dt, float hold_s)
	{
		_time = condition ? _time + dt : 0.f;
		return condition && _time >= hold_s;
	}

	void reset() { _time = 0.f; }

private:
	float _time{0.f};
};

class SafetyMonitor
{
public:
	/** Evaluate one cycle. dt: time since the previous call [s]. */
	Output update(const Inputs &in, const Limits &lim, float dt);

	/** Back to Idle and unlocked (called on disarm). */
	void reset();

	Phase phase() const { return _phase; }

	/** New faults are rejected while locked (block 5, "Sperre bis Disarm"). */
	bool locked() const { return _locked; }

	/** Triggers of the last reaction (kept until disarm, for logging). */
	uint16_t lastTriggers() const { return _last_triggers; }

	Abort lastAbort() const { return _last_abort; }

private:
	uint16_t evaluateTriggers(const Inputs &in, const Limits &lim, float dt);
	Abort evaluateAbort(const Inputs &in, const Limits &lim, float dt);

	Phase _phase{Phase::Idle};
	bool _locked{false};
	uint16_t _last_triggers{TRIGGER_NONE};
	Abort _last_abort{Abort::None};
	bool _abort_sent{false};

	bool _reset_switch_prev{false};
	bool _reset_switch_init{false};

	HoldTimer _tilt_timer;
	HoldTimer _att_error_timer;
	HoldTimer _rate_error_timer;
	HoldTimer _velocity_timer;
	HoldTimer _sink_rate_timer;
	HoldTimer _ref_tilt_timer;
	HoldTimer _calm_timer;
	HoldTimer _abort_tilt_timer;
};

} // namespace safety
} // namespace fault_injection
