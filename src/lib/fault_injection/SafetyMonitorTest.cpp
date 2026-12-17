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
 * Tests of the safety concept logic (SafetyMonitor): triggers, reaction,
 * stabilization sequence, lock until disarm and the abort layer.
 */

#include <gtest/gtest.h>

#include "SafetyMonitor.hpp"

using namespace fault_injection::safety;

namespace
{
constexpr float DT = 0.02f;

Limits defaultLimits()
{
	Limits lim;
	lim.enabled = true;
	lim.tilt = 0.5236f;          // 30 deg
	lim.att_error = 0.2618f;     // 15 deg
	lim.rate_error = 1.0472f;    // 60 deg/s
	lim.velocity = 3.f;
	lim.sink_rate = 2.f;
	lim.ref_tilt = 0.2094f;      // 12 deg
	lim.trigger_time = 0.3f;
	lim.calm_att = 0.1745f;      // 10 deg
	lim.calm_rate = 0.349f;      // 20 deg/s
	lim.calm_time = 2.f;
	lim.lock_until_disarm = true;
	lim.abort_tilt = 1.0472f;    // 60 deg
	lim.abort_tilt_time = 0.3f;
	return lim;
}

Inputs flyingWithFault()
{
	Inputs in;
	in.armed = true;
	in.landed = false;
	in.faults_active = true;
	in.attitude_valid = true;
	in.rate_valid = true;
	in.att_error_valid = true;
	in.rate_error_valid = true;
	in.velocity_valid = true;
	in.sink_rate_valid = true;
	return in;
}

/** Run n cycles with the same input, return the OR of all outputs. */
Output run(SafetyMonitor &m, const Inputs &in, const Limits &lim, int n)
{
	Output acc{};

	for (int i = 0; i < n; i++) {
		const Output o = m.update(in, lim, DT);
		acc.triggers |= o.triggers;
		acc.clear_faults |= o.clear_faults;
		acc.request_stabilize |= o.request_stabilize;
		acc.became_calm |= o.became_calm;

		if (o.abort != Abort::None) { acc.abort = o.abort; }
	}

	return acc;
}
} // namespace

TEST(SafetyMonitor, NominalFlightNoTrigger)
{
	SafetyMonitor m;
	const Output o = run(m, flyingWithFault(), defaultLimits(), 500);
	EXPECT_EQ(o.triggers, TRIGGER_NONE);
	EXPECT_FALSE(o.clear_faults);
	EXPECT_EQ(m.phase(), Phase::Idle);
	EXPECT_FALSE(m.locked());
}

TEST(SafetyMonitor, TiltNeedsHoldTime)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.tilt = 0.6f;

	// 0.2 s above the limit: not yet
	EXPECT_FALSE(run(m, in, defaultLimits(), 10).clear_faults);

	// back below: timer restarts
	in.tilt = 0.1f;
	run(m, in, defaultLimits(), 1);
	in.tilt = 0.6f;
	EXPECT_FALSE(run(m, in, defaultLimits(), 10).clear_faults);

	// > 0.3 s: clear, stabilize, lock
	const Output o = run(m, in, defaultLimits(), 10);
	EXPECT_TRUE(o.clear_faults);
	EXPECT_TRUE(o.request_stabilize);
	EXPECT_TRUE(o.triggers & TRIGGER_TILT);
	EXPECT_EQ(m.phase(), Phase::Recovering);
	EXPECT_TRUE(m.locked());
}

TEST(SafetyMonitor, NoReactionWithoutActiveFault)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.faults_active = false;
	in.tilt = 0.8f;
	in.px4_failsafe = true;
	const Output o = run(m, in, defaultLimits(), 50);
	EXPECT_FALSE(o.clear_faults);
	EXPECT_EQ(m.phase(), Phase::Idle);
}

TEST(SafetyMonitor, EachWatchdogCheckTriggers)
{
	struct Case { void (*set)(Inputs &); uint16_t bit; };
	const Case cases[] = {
		{[](Inputs & i) { i.att_error = 0.3f; }, TRIGGER_ATT_ERROR},
		{[](Inputs & i) { i.rate_error = 1.2f; }, TRIGGER_RATE_ERROR},
		{[](Inputs & i) { i.velocity = 4.f; }, TRIGGER_VELOCITY},
		{[](Inputs & i) { i.sink_rate = 3.f; }, TRIGGER_SINK_RATE},
		{[](Inputs & i) { i.ref_tilt_valid = true; i.ref_tilt = 0.25f; }, TRIGGER_REF_TILT},
	};

	for (const Case &c : cases) {
		SafetyMonitor m;
		Inputs in = flyingWithFault();
		c.set(in);
		const Output o = run(m, in, defaultLimits(), 20);
		EXPECT_TRUE(o.clear_faults);
		EXPECT_EQ(o.triggers, c.bit);
	}
}

TEST(SafetyMonitor, InvalidDataIsIgnored)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.velocity_valid = false;
	in.velocity = 10.f;
	in.att_error_valid = false;
	in.att_error = 1.f;
	EXPECT_FALSE(run(m, in, defaultLimits(), 50).clear_faults);
}

TEST(SafetyMonitor, ZeroLimitDisablesCheck)
{
	SafetyMonitor m;
	Limits lim = defaultLimits();
	lim.velocity = 0.f;
	Inputs in = flyingWithFault();
	in.velocity = 10.f;
	EXPECT_FALSE(run(m, in, lim, 50).clear_faults);
}

TEST(SafetyMonitor, Px4TriggersAreImmediate)
{
	struct Case { void (*set)(Inputs &); uint16_t bit; };
	const Case cases[] = {
		{[](Inputs & i) { i.px4_failsafe = true; }, TRIGGER_PX4_FAILSAFE},
		{[](Inputs & i) { i.rc_lost = true; }, TRIGGER_RC_LOSS},
		{[](Inputs & i) { i.battery_warning = true; }, TRIGGER_BATTERY},
		{[](Inputs & i) { i.sticks_override = true; }, TRIGGER_STICKS},
	};

	for (const Case &c : cases) {
		SafetyMonitor m;
		Inputs in = flyingWithFault();
		c.set(in);
		const Output o = m.update(in, defaultLimits(), DT);
		EXPECT_TRUE(o.clear_faults);
		EXPECT_EQ(o.triggers, c.bit);
	}
}

TEST(SafetyMonitor, Px4TriggersCanBeDisabled)
{
	SafetyMonitor m;
	Limits lim = defaultLimits();
	lim.use_failsafe = false;
	lim.use_battery = false;
	lim.use_sticks = false;
	Inputs in = flyingWithFault();
	in.px4_failsafe = true;
	in.rc_lost = true;
	in.battery_warning = true;
	in.sticks_override = true;
	EXPECT_FALSE(run(m, in, lim, 10).clear_faults);
}

TEST(SafetyMonitor, ResetSwitchRisingEdgeOnly)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();

	// switch already high at start: no trigger
	in.reset_switch = true;
	EXPECT_FALSE(run(m, in, defaultLimits(), 5).clear_faults);

	in.reset_switch = false;
	EXPECT_FALSE(run(m, in, defaultLimits(), 5).clear_faults);

	in.reset_switch = true;
	const Output o = m.update(in, defaultLimits(), DT);
	EXPECT_TRUE(o.clear_faults);
	EXPECT_EQ(o.triggers, TRIGGER_RESET_SWITCH);
}

TEST(SafetyMonitor, StabilizeRequestedOnce)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.px4_failsafe = true;
	EXPECT_TRUE(m.update(in, defaultLimits(), DT).request_stabilize);

	// fault injected again (lock disabled by the operator): cleared again, no second mode switch
	const Output o = m.update(in, defaultLimits(), DT);
	EXPECT_TRUE(o.clear_faults);
	EXPECT_FALSE(o.request_stabilize);
}

TEST(SafetyMonitor, WaitUntilCalm)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.reset_switch = false;
	m.update(in, defaultLimits(), DT);
	in.reset_switch = true;
	m.update(in, defaultLimits(), DT);
	ASSERT_EQ(m.phase(), Phase::Recovering);

	// still moving: attitude error too large
	in.faults_active = false;
	in.tilt = 0.4f;
	in.att_error = 0.3f;
	in.rate_norm = 0.1f;
	EXPECT_FALSE(run(m, in, defaultLimits(), 200).became_calm);

	// large tilt but tracking well (stabilizing mode flies back): calm after 2 s
	in.att_error = 0.05f;
	EXPECT_FALSE(run(m, in, defaultLimits(), 95).became_calm);
	EXPECT_TRUE(run(m, in, defaultLimits(), 10).became_calm);
	EXPECT_EQ(m.phase(), Phase::Calm);
	EXPECT_TRUE(m.locked());
}

TEST(SafetyMonitor, CalmUsesTiltWithoutAttitudeSetpoint)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.px4_failsafe = true;
	m.update(in, defaultLimits(), DT);
	ASSERT_EQ(m.phase(), Phase::Recovering);

	in.px4_failsafe = false;
	in.faults_active = false;
	in.att_error_valid = false;
	in.tilt = 0.4f;
	EXPECT_FALSE(run(m, in, defaultLimits(), 200).became_calm);
	in.tilt = 0.05f;
	EXPECT_TRUE(run(m, in, defaultLimits(), 110).became_calm);
}

TEST(SafetyMonitor, DisarmReleasesLock)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.px4_failsafe = true;
	m.update(in, defaultLimits(), DT);
	ASSERT_TRUE(m.locked());

	in.armed = false;
	in.landed = true;
	m.update(in, defaultLimits(), DT);
	EXPECT_FALSE(m.locked());
	EXPECT_EQ(m.phase(), Phase::Idle);
}

TEST(SafetyMonitor, LockCanBeDisabled)
{
	SafetyMonitor m;
	Limits lim = defaultLimits();
	lim.lock_until_disarm = false;
	Inputs in = flyingWithFault();
	in.px4_failsafe = true;
	m.update(in, lim, DT);
	EXPECT_FALSE(m.locked());
}

TEST(SafetyMonitor, DisabledMonitorDoesNothing)
{
	SafetyMonitor m;
	Limits lim = defaultLimits();
	lim.enabled = false;
	Inputs in = flyingWithFault();
	in.px4_failsafe = true;
	in.tilt = 0.8f;
	EXPECT_FALSE(run(m, in, lim, 50).clear_faults);
}

TEST(SafetyMonitor, AbortTiltIndependentOfFaultsAndEnable)
{
	SafetyMonitor m;
	Limits lim = defaultLimits();
	lim.enabled = false;
	Inputs in = flyingWithFault();
	in.faults_active = false;
	in.tilt = 1.2f;  // ~69 deg

	EXPECT_EQ(run(m, in, lim, 10).abort, Abort::None);   // 0.2 s
	EXPECT_EQ(run(m, in, lim, 10).abort, Abort::Tilt);   // > 0.3 s
	EXPECT_EQ(run(m, in, lim, 50).abort, Abort::None);   // sent only once
	EXPECT_EQ(m.lastAbort(), Abort::Tilt);
}

TEST(SafetyMonitor, AbortTiltNotOnGround)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.landed = true;
	in.tilt = 1.2f;
	EXPECT_EQ(run(m, in, defaultLimits(), 50).abort, Abort::None);
}

TEST(SafetyMonitor, AbortTiltDisabledWithZero)
{
	SafetyMonitor m;
	Limits lim = defaultLimits();
	lim.abort_tilt = 0.f;
	Inputs in = flyingWithFault();
	in.tilt = 1.5f;
	EXPECT_EQ(run(m, in, lim, 50).abort, Abort::None);
}

TEST(SafetyMonitor, AbortPlaceholdersOffByDefault)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.estop = true;
	in.geofence_breach = true;
	EXPECT_EQ(run(m, in, defaultLimits(), 50).abort, Abort::None);

	Limits lim = defaultLimits();
	lim.abort_estop = true;
	EXPECT_EQ(m.update(in, lim, DT).abort, Abort::EmergencyStop);
}

TEST(SafetyMonitor, RefTiltIgnoredWhenInvalid)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.ref_tilt_valid = false;   // single IMU or fault on all IMUs
	in.ref_tilt = 1.f;
	EXPECT_FALSE(run(m, in, defaultLimits(), 50).clear_faults);
}

TEST(SafetyMonitor, AbortTiltPrefersReferenceTilt)
{
	// Estimate falsified (small), reference shows the real tilt: kill must use the reference.
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.tilt = 0.2f;
	in.ref_tilt_valid = true;
	in.ref_tilt = 1.2f;
	EXPECT_EQ(run(m, in, defaultLimits(), 20).abort, Abort::Tilt);

	// and the other way round: estimate large, reference small -> no kill
	SafetyMonitor m2;
	in.tilt = 1.2f;
	in.ref_tilt = 0.2f;
	EXPECT_EQ(run(m2, in, defaultLimits(), 50).abort, Abort::None);
}

TEST(SafetyMonitor, ClimbingAndNormalDescentDoNotTrigger)
{
	SafetyMonitor m;
	Inputs in = flyingWithFault();
	in.sink_rate = -3.f;  // climbing
	EXPECT_FALSE(run(m, in, defaultLimits(), 50).clear_faults);
	in.sink_rate = 1.5f;  // normal descent (MPC_Z_VEL_MAX_DN)
	EXPECT_FALSE(run(m, in, defaultLimits(), 50).clear_faults);
}
