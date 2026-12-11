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
 * Ported from the GPS fault model tests in adp_anomaly_integration
 * (same inputs and expected values). Exceptions of the plugin are replaced by
 * return values.
 */

#include <gtest/gtest.h>

#include <math.h>

#include "GpsFaultModel.hpp"

using namespace fault_injection::gps;

namespace
{
#if defined(CONFIG_FAULT_INJECTION_GPS_STUCK) || defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
GpsSample makeSample(double lat, double lon, double alt, double vn, double ve, double vd)
{
	GpsSample s;
	s.latitude_deg = lat;
	s.longitude_deg = lon;
	s.altitude_m = alt;
	s.velocity_n_m_s = vn;
	s.velocity_e_m_s = ve;
	s.velocity_d_m_s = vd;
	return s;
}

void expectSampleEqual(const GpsSample &actual, const GpsSample &expected)
{
	EXPECT_DOUBLE_EQ(actual.latitude_deg, expected.latitude_deg);
	EXPECT_DOUBLE_EQ(actual.longitude_deg, expected.longitude_deg);
	EXPECT_DOUBLE_EQ(actual.altitude_m, expected.altitude_m);
	EXPECT_DOUBLE_EQ(actual.velocity_n_m_s, expected.velocity_n_m_s);
	EXPECT_DOUBLE_EQ(actual.velocity_e_m_s, expected.velocity_e_m_s);
	EXPECT_DOUBLE_EQ(actual.velocity_d_m_s, expected.velocity_d_m_s);
}
#endif

#if defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
GpsSample spoof(GpsSpoofingFault &fault, const GpsSample &input, double dt)
{
	GpsSample out;
	EXPECT_TRUE(fault.apply(input, dt, out));
	return out;
}
#endif
} // namespace

#if defined(CONFIG_FAULT_INJECTION_GPS_STUCK)
TEST(GpsFaultModel, HealthySamplesPassThrough)
{
	GpsStuckFault fault;
	const auto a = makeSample(49.0, 8.0, 180.0, 1.0, 2.0, 3.0);
	const auto b = makeSample(49.1, 8.1, 181.0, 4.0, 5.0, 6.0);
	expectSampleEqual(fault.apply(a), a);
	expectSampleEqual(fault.apply(b), b);
	EXPECT_FALSE(fault.isActive());
}

TEST(GpsFaultModel, StuckKeepsLastHealthySample)
{
	GpsStuckFault fault;
	const auto a = makeSample(49.0, 8.0, 180.0, 1.0, 2.0, 3.0);
	const auto b = makeSample(49.1, 8.1, 181.0, 4.0, 5.0, 6.0);
	const auto c = makeSample(49.2, 8.2, 182.0, 7.0, 8.0, 9.0);
	const auto d = makeSample(49.3, 8.3, 183.0, 10.0, 11.0, 12.0);
	fault.apply(a);
	fault.apply(b);
	fault.setActive(true);
	EXPECT_TRUE(fault.isActive());
	EXPECT_TRUE(fault.sampleLatched());
	expectSampleEqual(fault.apply(c), b);
	expectSampleEqual(fault.apply(d), b);
}

TEST(GpsFaultModel, UnstuckImmediatelyRestoresLiveInput)
{
	GpsStuckFault fault;
	const auto a = makeSample(49.0, 8.0, 180.0, 1.0, 2.0, 3.0);
	const auto b = makeSample(49.1, 8.1, 181.0, 4.0, 5.0, 6.0);
	const auto c = makeSample(49.2, 8.2, 182.0, 7.0, 8.0, 9.0);
	const auto d = makeSample(49.3, 8.3, 183.0, 10.0, 11.0, 12.0);
	fault.apply(a);
	fault.apply(b);
	fault.setActive(true);
	expectSampleEqual(fault.apply(c), b);
	fault.setActive(false);
	EXPECT_FALSE(fault.isActive());
	expectSampleEqual(fault.apply(d), d);
}

TEST(GpsFaultModel, FirstSampleIsLatchedIfEnabledBeforeDataArrives)
{
	GpsStuckFault fault;
	const auto a = makeSample(49.0, 8.0, 180.0, 1.0, 2.0, 3.0);
	const auto b = makeSample(49.1, 8.1, 181.0, 4.0, 5.0, 6.0);
	fault.setActive(true);
	EXPECT_TRUE(fault.isActive());
	EXPECT_FALSE(fault.sampleLatched());
	expectSampleEqual(fault.apply(a), a);
	EXPECT_TRUE(fault.sampleLatched());
	expectSampleEqual(fault.apply(b), a);
}

TEST(GpsFaultModel, ResetClearsFaultAndLatchedSample)
{
	GpsStuckFault fault;
	const auto a = makeSample(49.0, 8.0, 180.0, 1.0, 2.0, 3.0);
	const auto b = makeSample(49.1, 8.1, 181.0, 4.0, 5.0, 6.0);
	fault.apply(a);
	fault.setActive(true);
	EXPECT_TRUE(fault.isActive());
	EXPECT_TRUE(fault.sampleLatched());
	fault.reset();
	EXPECT_FALSE(fault.isActive());
	EXPECT_FALSE(fault.sampleLatched());
	expectSampleEqual(fault.apply(b), b);
}
#endif

#if defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
TEST(GpsSpoofingModel, InactivePassesThrough)
{
	GpsSpoofingFault fault;
	const auto input = makeSample(49, 8, 180, 1, 2, 3);
	expectSampleEqual(spoof(fault, input, 1), input);
	EXPECT_FALSE(fault.sampleLatched());
}

TEST(GpsSpoofingModel, FirstActiveSampleAnchorsWithoutAccumulatingEarlierTime)
{
	GpsSpoofingFault fault;
	spoof(fault, makeSample(48, 7, 100, 0, 0, 0), 10);
	EXPECT_TRUE(fault.setVelocity(2, -3, 0.5));
	fault.setActive(true);
	EXPECT_FALSE(fault.sampleLatched());
	expectSampleEqual(spoof(fault, makeSample(49, 8, 180, 9, 9, 9), 10), makeSample(49, 8, 180, 2, -3, 0.5));
	EXPECT_TRUE(fault.sampleLatched());
}

TEST(GpsSpoofingModel, TenMetresNorthAfterFiveSecondsIndependentOfRealMotion)
{
	GpsSpoofingFault fault;
	fault.setVelocity(2, 0, 0);
	fault.setActive(true);
	spoof(fault, makeSample(0, 8, 180, 0, 0, 0), 0);
	const auto output = spoof(fault, makeSample(-1, -2, 200, 9, 9, 9), 5);
	EXPECT_NEAR(output.latitude_deg, 0.00008983152841195215, 1e-12);
	EXPECT_DOUBLE_EQ(output.longitude_deg, 8);
	EXPECT_DOUBLE_EQ(output.altitude_m, 180);
	EXPECT_DOUBLE_EQ(output.velocity_n_m_s, 2);
}

TEST(GpsSpoofingModel, EastAndDownUseCorrectSignsAndLatitudeScale)
{
	GpsSpoofingFault fault;
	fault.setVelocity(0, 2, 1);
	fault.setActive(true);
	spoof(fault, makeSample(60, 0, 180, 0, 0, 0), 0);
	const auto output = spoof(fault, {}, 5);
	EXPECT_NEAR(output.longitude_deg, 0.0001796630568239043, 1e-12);
	EXPECT_DOUBLE_EQ(output.latitude_deg, 60);
	EXPECT_DOUBLE_EQ(output.altitude_m, 175);
	EXPECT_DOUBLE_EQ(output.velocity_e_m_s, 2);
	EXPECT_DOUBLE_EQ(output.velocity_d_m_s, 1);
}

TEST(GpsSpoofingModel, NegativeVelocityMovesSouthWestAndUp)
{
	GpsSpoofingFault fault;
	fault.setVelocity(-2, -2, -1);
	fault.setActive(true);
	spoof(fault, makeSample(0, 0, 180, 0, 0, 0), 0);
	const auto output = spoof(fault, {}, 5);
	EXPECT_NEAR(output.latitude_deg, -0.00008983152841195215, 1e-12);
	EXPECT_NEAR(output.longitude_deg, -0.00008983152841195215, 1e-12);
	EXPECT_DOUBLE_EQ(output.altitude_m, 185);
}

TEST(GpsSpoofingModel, SampleRateDoesNotChangeTrajectory)
{
	GpsSpoofingFault slow, fast;

	for (auto *fault : {&slow, &fast}) {
		fault->setVelocity(2, 1, -0.5);
		fault->setActive(true);
		spoof(*fault, makeSample(49, 8, 180, 0, 0, 0), 0);
	}

	const auto expected = spoof(slow, {}, 5);
	GpsSample actual;

	for (int i = 0; i < 100; ++i) {
		actual = spoof(fast, {}, 0.05);
	}

	EXPECT_NEAR(actual.latitude_deg, expected.latitude_deg, 1e-12);
	EXPECT_NEAR(actual.longitude_deg, expected.longitude_deg, 1e-12);
	EXPECT_NEAR(actual.altitude_m, expected.altitude_m, 1e-10);
}

TEST(GpsSpoofingModel, PausedTimeAndRepeatedEnableDoNotRestartTrajectory)
{
	GpsSpoofingFault fault;
	fault.setVelocity(2, 0, 0);
	fault.setActive(true);
	spoof(fault, makeSample(0, 0, 100, 0, 0, 0), 0);
	const auto before = spoof(fault, {}, 2);
	EXPECT_TRUE(fault.setVelocity(2, 0, 0));
	fault.setActive(true);
	expectSampleEqual(spoof(fault, makeSample(10, 10, 10, 9, 9, 9), 0), before);
	EXPECT_NEAR(spoof(fault, {}, 3).latitude_deg, 0.00008983152841195215, 1e-12);
}

TEST(GpsSpoofingModel, ClearRestoresInputAndReactivationUsesNewAnchor)
{
	GpsSpoofingFault fault;
	fault.setActive(true);
	spoof(fault, makeSample(0, 0, 100, 0, 0, 0), 0);
	fault.setActive(false);
	EXPECT_FALSE(fault.sampleLatched());
	const auto input = makeSample(49, 8, 180, 1, 2, 3);
	expectSampleEqual(spoof(fault, input, 5), input);
	fault.setVelocity(1, 2, 3);
	fault.setActive(true);
	expectSampleEqual(spoof(fault, input, 5), makeSample(49, 8, 180, 1, 2, 3));
	fault.reset();
	EXPECT_FALSE(fault.isActive());
	EXPECT_FALSE(fault.sampleLatched());
}

TEST(GpsSpoofingModel, ZeroVelocityKeepsPositionAndReportsZeroVelocity)
{
	GpsSpoofingFault fault;
	fault.setActive(true);
	spoof(fault, makeSample(49, 8, 180, 1, 2, 3), 0);
	expectSampleEqual(spoof(fault, {}, 5), makeSample(49, 8, 180, 0, 0, 0));
}

TEST(GpsSpoofingModel, RejectsInvalidParametersAndChangingActiveVelocity)
{
	GpsSpoofingFault fault;
	GpsSample out;
	EXPECT_FALSE(fault.setVelocity(NAN, 0, 0));
	EXPECT_FALSE(fault.setVelocity(0, INFINITY, 0));
	EXPECT_FALSE(fault.setVelocity(0, 0, -INFINITY));
	fault.setActive(true);
	EXPECT_FALSE(fault.setVelocity(2, 0, 0));
	EXPECT_FALSE(fault.apply({}, -1, out));
	EXPECT_FALSE(fault.apply({}, NAN, out));
	EXPECT_FALSE(fault.apply({}, INFINITY, out));
	EXPECT_FALSE(fault.sampleLatched());
}

TEST(GpsSpoofingModel, RejectsInvalidAnchorsAndExceedingLocalRange)
{
	GpsSpoofingFault fault;
	GpsSample out;
	fault.setVelocity(2, 0, 0);
	fault.setActive(true);
	EXPECT_FALSE(fault.apply(makeSample(90, 0, 0, 0, 0, 0), 0, out));
	EXPECT_FALSE(fault.apply(makeSample(0, 181, 0, 0, 0, 0), 0, out));
	EXPECT_TRUE(fault.apply(makeSample(0, 0, 0, 0, 0, 0), 0, out));
	EXPECT_FALSE(fault.apply({}, 5001, out));
}

TEST(GpsSpoofingModel, InvalidApplyPassesLiveSampleThrough)
{
	// firmware specific: on failure the caller gets the live sample
	GpsSpoofingFault fault;
	GpsSample out;
	fault.setVelocity(2, 0, 0);
	fault.setActive(true);
	const auto live = makeSample(89.9, 0, 10, 1, 1, 1);
	EXPECT_FALSE(fault.apply(live, 0, out));
	expectSampleEqual(out, live);
}

TEST(GpsSpoofingModel, LongitudeWrapsAcrossDateLine)
{
	GpsSpoofingFault fault;
	fault.setVelocity(0, 2, 0);
	fault.setActive(true);
	spoof(fault, makeSample(0, 179.99999, 0, 0, 0, 0), 0);
	EXPECT_NEAR(spoof(fault, {}, 5).longitude_deg, -179.9999201684716, 1e-10);
}
#endif
