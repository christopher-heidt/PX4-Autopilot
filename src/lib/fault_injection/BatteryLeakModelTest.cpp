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
 * Ported from the battery model tests in adp_anomaly_integration (leak cases)
 * and the battery fault model tests (resistance validity), plus firmware specific checks
 * of the reconstruction from the measured operating point.
 */

#include <gtest/gtest.h>

#include <math.h>

#include <px4_platform_common/defines.h>

#include "BatteryLeakModel.hpp"

using namespace fault_injection::battery;

namespace
{
// RacePow 21700 6S2P 10Ah (config/battery/racepow_21700_6s2p_10ah.yaml)
constexpr float kInternalResistance = 0.04f;
constexpr float kOcvFull = 6.f * 4.2f;    // 25.2 V
constexpr float kOcv80 = 6.f * 3.96f;     // 23.76 V at SOC 0.8
} // namespace

TEST(BatteryLeakModel, ValidatesLeakResistance)
{
	EXPECT_TRUE(isValidLeakResistance(5.f));
	EXPECT_TRUE(isValidLeakResistance(2.5f));
	EXPECT_FALSE(isValidLeakResistance(0.f));
	EXPECT_FALSE(isValidLeakResistance(-1.f));
	EXPECT_FALSE(isValidLeakResistance(NAN));
	EXPECT_FALSE(isValidLeakResistance(INFINITY));
}

TEST(BatteryLeakModel, LeakCurrentExistsWithoutMotorLoad)
{
	// no motor load: V_meas = OCV, I_meas = 0
	const float r_leak = 5.f;
	const auto res = applyLeak(kOcvFull, 0.f, kInternalResistance, r_leak);

	ASSERT_TRUE(res.valid);
	EXPECT_NEAR(res.voltage_v, kOcvFull * r_leak / (kInternalResistance + r_leak), 1e-4f);
	EXPECT_NEAR(res.current_a, res.voltage_v / r_leak, 1e-5f);
	EXPECT_NEAR(res.motor_current_a, 0.f, 1e-6f);
}

TEST(BatteryLeakModel, MotorAndLeakCurrentsAreConsistent)
{
	// motor power 500 W at SOC 0.8, measured operating point without leak
	const float p = 500.f;
	const float i_meas = (kOcv80 - sqrtf(kOcv80 * kOcv80 - 4.f * kInternalResistance * p)) / (2.f * kInternalResistance);
	const float v_meas = kOcv80 - kInternalResistance * i_meas;
	ASSERT_NEAR(v_meas * i_meas, p, 1e-2f);

	const float r_leak = 5.f;
	const auto res = applyLeak(v_meas, i_meas, kInternalResistance, r_leak);

	ASSERT_TRUE(res.valid);
	EXPECT_NEAR(res.ocv_v, kOcv80, 1e-4f);
	EXPECT_NEAR(res.current_a, p / res.voltage_v + res.voltage_v / r_leak, 1e-3f);
	EXPECT_NEAR(res.voltage_v, res.ocv_v - kInternalResistance * res.current_a, 1e-3f); // Kirchhoff
	EXPECT_NEAR(res.motor_current_a * res.voltage_v, p, 1e-2f);  // motor power unchanged
	EXPECT_LT(res.voltage_v, v_meas);
	EXPECT_GT(res.current_a, i_meas);
}

TEST(BatteryLeakModel, ZeroInternalResistanceMaintainsCurrentBalance)
{
	const float v = kOcv80 - 0.f;
	const float p = 300.f;
	const auto res = applyLeak(v, p / v, 0.f, 10.f);

	ASSERT_TRUE(res.valid);
	EXPECT_NEAR(res.voltage_v, res.ocv_v, 1e-5f);
	EXPECT_NEAR(res.current_a, p / res.voltage_v + res.voltage_v / 10.f, 1e-4f);
}

TEST(BatteryLeakModel, SevereLeakWithoutMotorHasConsistentCurrent)
{
	const float r_leak = 0.2f;
	const auto res = applyLeak(kOcv80, 0.f, kInternalResistance, r_leak);

	ASSERT_TRUE(res.valid);
	EXPECT_NEAR(res.current_a, res.voltage_v / r_leak, 1e-4f);
	EXPECT_NEAR(res.voltage_v, res.ocv_v - kInternalResistance * res.current_a, 1e-4f);
}

TEST(BatteryLeakModel, VeryLargeLeakResistanceReturnsMeasurement)
{
	// firmware specific: R_leak -> infinity must reproduce the leak-free measurement
	const float v = 22.5f;
	const float i = 20.f;
	const auto res = applyLeak(v, i, kInternalResistance, 1e9f);

	ASSERT_TRUE(res.valid);
	EXPECT_NEAR(res.voltage_v, v, 1e-3f);
	EXPECT_NEAR(res.current_a, i, 1e-3f);
}

TEST(BatteryLeakModel, PowerAboveTransferableMaximumIsCapped)
{
	// mathematical cap of the plugin keeps the solve real.
	// Measured point at the maximum power point without leak (V = OCV/2, OCV = 24 V):
	// P = 3600 W > OCV^2 / (4 R k) = 3333 W with k = 1 + 0.04/0.5
	const auto res = applyLeak(12.f, 300.f, 0.04f, 0.5f);

	ASSERT_TRUE(res.valid);
	EXPECT_TRUE(res.power_limited);
	EXPECT_TRUE(PX4_ISFINITE(res.voltage_v));
	EXPECT_TRUE(PX4_ISFINITE(res.current_a));
	EXPECT_NEAR(res.voltage_v, res.ocv_v / (2.f * (1.f + 0.04f / 0.5f)), 1e-3f);
}

TEST(BatteryLeakModel, InvalidInputsReturnMeasurement)
{
	auto res = applyLeak(22.f, 10.f, kInternalResistance, 0.f);
	EXPECT_FALSE(res.valid);
	EXPECT_FLOAT_EQ(res.voltage_v, 22.f);
	EXPECT_FLOAT_EQ(res.current_a, 10.f);

	res = applyLeak(NAN, 10.f, kInternalResistance, 5.f);
	EXPECT_FALSE(res.valid);

	res = applyLeak(22.f, INFINITY, kInternalResistance, 5.f);
	EXPECT_FALSE(res.valid);

	res = applyLeak(22.f, 10.f, -0.1f, 5.f);
	EXPECT_FALSE(res.valid);
}

TEST(BatteryLeakModel, NegativeCurrentIsTreatedAsNoMotorPower)
{
	// regeneration/charging is not part of the plugin model: motor power clamped to 0
	const auto res = applyLeak(24.f, -2.f, kInternalResistance, 5.f);
	ASSERT_TRUE(res.valid);
	EXPECT_NEAR(res.motor_current_a, 0.f, 1e-6f);
	EXPECT_NEAR(res.current_a, res.voltage_v / 5.f, 1e-5f);
}
