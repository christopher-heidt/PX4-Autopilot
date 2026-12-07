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
 * Ported from the IMU fault model tests in adp_anomaly_integration,
 * plus instance selection of the firmware.
 */

#include <gtest/gtest.h>

#include "GyroFaultModel.hpp"

using namespace fault_injection::gyro;
using matrix::Vector3f;

TEST(GyroFaultModel, AddsConstantGyroBias)
{
	const Vector3f out = applyGyroBias(Vector3f{1.f, -2.f, 3.f}, Vector3f{0.1f, 0.2f, -0.3f});
	EXPECT_FLOAT_EQ(out(0), 1.1f);
	EXPECT_FLOAT_EQ(out(1), -1.8f);
	EXPECT_FLOAT_EQ(out(2), 2.7f);
}

TEST(GyroFaultModel, ZeroBiasIsInactive)
{
	EXPECT_FALSE(isActive(Vector3f{}));
}

TEST(GyroFaultModel, NonzeroBiasIsActive)
{
	EXPECT_TRUE(isActive(Vector3f{0.f, 0.01f, 0.f}));
}

TEST(GyroFaultModel, BiasOnlyForSelectedInstance)
{
	fault_injection_state_s s{};
	s.enabled = true;
	s.imu_instance = 1;
	s.gyro_bias[0] = 0.05f;

	EXPECT_FLOAT_EQ(biasForInstance(s, 1)(0), 0.05f);
	EXPECT_FLOAT_EQ(biasForInstance(s, 0)(0), 0.f);
	EXPECT_FLOAT_EQ(biasForInstance(s, 2)(0), 0.f);
}

TEST(GyroFaultModel, AllInstancesAndDisabled)
{
	fault_injection_state_s s{};
	s.enabled = true;
	s.imu_instance = INSTANCE_ALL;
	s.gyro_bias[2] = -0.1f;

	EXPECT_FLOAT_EQ(biasForInstance(s, 0)(2), -0.1f);
	EXPECT_FLOAT_EQ(biasForInstance(s, 3)(2), -0.1f);

	s.enabled = false;
	EXPECT_FLOAT_EQ(biasForInstance(s, 0)(2), 0.f);

	// no fault: instance 255 with zero bias
	s.enabled = true;
	s.gyro_bias[2] = 0.f;
	EXPECT_FALSE(isActive(biasForInstance(s, 0)));

	s.gyro_bias[2] = NAN;
	EXPECT_FALSE(isActive(biasForInstance(s, 0)));
}

TEST(GyroFifoBiasQuantizer, MeanBiasIsExactBelowOneLsb)
{
	// firmware specific: 0.3 LSB bias on integer FIFO samples
	FifoBiasQuantizer q;
	const float bias[3] {0.3f, -0.3f, 2.5f};
	int64_t sum[3] {};
	const int N = 1000;

	for (int k = 0; k < N; k++) {
		int16_t x = 100, y = -100, z = 0;
		q.apply(&x, &y, &z, 1, bias);
		sum[0] += x - 100;
		sum[1] += y + 100;
		sum[2] += z;
	}

	EXPECT_NEAR(sum[0] / (double)N, 0.3, 1e-3);
	EXPECT_NEAR(sum[1] / (double)N, -0.3, 1e-3);
	EXPECT_NEAR(sum[2] / (double)N, 2.5, 1e-3);
}

TEST(GyroFifoBiasQuantizer, SaturatesAtInt16Range)
{
	FifoBiasQuantizer q;
	const float bias[3] {100.f, -100.f, 0.f};
	int16_t x[2] {32760, 0};
	int16_t y[2] {-32760, 0};
	int16_t z[2] {5, 5};
	q.apply(x, y, z, 2, bias);
	EXPECT_EQ(x[0], 32767);
	EXPECT_EQ(y[0], -32768);
	EXPECT_EQ(x[1], 100);   // no residual carried over from saturation
	EXPECT_EQ(y[1], -100);
	EXPECT_EQ(z[0], 5);
}
