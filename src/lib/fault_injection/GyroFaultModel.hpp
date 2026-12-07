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
 * @file GyroFaultModel.hpp
 *
 * IMU gyro bias, ported from the ADP Gazebo IMU fault plugin
 * (adp_anomaly_integration):
 *   omega_faulted = omega_raw + bias      (PX4 body frame FRD, selected IMU only)
 */

#pragma once

#include <math.h>
#include <stdint.h>

#include <matrix/math.hpp>
#include <uORB/topics/fault_injection_state.h>

namespace fault_injection
{
namespace gyro
{

static constexpr uint8_t INSTANCE_NONE = 255;   // FaultInjectionState.imu_instance: no IMU fault
static constexpr uint8_t INSTANCE_ALL = 255;    // FaultInjectionCommand.INSTANCE_ALL

// imu_fault_model::IsFinite()
inline bool isFinite(const matrix::Vector3f &bias)
{
	return PX4_ISFINITE(bias(0)) && PX4_ISFINITE(bias(1)) && PX4_ISFINITE(bias(2));
}

// imu_fault_model::IsActive(): any axis above tolerance
inline bool isActive(const matrix::Vector3f &bias, float tolerance = 0.f)
{
	return fabsf(bias(0)) > tolerance || fabsf(bias(1)) > tolerance || fabsf(bias(2)) > tolerance;
}

// imu_fault_model::ApplyGyroBias()
inline matrix::Vector3f applyGyroBias(const matrix::Vector3f &omega, const matrix::Vector3f &bias)
{
	return omega + bias;
}

/**
 * Bias that applies to the gyro with the given sensor_gyro instance, zero if none.
 * The module stores "all IMUs" as imu_instance = 255 together with a non-zero bias;
 * no fault is imu_instance = 255 with a zero bias.
 */
inline matrix::Vector3f biasForInstance(const fault_injection_state_s &state, uint8_t gyro_instance)
{
	const matrix::Vector3f bias{state.gyro_bias};

	if (!state.enabled || !isFinite(bias) || !isActive(bias)) {
		return matrix::Vector3f{};
	}

	if (state.imu_instance == INSTANCE_ALL || state.imu_instance == gyro_instance) {
		return bias;
	}

	return matrix::Vector3f{};
}

/**
 * Adds a (fractional) bias to integer FIFO samples (sensor_gyro_fifo, raw LSB).
 * The rounding residual is carried over to the next sample (first-order sigma-delta),
 * so the mean bias is exact even when it is smaller than one LSB. Values saturate at
 * the int16 range; no residual is accumulated while saturated.
 */
class FifoBiasQuantizer
{
public:
	void reset() { _residual[0] = _residual[1] = _residual[2] = 0.f; }

	/** @param bias_lsb bias per axis in raw sensor units (LSB) */
	void apply(int16_t *x, int16_t *y, int16_t *z, int n, const float bias_lsb[3])
	{
		for (int i = 0; i < n; i++) {
			x[i] = addSaturated(x[i], bias_lsb[0], _residual[0]);
			y[i] = addSaturated(y[i], bias_lsb[1], _residual[1]);
			z[i] = addSaturated(z[i], bias_lsb[2], _residual[2]);
		}
	}

private:
	static int16_t addSaturated(int16_t value, float add, float &residual)
	{
		const float target = static_cast<float>(value) + add + residual;
		const float clamped = fminf(fmaxf(roundf(target), -32768.f), 32767.f);
		residual = target - clamped;

		if (fabsf(residual) > 1.f) {
			residual = 0.f;
		}

		return static_cast<int16_t>(clamped);
	}

	float _residual[3] {};
};

} // namespace gyro
} // namespace fault_injection
