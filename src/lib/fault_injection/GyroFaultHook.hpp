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
 * @file GyroFaultHook.hpp
 *
 * Glue between fault_injection_state and the places where sensor_gyro is created
 * (PX4Gyroscope for real IMU drivers and SIH, GZBridge for Gazebo SITL).
 *
 * The injected bias is specified in the PX4 body frame FRD (as in the Gazebo IMU fault
 * plugin). sensor_gyro is published in the sensor frame; the body frame is obtained later
 * by calibration::Gyroscope::Correct(): omega_body = R * (omega_sensor - offset), with
 * R = SENS_BOARD_ROT/level adjustment * CAL_GYROx_ROT. The bias is therefore rotated back:
 *   bias_sensor = R^T * bias_body
 * so that the corrected body-frame rate contains exactly bias_body.
 */

#pragma once

#include "GyroFaultModel.hpp"

#include <lib/sensor_calibration/Gyroscope.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/fault_injection_state.h>
#include <uORB/topics/parameter_update.h>

namespace fault_injection
{

class GyroFaultHook
{
public:
	/**
	 * Update and return the bias for this gyro.
	 * @param device_id sensor_gyro device id
	 * @param instance sensor_gyro uORB instance (= IMU_ID of the fault command), < 0 if not yet advertised
	 * @param bias_sensor bias in the sensor frame [rad/s] (zero if inactive)
	 * @return true if a bias is active for this gyro
	 */
	bool update(uint32_t device_id, int instance, matrix::Vector3f &bias_sensor);

private:
	uORB::Subscription _state_sub{ORB_ID(fault_injection_state)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1000000};

	fault_injection_state_s _state{};
	bool _have_state{false};

	calibration::Gyroscope _calibration{};
	uint32_t _device_id{0};

	matrix::Vector3f _bias_sensor{};
	bool _active{false};
	bool _dirty{true};
};

} // namespace fault_injection
