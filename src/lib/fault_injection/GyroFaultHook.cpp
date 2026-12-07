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

#include "GyroFaultHook.hpp"

#include <math.h>

namespace fault_injection
{

bool GyroFaultHook::update(uint32_t device_id, int instance, matrix::Vector3f &bias_sensor)
{
	if (_parameter_update_sub.updated()) {
		parameter_update_s update;
		_parameter_update_sub.copy(&update);

		if (_device_id != 0) {
			_calibration.ParametersUpdate();   // SENS_BOARD_ROT / CAL_GYROx_ROT may have changed
		}

		_dirty = true;
	}

	if (device_id != _device_id && device_id != 0) {
		_device_id = device_id;
		_calibration.set_device_id(device_id);   // loads the calibration incl. rotation
		_dirty = true;
	}

	if (_state_sub.update(&_state)) {
		_have_state = true;
		_dirty = true;
	}

	if (_dirty) {
		_dirty = false;
		_active = false;
		_bias_sensor.zero();

		if (_have_state && instance >= 0 && instance < 255) {
			const matrix::Vector3f bias_body = gyro::biasForInstance(_state, static_cast<uint8_t>(instance));

			if (gyro::isActive(bias_body)) {
				_bias_sensor = _calibration.rotation().T() * bias_body;
				_active = true;
			}
		}
	}

	bias_sensor = _bias_sensor;
	return _active;
}

} // namespace fault_injection
