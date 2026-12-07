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

#include "MotorFaultHook.hpp"

#include <math.h>

#include <px4_platform_common/defines.h>

namespace fault_injection
{

MotorFaultHook::MotorFaultHook()
{
	_param_tau_nom = param_find("FI_MOT_TAU_NOM");
	updateParams();
}

void MotorFaultHook::updateParams()
{
	float tau = _tau_nominal_s;

	if (_param_tau_nom != PARAM_INVALID && param_get(_param_tau_nom, &tau) == PX4_OK && PX4_ISFINITE(tau)) {
		_tau_nominal_s = fmaxf(tau, 0.f);
	}
}

void MotorFaultHook::apply(float control[], int num_controls, hrt_abstime now)
{
	if (_parameter_update_sub.updated()) {
		parameter_update_s update;
		_parameter_update_sub.copy(&update);
		updateParams();
	}

	if (_state_sub.update(&_state)) {
		_have_state = true;
	}

	// fault_injection not running: nothing to do, commands untouched
	if (!_have_state) {
		return;
	}

	// Always run the chain (it passes inactive motors through bit-exactly) so that its
	// dynamic states stay synchronized and activating a lag/dead time causes no jump.
	_chain.apply(control, num_controls, _state, _tau_nominal_s, now);
}

} // namespace fault_injection
