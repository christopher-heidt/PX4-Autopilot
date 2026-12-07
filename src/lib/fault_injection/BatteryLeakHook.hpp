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
 * @file BatteryLeakHook.hpp
 *
 * Glue between fault_injection_state and lib/battery: replaces the measured battery
 * voltage/current by the values of the Rint + leak-resistance model of the ADP Gazebo
 * battery plugin (BatteryLeakModel). Only the measurement seen by PX4 is changed.
 *
 * Without a current sensor (current < 0, e.g. -1 = not available) only the terminal
 * voltage drop of the leak is emulated (no motor load known) and the current stays
 * "not available", as a real vehicle without current sensor would not see the leak current.
 */

#pragma once

#include "BatteryLeakModel.hpp"

#include <uORB/Subscription.hpp>
#include <uORB/topics/fault_injection_state.h>

namespace fault_injection
{

class BatteryLeakHook
{
public:
	/**
	 * @param battery_index 1-based battery index (BATn)
	 * @param voltage_v measured voltage (in), faulted voltage (out)
	 * @param current_a measured current (in), faulted current (out)
	 * @param pack_internal_resistance_ohm R_cell * n_cells
	 * @return true if a leak is active and the values were modified
	 */
	bool apply(int battery_index, float &voltage_v, float &current_a, float pack_internal_resistance_ohm);

	/** Last model result (for logging / status). */
	const battery::LeakResult &lastResult() const { return _last; }

private:
	uORB::Subscription _state_sub{ORB_ID(fault_injection_state)};
	fault_injection_state_s _state{};
	bool _have_state{false};
	battery::LeakResult _last{};
};

} // namespace fault_injection
