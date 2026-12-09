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
 * Minimum motor effectiveness / capability.
 *
 * Lower bound for injected motor loss of effectiveness, rotor-speed loss and
 * rotor-speed limit (fraction of nominal). Commands below are rejected.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.05
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MOT_EFF_MIN, 0.5f);

/**
 * Nominal motor time constant.
 *
 * Identified first-order time constant of the real motor/propeller. An injected
 * response lag specifies the total time constant (as in the Gazebo motor fault
 * plugin) and must be at least this value; the firmware adds tau - FI_MOT_TAU_NOM
 * in series to the real motor dynamics.
 * Default: max(time_constant_up, time_constant_down) of the SciDom model.
 *
 * @unit s
 * @min 0.0
 * @max 0.5
 * @decimal 4
 * @increment 0.001
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MOT_TAU_NOM, 0.025f);

/**
 * Maximum injected motor response-lag time constant.
 *
 * @unit s
 * @min 0.0
 * @max 2.0
 * @decimal 3
 * @increment 0.01
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MOT_TAU_MAX, 0.5f);

/**
 * Maximum injected motor dead time.
 *
 * Additionally limited by the mixer ring buffer (0.25 s).
 *
 * @unit s
 * @min 0.0
 * @max 0.25
 * @decimal 3
 * @increment 0.005
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MOT_DT_MAX, 0.25f);

/**
 * Maximum injected gyro bias per axis.
 *
 * @unit rad/s
 * @min 0.0
 * @max 1.0
 * @decimal 3
 * @increment 0.01
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_GYR_BIAS_MAX, 0.2f);

/**
 * Maximum GPS spoofing velocity.
 *
 * @unit m/s
 * @min 0.0
 * @max 20.0
 * @decimal 1
 * @increment 0.5
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_GPS_SPF_VMAX, 5.0f);

/**
 * Minimum battery leak resistance.
 *
 * Smaller resistance means a larger leakage current. Commands below are rejected.
 *
 * @unit Ohm
 * @min 0.1
 * @max 1000.0
 * @decimal 2
 * @increment 0.5
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_BAT_RLK_MIN, 2.0f);

/**
 * Maximum fault duration.
 *
 * Faults are cleared automatically after this time. A command with duration 0
 * (until cleared) is limited to this value. Set to 0 to allow unlimited faults.
 *
 * @unit s
 * @min 0.0
 * @max 600.0
 * @decimal 1
 * @increment 1
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_DUR_MAX, 30.0f);

/**
 * Clear all injected faults on disarm.
 *
 * @boolean
 * @group Fault Injection
 */
PARAM_DEFINE_INT32(FI_DISARM_CLR, 1);

/**
 * Allow fault injection while disarmed.
 *
 * Only for ground tests. Note: a gyro bias injected while disarmed can be
 * learned by the gyro calibration as an offset.
 *
 * @boolean
 * @group Fault Injection
 */
PARAM_DEFINE_INT32(FI_ALLOW_DISARM, 0);

/**
 * Route external MAVLink battery measurements through the Battery library.
 *
 * SITL comparison only (Gazebo battery model via the ADP Battery Bridge).
 * When enabled, BATTERY_STATUS messages received over MAVLink are not
 * published directly as battery_status. Their voltage and current are fed into
 * a Battery instance (index 1, BAT1_* parameters) instead, exactly like a real
 * power module. State of charge, warnings and the battery leak hook are then
 * computed by PX4 itself. Stop the SITL battery_simulator (SIM_BAT_ENABLE = 0)
 * so that only one battery source exists.
 *
 * @boolean
 * @group Fault Injection
 */
PARAM_DEFINE_INT32(FI_BAT_EXT, 0);
