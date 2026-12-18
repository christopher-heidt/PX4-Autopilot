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
 * @file fault_injection_safety_params.c
 *
 * Parameters of the safety concept for fault-injection flight tests
 * ("Ablauf beim Flugversuch", blocks 3 to 5 and the abort layer).
 *
 * The values for a flight test are set in params/sicherheitskonzept.params,
 * together with the FI_* fault limits and the PX4 parameters the concept relies on.
 */

/**
 * Enable the safety concept.
 *
 * Monitors the vehicle while a fault is injected (reset switch, attitude watchdog,
 * PX4 failsafes), clears all faults on any trigger, switches to a stabilizing mode
 * and locks new faults until disarm. The abort layer (FI_ABT_*) is independent of
 * this switch.
 *
 * Disable only for simulation series that must run into the crash.
 *
 * @boolean
 * @group Fault Injection Safety
 */
PARAM_DEFINE_INT32(FI_SAF_EN, 1);

/**
 * Reset switch channel.
 *
 * AUX channel of manual_control_setpoint (mapped with RC_MAP_AUXn) used as the
 * pilot's reset switch. A rising edge above 0.5 clears all faults.
 *
 * @value 0 Disabled
 * @value 1 AUX1
 * @value 2 AUX2
 * @value 3 AUX3
 * @value 4 AUX4
 * @value 5 AUX5
 * @value 6 AUX6
 * @min 0
 * @max 6
 * @group Fault Injection Safety
 */
PARAM_DEFINE_INT32(FI_RST_AUX, 0);

/**
 * Attitude watchdog: maximum tilt.
 *
 * Estimated tilt (angle between body z axis and vertical). Note: an IMU fault
 * falsifies the estimated attitude (simulation: up to 16 deg too small).
 * 0 disables the check.
 *
 * @unit deg
 * @min 0
 * @max 90
 * @decimal 1
 * @increment 1
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_TILT, 30.f);

/**
 * Attitude watchdog: maximum attitude tracking error.
 *
 * Rotation angle between estimated attitude and attitude setpoint. Only checked
 * while attitude control is active and the setpoint is fresh. 0 disables the check.
 *
 * @unit deg
 * @min 0
 * @max 180
 * @decimal 1
 * @increment 1
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_ATT_ERR, 15.f);

/**
 * Attitude watchdog: maximum rate tracking error.
 *
 * Norm of the difference between angular velocity and rate setpoint. Only checked
 * while rate control is active and the setpoint is fresh. 0 disables the check.
 *
 * @unit deg/s
 * @min 0
 * @max 1000
 * @decimal 0
 * @increment 5
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_RATE_ERR, 60.f);

/**
 * Attitude watchdog: maximum ground speed.
 *
 * Horizontal ground speed from the raw GPS (sensor_gps), which the GPS fault hook
 * does not modify. PX4 itself has no velocity failsafe. Does not help with a real
 * GPS failure. 0 disables the check.
 *
 * @unit m/s
 * @min 0
 * @max 30
 * @decimal 1
 * @increment 0.5
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_VEL_MAX, 3.f);

/**
 * Attitude watchdog: maximum sink rate.
 *
 * Downward speed from the raw GPS (sensor_gps vel_d). Catches the loss of thrust of
 * motor faults on all motors (the vehicle falls without tilting, simulation 17.12.2026:
 * rotor-speed loss 0.45 on all motors falls 5 m in under 2 s). Must lie above the
 * normal descent speed MPC_Z_VEL_MAX_DN. 0 disables the check.
 *
 * @unit m/s
 * @min 0
 * @max 10
 * @decimal 1
 * @increment 0.5
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_VZ_MAX, 2.f);

/**
 * Attitude watchdog: maximum tilt of the reference EKF.
 *
 * Needs multi-EKF (EKF2_MULTI_IMU >= 2, SENS_IMU_MODE = 0) and a gyro fault on a single
 * IMU. The tilt is taken from an EKF2 instance running on another IMU, so it is not
 * falsified by the injected gyro bias. Without such an instance the check is skipped.
 * The tilt kill (FI_ABT_TILT) also uses this tilt when available.
 * 0 disables the check.
 *
 * @unit deg
 * @min 0
 * @max 90
 * @decimal 0
 * @increment 1
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_REF_TILT, 12.f);

/**
 * Attitude watchdog: trigger time.
 *
 * Tilt, attitude error, rate error and velocity must exceed their limit for at
 * least this time.
 *
 * @unit s
 * @min 0
 * @max 5
 * @decimal 2
 * @increment 0.05
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_TRIG_T, 0.3f);

/**
 * Clear faults on a PX4 failsafe.
 *
 * Triggers on vehicle_status.failsafe, the failure detector and RC loss.
 *
 * @boolean
 * @group Fault Injection Safety
 */
PARAM_DEFINE_INT32(FI_SAF_FS, 1);

/**
 * Clear faults on a battery warning.
 *
 * Triggers on battery_status.warning >= LOW of any connected battery.
 *
 * @boolean
 * @group Fault Injection Safety
 */
PARAM_DEFINE_INT32(FI_SAF_BAT, 1);

/**
 * Clear faults when the pilot moves the sticks.
 *
 * Only in autonomous modes (offboard, auto), where stick input means the pilot
 * takes over (see COM_RC_OVERRIDE). In manual modes stick input is normal flying.
 *
 * @boolean
 * @group Fault Injection Safety
 */
PARAM_DEFINE_INT32(FI_SAF_STICK, 1);

/**
 * Stabilizing mode after a trigger.
 *
 * Mode requested after the faults were cleared. Stabilized needs a pilot with RC:
 * without valid manual control Hold is requested instead. Hold needs a reliable
 * position estimate.
 *
 * @value 0 Keep current mode
 * @value 1 Stabilized
 * @value 2 Hold
 * @group Fault Injection Safety
 */
PARAM_DEFINE_INT32(FI_SAF_MODE, 1);

/**
 * Calm criterion: maximum attitude error.
 *
 * Roll/pitch tracking error of the stabilizing mode (estimator and controller have
 * settled). The tilt itself may be large while Hold flies back. Without attitude
 * setpoint the tilt is used instead.
 *
 * @unit deg
 * @min 0
 * @max 90
 * @decimal 1
 * @increment 1
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_CALM_ATT, 10.f);

/**
 * Calm criterion: maximum angular rate.
 *
 * @unit deg/s
 * @min 0
 * @max 500
 * @decimal 0
 * @increment 5
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_CALM_RATE, 20.f);

/**
 * Calm criterion: time.
 *
 * Attitude error and rate must stay below the calm limits for this time before the vehicle
 * is reported as calm and handed over to the pilot.
 *
 * @unit s
 * @min 0
 * @max 30
 * @decimal 1
 * @increment 0.5
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_CALM_T, 2.f);

/**
 * EKF tilt uncertainty after a gyro fault is cleared.
 *
 * A cleared gyro bias leaves the attitude error it has integrated in the estimate.
 * ekf2 raises its roll/pitch uncertainty to this value when the gyro fault ends, so
 * that velocity and position fusion re-level the filter within seconds.
 * 0 disables it.
 *
 * @unit deg
 * @min 0
 * @max 60
 * @decimal 0
 * @increment 1
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_SAF_EKF_TILT, 20.f);

/**
 * Lock new faults until disarm.
 *
 * After a trigger, new fault commands are rejected until the vehicle is disarmed.
 *
 * @boolean
 * @group Fault Injection Safety
 */
PARAM_DEFINE_INT32(FI_SAF_LOCK, 1);

/**
 * Abort: kill tilt.
 *
 * Force disarm (motors off) when the estimated tilt exceeds this angle in flight,
 * independent of injected faults and of FI_SAF_EN. 0 disables the abort.
 *
 * @unit deg
 * @min 0
 * @max 180
 * @decimal 1
 * @increment 5
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_ABT_TILT, 60.f);

/**
 * Abort: kill tilt time.
 *
 * @unit s
 * @min 0
 * @max 5
 * @decimal 2
 * @increment 0.05
 * @group Fault Injection Safety
 */
PARAM_DEFINE_FLOAT(FI_ABT_TILT_T, 0.3f);

/**
 * Abort: emergency stop (placeholder).
 *
 * Reserved for the emergency stop with its own transmitter. Not implemented yet,
 * the hardware and the integration (e.g. FD_EXT_ATS_EN) are still a team decision.
 * Has no effect.
 *
 * @boolean
 * @group Fault Injection Safety
 */
PARAM_DEFINE_INT32(FI_ABT_ESTOP, 0);

/**
 * Abort: geofence kill (placeholder).
 *
 * Reserved for the geofence kill on raw GPS (sensor_gps). Not implemented yet,
 * still a team decision. Has no effect.
 *
 * @boolean
 * @group Fault Injection Safety
 */
PARAM_DEFINE_INT32(FI_ABT_GF, 0);
