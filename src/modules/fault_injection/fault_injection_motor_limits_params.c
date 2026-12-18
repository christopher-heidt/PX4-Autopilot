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
 * @file fault_injection_motor_limits_params.c
 *
 * Stability limits of the motor faults ("Motor-Stabilitaetsgrenzen", FI_MST_*).
 *
 * Source: simulation series "Stabilitaetsgrenzen der Motor-Faults (PX4-Hooks)",
 * SciDom SITL (Gazebo), 397 fault tests, 14./15.12.2026. Each value is the most severe
 * value after which the vehicle still stabilized (hover 5 m, Position mode, 10 s fault),
 * WITHOUT safety margin. The single-motor value is the worst of motors 0 to 3.
 *
 * A command beyond the limit, or a second motor fault while one is active, is only
 * reported (FI_MST_EN = 0) or rejected (FI_MST_EN = 1).
 * The absolute ranges FI_MOT_EFF_MIN, FI_MOT_TAU_MAX and FI_MOT_DT_MAX still apply.
 */

/**
 * Motor stability limits: action beyond the limit.
 *
 * What happens to a motor fault command whose value lies beyond the FI_MST_* stability
 * limit, and to a second motor fault while one is already active (the limits hold for
 * one fault at a time; combinations can be unstable). Warn only: the fault is accepted and a warning is sent (testing phase, the safety
 * concept must then abort the fault). Reject: the command is rejected like an out-of-range
 * value (flight tests).
 *
 * @value 0 Warn only
 * @value 1 Reject
 * @group Fault Injection
 */
PARAM_DEFINE_INT32(FI_MST_EN, 0);

/**
 * Stability limit rotor-speed loss, single motor.
 *
 * Smallest rotor-speed effectiveness that is still stable on one motor (worst motor: M1).
 *
 * @min 0.0
 * @max 1.0
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_RSL, 0.712f);

/**
 * Stability limit rotor-speed loss, all motors.
 *
 * Smallest rotor-speed effectiveness that is still stable on all motors at once
 * (limited by loss of altitude).
 *
 * @min 0.0
 * @max 1.0
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_RSL_A, 0.538f);

/**
 * Stability limit loss of effectiveness, single motor.
 *
 * Smallest thrust effectiveness that is still stable on one motor (worst motor: M1/M2).
 *
 * @min 0.0
 * @max 1.0
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_LOE, 0.425f);

/**
 * Stability limit loss of effectiveness, all motors.
 *
 * Smallest thrust effectiveness that is still stable on all motors at once.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_LOE_A, 0.613f);

/**
 * Stability limit rotor-speed limit, single motor.
 *
 * Smallest rotor-speed capability that is still stable on one motor.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_LIM, 0.5f);

/**
 * Stability limit rotor-speed limit, all motors.
 *
 * Smallest rotor-speed capability that is still stable on all motors at once.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_LIM_A, 0.5f);

/**
 * Stability limit dead time, single motor.
 *
 * Largest dead time that is still stable on one motor (worst motor: M3).
 *
 * @unit s
 * @min 0.0
 * @max 0.25
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_DT, 0.145f);

/**
 * Stability limit dead time, all motors.
 *
 * Largest dead time that is still stable on all motors at once.
 *
 * @unit s
 * @min 0.0
 * @max 0.25
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_DT_A, 0.02f);

/**
 * Stability limit response lag, single motor.
 *
 * Largest time constant tau (up and down) that is still stable on one motor (worst motor: M0).
 *
 * @unit s
 * @min 0.0
 * @max 2.0
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_TAU, 0.375f);

/**
 * Stability limit response lag, all motors.
 *
 * Largest time constant tau (up and down) that is still stable on all motors at once.
 *
 * @unit s
 * @min 0.0
 * @max 2.0
 * @decimal 3
 * @group Fault Injection
 */
PARAM_DEFINE_FLOAT(FI_MST_TAU_A, 0.125f);
