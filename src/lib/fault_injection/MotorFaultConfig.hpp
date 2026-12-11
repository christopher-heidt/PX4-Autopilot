/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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
 * @file MotorFaultConfig.hpp
 *
 * Compile-time switches for the individual motor faults (one per stage of the
 * MotorFaultChain) and the debug topic. Every switch is 1 (compiled in) or 0
 * (compiled out) and is used with #if in the chain, the hook and the module:
 *
 *   FI_MOTOR_ROTOR_SPEED_LOSS   CONFIG_FAULT_INJECTION_MOTOR_ROTOR_SPEED_LOSS
 *   FI_MOTOR_ROTOR_SPEED_LIMIT  CONFIG_FAULT_INJECTION_MOTOR_ROTOR_SPEED_LIMIT
 *   FI_MOTOR_DEAD_TIME          CONFIG_FAULT_INJECTION_MOTOR_DEAD_TIME
 *   FI_MOTOR_RESPONSE_LAG       CONFIG_FAULT_INJECTION_MOTOR_RESPONSE_LAG
 *   FI_MOTOR_LOE                CONFIG_FAULT_INJECTION_MOTOR_LOE
 *   FI_MOTOR_DEBUG              CONFIG_FAULT_INJECTION_MOTOR_DEBUG
 *
 * How to switch a fault off:
 * - for a board: "# CONFIG_FAULT_INJECTION_MOTOR_DEAD_TIME is not set" in the
 *   .px4board file (or make <board> boardconfig), then rebuild
 * - quickly while debugging: define the macro before this header is included,
 *   e.g. -DFI_MOTOR_DEAD_TIME=0, or edit the defaults below
 *
 * Without any board configuration of the fault_injection module (unit tests),
 * every fault is compiled in.
 */

#pragma once

#ifndef FI_MOTOR_ROTOR_SPEED_LOSS
#  if !defined(CONFIG_MODULES_FAULT_INJECTION) || defined(CONFIG_FAULT_INJECTION_MOTOR_ROTOR_SPEED_LOSS)
#    define FI_MOTOR_ROTOR_SPEED_LOSS 1
#  else
#    define FI_MOTOR_ROTOR_SPEED_LOSS 0
#  endif
#endif

#ifndef FI_MOTOR_ROTOR_SPEED_LIMIT
#  if !defined(CONFIG_MODULES_FAULT_INJECTION) || defined(CONFIG_FAULT_INJECTION_MOTOR_ROTOR_SPEED_LIMIT)
#    define FI_MOTOR_ROTOR_SPEED_LIMIT 1
#  else
#    define FI_MOTOR_ROTOR_SPEED_LIMIT 0
#  endif
#endif

#ifndef FI_MOTOR_DEAD_TIME
#  if !defined(CONFIG_MODULES_FAULT_INJECTION) || defined(CONFIG_FAULT_INJECTION_MOTOR_DEAD_TIME)
#    define FI_MOTOR_DEAD_TIME 1
#  else
#    define FI_MOTOR_DEAD_TIME 0
#  endif
#endif

#ifndef FI_MOTOR_RESPONSE_LAG
#  if !defined(CONFIG_MODULES_FAULT_INJECTION) || defined(CONFIG_FAULT_INJECTION_MOTOR_RESPONSE_LAG)
#    define FI_MOTOR_RESPONSE_LAG 1
#  else
#    define FI_MOTOR_RESPONSE_LAG 0
#  endif
#endif

#ifndef FI_MOTOR_LOE
#  if !defined(CONFIG_MODULES_FAULT_INJECTION) || defined(CONFIG_FAULT_INJECTION_MOTOR_LOE)
#    define FI_MOTOR_LOE 1
#  else
#    define FI_MOTOR_LOE 0
#  endif
#endif

#ifndef FI_MOTOR_DEBUG
#  if !defined(CONFIG_MODULES_FAULT_INJECTION) || defined(CONFIG_FAULT_INJECTION_MOTOR_DEBUG)
#    define FI_MOTOR_DEBUG 1
#  else
#    define FI_MOTOR_DEBUG 0
#  endif
#endif
