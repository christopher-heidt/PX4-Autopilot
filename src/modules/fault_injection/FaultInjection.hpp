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
 * @file FaultInjection.hpp
 *
 * Central fault-injection manager for flight tests.
 *
 * Receives fault_injection_command, validates it against the model validity
 * ranges of the ADP Gazebo fault plugins and the FI_* safety limits, handles
 * durations and clear-on-disarm, and publishes the active fault set as
 * fault_injection_state. The faults themselves are applied by small hooks in
 * the mixer, gyro driver, GPS selection and battery library.
 */

#pragma once

#include <drivers/drv_hrt.h>
#include <lib/fault_injection/MotorFaultConfig.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/fault_injection_command.h>
#include <uORB/topics/fault_injection_state.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_status.h>

using namespace time_literals;

class FaultInjection : public ModuleBase<FaultInjection>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	FaultInjection();
	~FaultInjection() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase::print_status() */
	int print_status() override;

	bool init();

	/** Maximum dead time supported by the mixer ring buffer [s]. */
	static constexpr float DEAD_TIME_BUFFER_MAX_S = 0.25f;

	/** Number of supported sensor_gyro / sensor_gps instances. */
	static constexpr uint8_t MAX_IMU_INSTANCES = 4;
	static constexpr uint8_t MAX_GPS_INSTANCES = 2;
	static constexpr uint8_t MAX_BATTERY_INDEX = 3;

private:
	static constexpr hrt_abstime RUN_INTERVAL{20_ms};
	static constexpr hrt_abstime PUBLISH_INTERVAL{500_ms};

	// Self-healing: the periodic hrt callout of this work item has been observed to get lost in SITL
	// (lp_default). Commands and vehicle_status therefore also wake the module via uORB callbacks, and a gap
	// between two runs that is much longer than RUN_INTERVAL re-arms the interval.
	static constexpr hrt_abstime SCHEDULE_GAP_MAX{100_ms};

	void Run() override;

	void updateParams() override;

	/** Validate and apply one command. Returns a FaultInjectionState RESULT_* code. */
	uint8_t handleCommand(const fault_injection_command_s &cmd, hrt_abstime now);

	uint8_t handleMotorCommand(const fault_injection_command_s &cmd);
	uint8_t handleImuCommand(const fault_injection_command_s &cmd);
	uint8_t handleGpsCommand(const fault_injection_command_s &cmd);
	uint8_t handleBatteryCommand(const fault_injection_command_s &cmd);

	/** Reset one unit (FaultInjectionCommand::UNIT_*) to neutral values, UNIT_ALL resets everything. */
	void clearUnit(uint8_t unit);

	void updateMotorActiveMask();

	bool anyFaultActive() const;

	void publishState(hrt_abstime now);

	static const char *unitName(uint8_t unit);

	uORB::SubscriptionCallbackWorkItem _command_sub{this, ORB_ID(fault_injection_command)};
	uORB::SubscriptionCallbackWorkItem _vehicle_status_sub{this, ORB_ID(vehicle_status)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Publication<fault_injection_state_s> _state_pub{ORB_ID(fault_injection_state)};

	orb_advert_t _mavlink_log_pub{nullptr};

	fault_injection_state_s _state{};

	bool _armed{false};
	bool _state_changed{true};
	hrt_abstime _last_publish{0};
	hrt_abstime _last_run{0};
	uint32_t _schedule_rearm_count{0};
	hrt_abstime _last_gap{0};

	perf_counter_t _cycle_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::SYS_FAILURE_EN>) _param_sys_failure_en,
		(ParamFloat<px4::params::FI_MOT_EFF_MIN>) _param_fi_mot_eff_min,
		(ParamFloat<px4::params::FI_MOT_TAU_NOM>) _param_fi_mot_tau_nom,
		(ParamFloat<px4::params::FI_MOT_TAU_MAX>) _param_fi_mot_tau_max,
		(ParamFloat<px4::params::FI_MOT_DT_MAX>) _param_fi_mot_dt_max,
		(ParamFloat<px4::params::FI_GYR_BIAS_MAX>) _param_fi_gyr_bias_max,
		(ParamFloat<px4::params::FI_GPS_SPF_VMAX>) _param_fi_gps_spf_vmax,
		(ParamFloat<px4::params::FI_BAT_RLK_MIN>) _param_fi_bat_rlk_min,
		(ParamFloat<px4::params::FI_DUR_MAX>) _param_fi_dur_max,
		(ParamBool<px4::params::FI_DISARM_CLR>) _param_fi_disarm_clr,
		(ParamBool<px4::params::FI_ALLOW_DISARM>) _param_fi_allow_disarm
	)
};
