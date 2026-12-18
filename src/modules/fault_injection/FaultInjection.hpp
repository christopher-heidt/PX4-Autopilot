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
#include <lib/fault_injection/SafetyMonitor.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/failsafe_flags.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/estimator_status.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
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

	/** Block 1 of the safety concept: pre-flight check of the configuration ("fault_injection check"). */
	static int checkConfiguration();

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

	/**
	 * Compare a motor fault command with the stability limits FI_MST_* (single motor or
	 * all motors). Beyond the limit: warning (FI_MST_EN = 0) or rejection (FI_MST_EN = 1).
	 * @return RESULT_ACCEPTED or RESULT_REJECTED_RANGE
	 */
	uint8_t checkMotorStabilityLimit(const fault_injection_command_s &cmd);
	uint8_t handleImuCommand(const fault_injection_command_s &cmd);
	uint8_t handleGpsCommand(const fault_injection_command_s &cmd);
	uint8_t handleBatteryCommand(const fault_injection_command_s &cmd);

	/** Reset one unit (FaultInjectionCommand::UNIT_*) to neutral values, UNIT_ALL resets everything. */
	void clearUnit(uint8_t unit);

	void updateMotorActiveMask();

	bool anyFaultActive() const;

	void publishState(hrt_abstime now);

	static const char *unitName(uint8_t unit);

	// Safety concept (blocks 3 to 5 and abort layer, see SafetyMonitor.hpp)

	/** Collect the inputs, run the safety monitor and execute its output. */
	void updateSafety(hrt_abstime now, const vehicle_status_s &vehicle_status);

	fault_injection::safety::Inputs collectSafetyInputs(hrt_abstime now, const vehicle_status_s &vehicle_status);

	fault_injection::safety::Limits safetyLimits() const;

	/** Block 5: switch to the stabilizing mode (FI_SAF_MODE). */
	void requestStabilizingMode(const vehicle_status_s &vehicle_status);

	/** Abort layer: force disarm (motors off). */
	void forceDisarm(const vehicle_status_s &vehicle_status);

	void publishVehicleCommand(vehicle_command_s &cmd, const vehicle_status_s &vehicle_status);

	/** Placeholder: emergency stop input (team decision, not implemented). */
	bool readEmergencyStop() const { return false; }

	/** Placeholder: geofence breach on raw GPS (team decision, not implemented). */
	bool readGeofenceBreach() const { return false; }

	static void triggerText(uint16_t triggers, char *buf, size_t len);

	uORB::SubscriptionCallbackWorkItem _command_sub{this, ORB_ID(fault_injection_command)};
	uORB::SubscriptionCallbackWorkItem _vehicle_status_sub{this, ORB_ID(vehicle_status)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Publication<fault_injection_state_s> _state_pub{ORB_ID(fault_injection_state)};

	// Safety concept inputs
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_attitude_setpoint_sub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _vehicle_rates_setpoint_sub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _sensor_gps_sub{ORB_ID(sensor_gps), 0};
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _failsafe_flags_sub{ORB_ID(failsafe_flags)};
	uORB::SubscriptionMultiArray<battery_status_s, battery_status_s::MAX_INSTANCES> _battery_status_subs{ORB_ID::battery_status};

	// Reference EKF for the gyro fault: an EKF2 instance (multi-EKF) on an IMU without fault.
	static constexpr uint8_t MAX_REF_EKF = 4;
	uORB::SubscriptionMultiArray<vehicle_attitude_s, MAX_REF_EKF> _estimator_attitude_subs{ORB_ID::estimator_attitude};
	uORB::SubscriptionMultiArray<estimator_status_s, MAX_REF_EKF> _estimator_status_subs{ORB_ID::estimator_status};
	uORB::SubscriptionMultiArray<sensor_gyro_s, MAX_REF_EKF> _sensor_gyro_subs{ORB_ID::sensor_gyro};
	int8_t _ref_ekf_instance{-1};   ///< used reference instance, -1 = none (for status)

	/** Tilt of an EKF instance whose gyro has no injected fault. @return false if none. */
	bool referenceTilt(hrt_abstime now, float &tilt);

	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};

	vehicle_attitude_s _vehicle_attitude{};
	vehicle_attitude_setpoint_s _vehicle_attitude_setpoint{};
	vehicle_angular_velocity_s _vehicle_angular_velocity{};
	vehicle_rates_setpoint_s _vehicle_rates_setpoint{};
	vehicle_control_mode_s _vehicle_control_mode{};
	vehicle_land_detected_s _vehicle_land_detected{};
	sensor_gps_s _sensor_gps{};
	manual_control_setpoint_s _manual_control_setpoint{};
	failsafe_flags_s _failsafe_flags{};
	vehicle_status_s _vehicle_status{};

	fault_injection::safety::SafetyMonitor _safety;
	hrt_abstime _last_safety_update{0};

	// Edge detection: PX4 conditions trigger when they become active, so a state that was
	// already present before the fault (e.g. no RC in SITL) does not clear every new fault.
	bool _px4_failsafe_prev{false};
	bool _rc_lost_prev{false};
	bool _battery_warning_prev{false};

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
		(ParamInt<px4::params::FI_MST_EN>) _param_fi_mst_en,
		(ParamFloat<px4::params::FI_MST_RSL>) _param_fi_mst_rsl,
		(ParamFloat<px4::params::FI_MST_RSL_A>) _param_fi_mst_rsl_a,
		(ParamFloat<px4::params::FI_MST_LOE>) _param_fi_mst_loe,
		(ParamFloat<px4::params::FI_MST_LOE_A>) _param_fi_mst_loe_a,
		(ParamFloat<px4::params::FI_MST_LIM>) _param_fi_mst_lim,
		(ParamFloat<px4::params::FI_MST_LIM_A>) _param_fi_mst_lim_a,
		(ParamFloat<px4::params::FI_MST_DT>) _param_fi_mst_dt,
		(ParamFloat<px4::params::FI_MST_DT_A>) _param_fi_mst_dt_a,
		(ParamFloat<px4::params::FI_MST_TAU>) _param_fi_mst_tau,
		(ParamFloat<px4::params::FI_MST_TAU_A>) _param_fi_mst_tau_a,
		(ParamFloat<px4::params::FI_GYR_BIAS_MAX>) _param_fi_gyr_bias_max,
		(ParamFloat<px4::params::FI_GPS_SPF_VMAX>) _param_fi_gps_spf_vmax,
		(ParamFloat<px4::params::FI_BAT_RLK_MIN>) _param_fi_bat_rlk_min,
		(ParamFloat<px4::params::FI_DUR_MAX>) _param_fi_dur_max,
		(ParamBool<px4::params::FI_DISARM_CLR>) _param_fi_disarm_clr,
		(ParamBool<px4::params::FI_ALLOW_DISARM>) _param_fi_allow_disarm,
		(ParamBool<px4::params::FI_SAF_EN>) _param_fi_saf_en,
		(ParamInt<px4::params::FI_RST_AUX>) _param_fi_rst_aux,
		(ParamFloat<px4::params::FI_SAF_TILT>) _param_fi_saf_tilt,
		(ParamFloat<px4::params::FI_SAF_ATT_ERR>) _param_fi_saf_att_err,
		(ParamFloat<px4::params::FI_SAF_RATE_ERR>) _param_fi_saf_rate_err,
		(ParamFloat<px4::params::FI_SAF_VEL_MAX>) _param_fi_saf_vel_max,
		(ParamFloat<px4::params::FI_SAF_VZ_MAX>) _param_fi_saf_vz_max,
		(ParamFloat<px4::params::FI_SAF_REF_TILT>) _param_fi_saf_ref_tilt,
		(ParamFloat<px4::params::FI_SAF_TRIG_T>) _param_fi_saf_trig_t,
		(ParamBool<px4::params::FI_SAF_FS>) _param_fi_saf_fs,
		(ParamBool<px4::params::FI_SAF_BAT>) _param_fi_saf_bat,
		(ParamBool<px4::params::FI_SAF_STICK>) _param_fi_saf_stick,
		(ParamInt<px4::params::FI_SAF_MODE>) _param_fi_saf_mode,
		(ParamFloat<px4::params::FI_SAF_CALM_ATT>) _param_fi_saf_calm_att,
		(ParamFloat<px4::params::FI_SAF_CALM_RATE>) _param_fi_saf_calm_rate,
		(ParamFloat<px4::params::FI_SAF_CALM_T>) _param_fi_saf_calm_t,
		(ParamBool<px4::params::FI_SAF_LOCK>) _param_fi_saf_lock,
		(ParamFloat<px4::params::FI_ABT_TILT>) _param_fi_abt_tilt,
		(ParamFloat<px4::params::FI_ABT_TILT_T>) _param_fi_abt_tilt_t,
		(ParamBool<px4::params::FI_ABT_ESTOP>) _param_fi_abt_estop,
		(ParamBool<px4::params::FI_ABT_GF>) _param_fi_abt_gf
	)
};
