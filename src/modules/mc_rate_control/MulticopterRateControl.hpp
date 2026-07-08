/****************************************************************************
 *
 *   Copyright (c) 2013-2019 PX4 Development Team. All rights reserved.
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

#pragma once

#include <lib/hnuter/hnuter_model_params.hpp>
#include <lib/hnuter/hnuter_paper_model.hpp>
#include <lib/rate_control/rate_control.hpp>
#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <lib/systemlib/mavlink_log.h>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_controls_status.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/control_allocator_status.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/rate_ctrl_status.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>
#include <uORB/topics/hnuter_actuator_feedback.h>
#include <uORB/topics/hnuter_wrench_rate_setpoint.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_acceleration.h>
#include <uORB/topics/vehicle_odometry.h>

using namespace time_literals;

class MulticopterRateControl : public ModuleBase<MulticopterRateControl>, public ModuleParams, public px4::WorkItem
{
public:
	MulticopterRateControl(bool vtol = false);
	~MulticopterRateControl() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;

	/**
	 * initialize some vectors/matrices from parameters
	 */
	void parameters_updated();

	void updateActuatorControlsStatus(const vehicle_torque_setpoint_s &vehicle_torque_setpoint, float dt);
	bool runHnuterControl(const vehicle_angular_velocity_s &angular_velocity, float dt, const matrix::Vector3f &rates);
	bool runHnuterPidControl(const vehicle_angular_velocity_s &angular_velocity, float dt, const matrix::Vector3f &rates,
				 const vehicle_odometry_s &odom, const vehicle_attitude_s &att,
				 const trajectory_setpoint_s &traj_sp, const vehicle_attitude_setpoint_s &att_sp,
				 bool have_att_sp, matrix::Vector3f &f_body, matrix::Vector3f &tau_c);
	bool runHnuterLqriControl(const vehicle_angular_velocity_s &angular_velocity, float dt, const matrix::Vector3f &rates,
				  const vehicle_odometry_s &odom, const vehicle_attitude_s &att,
				  const trajectory_setpoint_s &traj_sp, const vehicle_attitude_setpoint_s &att_sp,
				  const vehicle_acceleration_s &accel, bool have_att_sp, float torque_blend,
				  matrix::Vector3f &f_body, matrix::Vector3f &tau_c,
				  matrix::Vector3f *force_derivative_body = nullptr,
				  matrix::Vector3f *torque_derivative_body = nullptr,
				  matrix::Vector3f *body_jerk = nullptr,
				  matrix::Vector3f *angular_jerk = nullptr);
	bool runHnuterPaperLqriControl(const vehicle_angular_velocity_s &angular_velocity, float dt,
				       const matrix::Vector3f &rates, const vehicle_odometry_s &odom,
				       const vehicle_attitude_s &att, const trajectory_setpoint_s &traj_sp,
				       const vehicle_attitude_setpoint_s &att_sp, const vehicle_acceleration_s &accel,
				       const hnuter_actuator_feedback_s &actuator_feedback, bool have_att_sp,
				       matrix::Vector3f &f_body, matrix::Vector3f &tau_c,
				       matrix::Vector3f &force_derivative_body,
				       matrix::Vector3f &torque_derivative_body,
				       matrix::Vector3f &body_jerk, matrix::Vector3f &angular_jerk);
	void applyHnuterYawExcitation(const vehicle_angular_velocity_s &angular_velocity, int32_t hn_ctrl_mode,
				      const hnuter::ModelParams &model, matrix::Vector3f &tau_c);
	void resetHnuterControllerState();

	RateControl _rate_control; ///< class for rate control calculations

	uORB::Subscription _battery_status_sub{ORB_ID(battery_status)};
	uORB::Subscription _control_allocator_status_sub{ORB_ID(control_allocator_status)};
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_rates_setpoint_sub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_odometry_sub{ORB_ID(vehicle_odometry)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_attitude_setpoint_sub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Subscription _trajectory_setpoint_sub{ORB_ID(trajectory_setpoint)};
	uORB::Subscription _vehicle_acceleration_sub{ORB_ID(vehicle_acceleration)};
	uORB::Subscription _hnuter_actuator_feedback_sub{ORB_ID(hnuter_actuator_feedback)};

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::SubscriptionCallbackWorkItem _vehicle_angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};

	uORB::Publication<actuator_controls_status_s>	_actuator_controls_status_pub{ORB_ID(actuator_controls_status_0)};
	uORB::PublicationMulti<rate_ctrl_status_s>	_controller_status_pub{ORB_ID(rate_ctrl_status)};
	uORB::Publication<vehicle_rates_setpoint_s>	_vehicle_rates_setpoint_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Publication<vehicle_thrust_setpoint_s>	_vehicle_thrust_setpoint_pub;
	uORB::Publication<vehicle_torque_setpoint_s>	_vehicle_torque_setpoint_pub;
	uORB::Publication<hnuter_wrench_rate_setpoint_s> _hnuter_wrench_rate_setpoint_pub{ORB_ID(hnuter_wrench_rate_setpoint)};

	vehicle_control_mode_s	_vehicle_control_mode{};
	vehicle_status_s	_vehicle_status{};

	bool _landed{true};
	bool _maybe_landed{true};

	hrt_abstime _last_run{0};

	perf_counter_t	_loop_perf;			/**< loop duration performance counter */

	// keep setpoint values between updates
	matrix::Vector3f _acro_rate_max;		/**< max attitude rates in acro mode */
	matrix::Vector3f _rates_setpoint{};

	float _battery_status_scale{0.0f};
	matrix::Vector3f _thrust_setpoint{};

	float _energy_integration_time{0.0f};
	float _control_energy[4] {};

	AlphaFilter<float> _output_lpf_yaw;

	param_t _param_ca_airframe{PARAM_INVALID};
	int32_t _ca_airframe{0};

	matrix::Vector3f _hnuter_integral_pos_error{};
	matrix::Vector3f _hnuter_integral_e_R{};
	matrix::Vector3f _hnuter_lqri_integral_pos_error{};
	matrix::Vector3f _hnuter_lqri_integral_e_R{};
	matrix::Vector3f _hnuter_lqri_acc_des{};
	matrix::Vector3f _hnuter_lqri_ang_acc_des{};
	matrix::Vector3f _hnuter_lqri_accel_world_filt{};
	matrix::Vector3f _hnuter_lqri_ang_accel_filt{};
	matrix::Vector3f _hnuter_mode3_prev_force_body{};
	matrix::Vector3f _hnuter_mode3_prev_tau{};
	matrix::Vector3f _hnuter_paper_integral_pos_error{};
	matrix::Vector3f _hnuter_paper_integral_attitude_error{};
	matrix::Vector3f _hnuter_paper_accel_world_filt{};
	matrix::Vector3f _hnuter_paper_ang_accel_filt{};
	float _hnuter_paper_yaw_reference{0.f};
	matrix::Vector2f _hnuter_xy_lock_position{};
	bool _hnuter_xy_lock_initialized{false};
	bool _hnuter_lqri_initialized{false};
	bool _hnuter_mode3_wrench_rate_initialized{false};
	bool _hnuter_paper_initialized{false};
	bool _hnuter_paper_yaw_reference_initialized{false};
	bool _hnuter_prev_armed{false};
	bool _hnuter_prev_landed{true};
	bool _hnuter_lqri_fallback_warned{false};
	hrt_abstime _hnuter_armed_time{0};
	hrt_abstime _hnuter_mode3_prev_wrench_time{0};
	hrt_abstime _hnuter_lqri_debug_time{0};
	hrt_abstime _hnuter_lqri_blend_debug_time{0};
	hrt_abstime _hnuter_yaw_excitation_debug_time{0};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::MC_ROLLRATE_P>) _param_mc_rollrate_p,
		(ParamFloat<px4::params::MC_ROLLRATE_I>) _param_mc_rollrate_i,
		(ParamFloat<px4::params::MC_RR_INT_LIM>) _param_mc_rr_int_lim,
		(ParamFloat<px4::params::MC_ROLLRATE_D>) _param_mc_rollrate_d,
		(ParamFloat<px4::params::MC_ROLLRATE_FF>) _param_mc_rollrate_ff,
		(ParamFloat<px4::params::MC_ROLLRATE_K>) _param_mc_rollrate_k,

		(ParamFloat<px4::params::MC_PITCHRATE_P>) _param_mc_pitchrate_p,
		(ParamFloat<px4::params::MC_PITCHRATE_I>) _param_mc_pitchrate_i,
		(ParamFloat<px4::params::MC_PR_INT_LIM>) _param_mc_pr_int_lim,
		(ParamFloat<px4::params::MC_PITCHRATE_D>) _param_mc_pitchrate_d,
		(ParamFloat<px4::params::MC_PITCHRATE_FF>) _param_mc_pitchrate_ff,
		(ParamFloat<px4::params::MC_PITCHRATE_K>) _param_mc_pitchrate_k,

		(ParamFloat<px4::params::MC_YAWRATE_P>) _param_mc_yawrate_p,
		(ParamFloat<px4::params::MC_YAWRATE_I>) _param_mc_yawrate_i,
		(ParamFloat<px4::params::MC_YR_INT_LIM>) _param_mc_yr_int_lim,
		(ParamFloat<px4::params::MC_YAWRATE_D>) _param_mc_yawrate_d,
		(ParamFloat<px4::params::MC_YAWRATE_FF>) _param_mc_yawrate_ff,
		(ParamFloat<px4::params::MC_YAWRATE_K>) _param_mc_yawrate_k,
		(ParamFloat<px4::params::MC_YAW_TQ_CUTOFF>) _param_mc_yaw_tq_cutoff,

		(ParamFloat<px4::params::MC_ACRO_R_MAX>) _param_mc_acro_r_max,
		(ParamFloat<px4::params::MC_ACRO_P_MAX>) _param_mc_acro_p_max,
		(ParamFloat<px4::params::MC_ACRO_Y_MAX>) _param_mc_acro_y_max,
		(ParamFloat<px4::params::MC_ACRO_EXPO>) _param_mc_acro_expo,			/**< expo stick curve shape (roll & pitch) */
		(ParamFloat<px4::params::MC_ACRO_EXPO_Y>) _param_mc_acro_expo_y,				/**< expo stick curve shape (yaw) */
		(ParamFloat<px4::params::MC_ACRO_SUPEXPO>) _param_mc_acro_supexpo,		/**< superexpo stick curve shape (roll & pitch) */
		(ParamFloat<px4::params::MC_ACRO_SUPEXPOY>) _param_mc_acro_supexpoy,		/**< superexpo stick curve shape (yaw) */

		(ParamBool<px4::params::MC_BAT_SCALE_EN>) _param_mc_bat_scale_en,

		(ParamInt<px4::params::HN_CTRL_MODE>) _param_hn_ctrl_mode,
		(ParamFloat<px4::params::HN_LQRI_XY_SCL>) _param_hn_lqri_xy_scl,
		(ParamFloat<px4::params::HN_LQRI_Z_SCL>) _param_hn_lqri_z_scl,
		(ParamFloat<px4::params::HN_LQRI_ATT_SCL>) _param_hn_lqri_att_scl,
		(ParamFloat<px4::params::HN_LQRI_RATE_SCL>) _param_hn_lqri_rate_scl,
		(ParamFloat<px4::params::HN_LQRI_JERK_LIM>) _param_hn_lqri_jerk_lim,
		(ParamFloat<px4::params::HN_LQRI_AJ_LIM>) _param_hn_lqri_aj_lim,
		(ParamFloat<px4::params::HN_LQRI_ACC_XY>) _param_hn_lqri_acc_xy,
		(ParamFloat<px4::params::HN_LQRI_ACC_Z>) _param_hn_lqri_acc_z,
		(ParamFloat<px4::params::HN_LQRI_LEAK>) _param_hn_lqri_leak,
		(ParamFloat<px4::params::HN_LQRI_ACC_FB>) _param_hn_lqri_acc_fb,
		(ParamFloat<px4::params::HN_LQRI_DER_TC>) _param_hn_lqri_der_tc,
		(ParamFloat<px4::params::HN_LQRI_AA_RP>) _param_hn_lqri_aa_rp,
		(ParamFloat<px4::params::HN_LQRI_AA_Y>) _param_hn_lqri_aa_y,
		(ParamFloat<px4::params::HN_LQRI_AA_LEAK>) _param_hn_lqri_aa_leak,
		(ParamFloat<px4::params::HN_LQRI_AA_TRK>) _param_hn_lqri_aa_track,
		(ParamFloat<px4::params::HN_YAW_TQ_LIM>) _param_hn_yaw_torque_limit,
		(ParamInt<px4::params::HN_YAW_EXC_EN>) _param_hn_yaw_excitation_enable,
		(ParamFloat<px4::params::HN_YAW_EXC_TQ>) _param_hn_yaw_excitation_torque,
		(ParamFloat<px4::params::HN_YAW_EXC_PER>) _param_hn_yaw_excitation_period,
		(ParamFloat<px4::params::HN_LQRI_F_BLEND>) _param_hn_lqri_f_blend,
		(ParamFloat<px4::params::HN_LQRI_T_BLEND>) _param_hn_lqri_t_blend,
		(ParamInt<px4::params::HN_LQRI_DEBUG>) _param_hn_lqri_debug
	)
};
