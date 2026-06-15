/****************************************************************************
 *
 *   Copyright (c) 2020 PX4 Development Team. All rights reserved.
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
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file ActuatorEffectivenessHnuter.hpp
 *
 * Actuator effectiveness for Hnuter tiltrotor vehicles
 *
 * @author PX4 Development Team
 */

#pragma once

#include "control_allocation/actuator_effectiveness/ActuatorEffectiveness.hpp"
#include "ActuatorEffectivenessRotors.hpp"
#include "ActuatorEffectivenessTilts.hpp"

#include <px4_platform_common/module_params.h>
#include <matrix/matrix/math.hpp>
#include <drivers/drv_hrt.h>

#include <uORB/Subscription.hpp>
#include <uORB/topics/hnuter_actuator_feedback.h>
#include <uORB/topics/hnuter_servo_feedback.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/hnuter_wrench_rate_setpoint.h>
#include <uORB/topics/vehicle_land_detected.h>

class ActuatorEffectivenessHnuter : public ModuleParams, public ActuatorEffectiveness
{
public:
	ActuatorEffectivenessHnuter(ModuleParams *parent);
	virtual ~ActuatorEffectivenessHnuter() = default;

	bool getEffectivenessMatrix(Configuration &configuration, EffectivenessUpdateReason external_update) override;

	int numMatrices() const override { return 1; }

	void getDesiredAllocationMethod(AllocationMethod allocation_method_out[MAX_NUM_MATRICES]) const override;

	void getNormalizeRPY(bool normalize[MAX_NUM_MATRICES]) const override;

	void setFlightPhase(const FlightPhase &flight_phase) override;

	void allocateAuxilaryControls(const float dt, int matrix_index, ActuatorVector &actuator_sp) override;

	void updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp, int matrix_index, ActuatorVector &actuator_sp,
			const ActuatorVector &actuator_min, const ActuatorVector &actuator_max) override;

	void getUnallocatedControl(int matrix_index, control_allocator_status_s &status) override;

	const char *name() const override;

private:

	void updateParams() override;
	bool updatePaperDifferentialAllocation(
		hrt_abstime now, const matrix::Vector<float, 6> &desired_wrench,
		const matrix::Vector<float, 7> &static_target,
		ActuatorVector &actuator_sp);
	void resetPaperDifferentialAllocation();

	bool _collective_tilt_updated{true};
	ActuatorEffectivenessRotors _mc_rotors;
	ActuatorEffectivenessTilts _tilts;

	uint32_t _motors{};
	uint32_t _untiltable_motors{};
	int _first_tilt_idx{0};
	float _last_collective_tilt_control{NAN};

	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};
	bool _armed{false};
	bool _offboard_enabled{false};
	bool _prev_armed{false};
	hrt_abstime _armed_time{0};

	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	bool _landed{true};
	uORB::Subscription _hnuter_servo_feedback_sub{ORB_ID(hnuter_servo_feedback)};
	uORB::Subscription _hnuter_actuator_feedback_sub{ORB_ID(hnuter_actuator_feedback)};
	uORB::Subscription _hnuter_wrench_rate_setpoint_sub{ORB_ID(hnuter_wrench_rate_setpoint)};
	hnuter_servo_feedback_s _hnuter_servo_feedback{};
	hnuter_actuator_feedback_s _hnuter_actuator_feedback{};

	param_t _param_sim_gz_ec_min1{PARAM_INVALID};
	param_t _param_sim_gz_ec_max1{PARAM_INVALID};
	param_t _param_hn_ctrl_mode{PARAM_INVALID};
	param_t _param_hn_lqri_debug{PARAM_INVALID};
	param_t _param_hn_servo_tc{PARAM_INVALID};
	param_t _param_hn_servo_fb_tc{PARAM_INVALID};
	param_t _param_hn_servo_rate{PARAM_INVALID};
	param_t _param_hn_servo_lead{PARAM_INVALID};
	param_t _param_hn_servo_lag_max{PARAM_INVALID};
	param_t _param_hn_wrate_ff{PARAM_INVALID};
	param_t _param_hn_wrate_fb{PARAM_INVALID};
	param_t _param_hn_fthr_rate{PARAM_INVALID};
	param_t _param_hn_tthr_rate{PARAM_INVALID};
	param_t _param_hn_da_ff{PARAM_INVALID};
	param_t _param_hn_da_werr_fb{PARAM_INVALID};
	param_t _param_hn_da_wr_tc{PARAM_INVALID};
	param_t _param_hn_da_ar_tc{PARAM_INVALID};
	param_t _param_hn_da_tilt_w{PARAM_INVALID};
	param_t _param_hn_da_unw_f{PARAM_INVALID};
	param_t _param_hn_da_unw_a{PARAM_INVALID};
	param_t _param_hn_yaw_alloc_sign{PARAM_INVALID};
	param_t _param_hn_yaw_effectiveness_scale{PARAM_INVALID};
	int32_t _hn_ctrl_mode{0};
	int32_t _hn_lqri_debug{0};
	float _hn_servo_time_constant_s{0.12f};
	float _hn_servo_feedback_time_constant_s{0.08f};
	float _hn_servo_rate_limit_rad_s{2.7f};
	float _hn_servo_lead_s{0.05f};
	float _hn_servo_lag_limit_rad{0.20f};
	float _hn_wrench_rate_feedforward_scale{0.05f};
	float _hn_wrench_rate_feedback_scale{0.45f};
	float _hn_front_thrust_rate_limit_n_s{120.f};
	float _hn_tail_thrust_rate_limit_n_s{80.f};
	float _hn_diff_rate_feedforward_scale{1.0f};
	float _hn_diff_wrench_error_feedback_s{1.0f};
	float _hn_diff_wrench_rate_time_constant_s{0.04f};
	float _hn_diff_actuator_rate_time_constant_s{0.03f};
	float _hn_diff_tilt_rate_weight{1.0f};
	float _hn_diff_unwind_thrust_rate_n_s{20.0f};
	float _hn_diff_unwind_tilt_rate_rad_s{0.5f};
	float _hn_yaw_allocation_sign{1.f};
	float _hn_yaw_effectiveness_scale{1.f};
	float _sim_min_velocity{10.f};
	float _sim_max_velocity{1000.f};
	float _motor_constant{8.54858e-05f};

	hrt_abstime _last_servo_update{0};
	matrix::Vector<float, 4> _last_servo_sp{};
	matrix::Vector<float, 4> _hnuter_servo_command_angle{};
	matrix::Vector<float, 4> _hnuter_servo_estimated_angle{};
	matrix::Vector<float, 4> _hnuter_servo_rate_command{};
	hrt_abstime _last_hnuter_servo_feedback_sample{0};
	bool _hnuter_servo_delay_initialized{false};
	bool _hnuter_wrench_rate_mode_prev{false};

	hrt_abstime _last_differential_update{0};
	hrt_abstime _differential_debug_time{0};
	hrt_abstime _prev_desired_wrench_time{0};
	matrix::Vector<float, 7> _differential_allocation_state{};
	matrix::Vector<float, 6> _prev_desired_wrench{};
	matrix::Vector<float, 6> _desired_wrench_rate_estimate{};
	matrix::Vector<float, 6> _hn_diff_wrench_rate_filt{};
	matrix::Vector<float, 7> _hn_diff_state_rate_filt{};
	bool _differential_allocation_initialized{false};
	bool _hn_diff_wrench_rate_filter_initialized{false};
	bool _hn_diff_state_rate_filter_initialized{false};
	bool _differential_allocation_inverse_warned{false};

	hrt_abstime _paper_last_update{0};
	hrt_abstime _paper_debug_time{0};
	matrix::Vector<float, 9> _paper_actuator_command{};
	matrix::Vector<float, 9> _paper_actuator_rate{};
	matrix::Vector<float, 9> _paper_static_target{};
	bool _paper_allocation_initialized{false};
	bool _paper_inverse_warned{false};
};
