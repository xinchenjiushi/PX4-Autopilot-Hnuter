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
 * @file ActuatorEffectivenessHnuter.cpp
 *
 * Actuator effectiveness for Hnuter tiltrotor vehicles
 *
 * @author PX4 Development Team
 */

#include "ActuatorEffectivenessHnuter.hpp"

#include <lib/hnuter/hnuter_model_params.hpp>
#include <lib/hnuter/hnuter_paper_model.hpp>
#include <px4_platform_common/log.h>
#include <mathlib/math/Limits.hpp>

using namespace matrix;

static float thrustToNormalizedMotorControl(float thrust, float motor_constant, float min_velocity, float max_velocity)
{
	if (thrust <= 0.f) {
		return 0.f;
	}

	const float velocity_range = max_velocity - min_velocity;

	if (velocity_range <= 0.001f) {
		return 0.f;
	}

	const float velocity = sqrtf(thrust / motor_constant);
	return math::constrain((velocity - min_velocity) / velocity_range, 0.f, 1.f);
}

static float thrustToNormalizedBidirectionalMotorControl(float thrust, float motor_constant, float max_velocity)
{
	if (fabsf(thrust) <= FLT_EPSILON || motor_constant <= FLT_EPSILON || max_velocity <= FLT_EPSILON) {
		return 0.f;
	}

	const float velocity = sqrtf(fabsf(thrust) / motor_constant);
	const float control = velocity / max_velocity;

	return (thrust > 0.f) ? math::constrain(control, 0.f, 1.f) : math::constrain(-control, -1.f, 0.f);
}

static float rotorVelocityToNormalizedControl(float velocity, float min_velocity, float max_velocity)
{
	if (velocity <= min_velocity) {
		return 0.f;
	}

	const float velocity_range = max_velocity - min_velocity;

	if (velocity_range <= 0.001f) {
		return 0.f;
	}

	return math::constrain(
		       (velocity - min_velocity) / velocity_range,
		       0.f, 1.f);
}

static float signedThrustToRotorVelocity(float thrust)
{
	if (fabsf(thrust) <= 1e-6f) {
		return 0.f;
	}

	const float velocity = sqrtf(fabsf(thrust) / hnuter::paper::kMotorConstant);
	return (thrust >= 0.f) ? velocity : -velocity;
}

static float rateToward(float target, float current, float magnitude)
{
	if (magnitude <= 0.f || fabsf(target - current) < 1e-3f) {
		return 0.f;
	}

	return (target > current) ? magnitude : -magnitude;
}

static bool refinePaperStaticTarget(
	matrix::Vector<float, hnuter::paper::kNumActuators> &target_state,
	const matrix::Vector<float, 6> &desired_wrench, int iterations)
{
	matrix::Vector<float, 6> row_scale{};
	row_scale(0) = 200.f;
	row_scale(1) = 200.f;
	row_scale(2) = 200.f;
	row_scale(3) = 80.f;
	row_scale(4) = 80.f;
	row_scale(5) = 80.f;
	matrix::Vector<float, hnuter::paper::kNumActuators> state_scale{};

	for (int i = 0; i < hnuter::paper::kNumRotors; i++) {
		state_scale(i) = 300.f;
	}

	for (int i = hnuter::paper::kNumRotors; i < hnuter::paper::kNumActuators; i++) {
		state_scale(i) = 0.3f;
	}

	for (int iteration = 0; iteration < iterations; iteration++) {
		matrix::Vector<float, hnuter::paper::kNumServos> servo_position{};

		for (int i = 0; i < hnuter::paper::kNumServos; i++) {
			servo_position(i) = target_state(hnuter::paper::kNumRotors + i);
		}

		const hnuter::paper::ModelState model = hnuter::paper::modelState(servo_position);
		const matrix::Vector<float, 6> current_wrench =
			hnuter::paper::actuatorStateToWrench(target_state, model);
		const matrix::Vector<float, 6> wrench_error = desired_wrench - current_wrench;
		const matrix::Matrix<float, 6, hnuter::paper::kNumActuators> jacobian =
			hnuter::paper::allocationJacobian(target_state);
		matrix::Matrix<float, 6, hnuter::paper::kNumActuators> normalized_jacobian{};
		matrix::Vector<float, 6> normalized_error{};

		for (int row = 0; row < 6; row++) {
			normalized_error(row) = wrench_error(row) / row_scale(row);

			for (int column = 0; column < hnuter::paper::kNumActuators; column++) {
				normalized_jacobian(row, column) =
					jacobian(row, column) * state_scale(column) / row_scale(row);
			}
		}

		matrix::Matrix<float, hnuter::paper::kNumActuators, 6> inverse{};

		if (!geninv(normalized_jacobian, inverse)) {
			return false;
		}

		const matrix::Vector<float, hnuter::paper::kNumActuators> normalized_correction =
			inverse * normalized_error;

		for (int i = 0; i < hnuter::paper::kNumActuators; i++) {
			target_state(i) += state_scale(i)
					   * math::constrain(normalized_correction(i), -0.5f, 0.5f);
		}

		hnuter::paper::constrainActuatorState(target_state);
	}

	return true;
}

static float slewToward(float current, float target, float rate_limit, float dt)
{
	if (dt <= 0.f || rate_limit <= 0.f) {
		return target;
	}

	const float max_delta = rate_limit * dt;
	return math::constrain(target, current - max_delta, current + max_delta);
}

static void constrainDifferentialAllocationState(matrix::Vector<float, 7> &state,
		const hnuter::ModelParams &model, float alpha_limit, float theta_limit)
{
	state(0) = math::constrain(state(0), 0.f, model.max_allocated_front_thrust);
	state(1) = math::constrain(state(1), 0.f, model.max_allocated_front_thrust);
	state(2) = math::constrain(state(2), -model.max_allocated_tail_thrust, model.max_allocated_tail_thrust);
	state(3) = math::constrain(state(3), -alpha_limit, alpha_limit);
	state(4) = math::constrain(state(4), -alpha_limit, alpha_limit);
	state(5) = math::constrain(state(5), -theta_limit, theta_limit);
	state(6) = math::constrain(state(6), -theta_limit, theta_limit);
}

static float differentialAllocationStateRateLimit(int index, const hnuter::ModelParams &model)
{
	if (index < 2) {
		return model.front_thrust_rate_limit_n_s;
	}

	if (index == 2) {
		return model.tail_thrust_rate_limit_n_s;
	}

	return model.servo_rate_limit_rad_s;
}

static void constrainDifferentialAllocationStateRate(matrix::Vector<float, 7> &state_rate,
		const hnuter::ModelParams &model)
{
	for (int i = 0; i < 7; i++) {
		const float rate_limit = differentialAllocationStateRateLimit(i, model);
		state_rate(i) = math::constrain(state_rate(i), -rate_limit, rate_limit);
	}
}

static float signedUnwindRate(float target, float current, float rate)
{
	if (rate <= 0.f || fabsf(target - current) < 1e-3f) {
		return 0.f;
	}

	return (target > current) ? rate : -rate;
}

static matrix::Vector<float, 6> actuatorStateToWrench(const matrix::Vector<float, 7> &state,
		const hnuter::ModelParams &model, float yaw_effectiveness_scale = 1.f)
{
	const float F2 = state(0);
	const float F1 = state(1);
	const float F3 = state(2);
	const float alpha2 = state(3);
	const float alpha1 = state(4);
	const float theta2 = state(5);
	const float theta1 = state(6);

	const float u1 = F1 * cosf(theta1) * sinf(alpha1);
	const float u2 = F1 * cosf(theta1) * cosf(alpha1);
	const float u3 = F1 * sinf(theta1);
	const float u4 = F2 * cosf(theta2) * sinf(alpha2);
	const float u5 = F2 * cosf(theta2) * cosf(alpha2);
	const float u6 = F2 * sinf(theta2);

	matrix::Vector<float, 6> wrench{};
	wrench(0) = u1 + u4;
	wrench(1) = -(u3 + u6);
	wrench(2) = u2 + u5 + F3;
	wrench(3) = model.l1 * (u2 - u5) - model.r_z * wrench(1);
	wrench(5) = model.l1 * (u4 - u1) * yaw_effectiveness_scale;
	wrench(4) = F3 * (model.r_x + model.l2) + model.r_z * wrench(0) - model.r_x * wrench(2);
	return wrench;
}

static matrix::Matrix<float, 6, 7> numericalAllocationJacobian(const matrix::Vector<float, 7> &state,
		const hnuter::ModelParams &model, float alpha_limit, float theta_limit, float yaw_effectiveness_scale)
{
	matrix::Matrix<float, 6, 7> jacobian{};

	for (int col = 0; col < 7; col++) {
		const float step = (col < 3) ? 0.1f : 0.002f;
		matrix::Vector<float, 7> plus = state;
		matrix::Vector<float, 7> minus = state;
		plus(col) += step;
		minus(col) -= step;
		constrainDifferentialAllocationState(plus, model, alpha_limit, theta_limit);
		constrainDifferentialAllocationState(minus, model, alpha_limit, theta_limit);

		const float actual_step = plus(col) - minus(col);

		if (fabsf(actual_step) <= FLT_EPSILON) {
			continue;
		}

		const matrix::Vector<float, 6> wrench_plus = actuatorStateToWrench(plus, model, yaw_effectiveness_scale);
		const matrix::Vector<float, 6> wrench_minus = actuatorStateToWrench(minus, model, yaw_effectiveness_scale);
		const matrix::Vector<float, 6> derivative = (wrench_plus - wrench_minus) / actual_step;

		for (int row = 0; row < 6; row++) {
			jacobian(row, col) = derivative(row);
		}
	}

	return jacobian;
}

ActuatorEffectivenessHnuter::ActuatorEffectivenessHnuter(ModuleParams *parent)
	: ModuleParams(parent),
	  _mc_rotors(this, ActuatorEffectivenessRotors::AxisConfiguration::Configurable, true),
	  _tilts(this)
{
	_param_sim_gz_ec_min1 = param_find("SIM_GZ_EC_MIN1");
	_param_sim_gz_ec_max1 = param_find("SIM_GZ_EC_MAX1");
	_param_hn_ctrl_mode = param_find("HN_CTRL_MODE");
	_param_hn_lqri_debug = param_find("HN_LQRI_DEBUG");
	_param_hn_servo_tc = param_find("HN_SERVO_TC");
	_param_hn_servo_fb_tc = param_find("HN_SERVO_FB_TC");
	_param_hn_servo_rate = param_find("HN_SERVO_RATE");
	_param_hn_servo_lead = param_find("HN_SERVO_LEAD");
	_param_hn_servo_lag_max = param_find("HN_SERVO_LAG_MAX");
	_param_hn_wrate_ff = param_find("HN_WRATE_FF");
	_param_hn_wrate_fb = param_find("HN_WRATE_FB");
	_param_hn_fthr_rate = param_find("HN_FTHR_RATE");
	_param_hn_tthr_rate = param_find("HN_TTHR_RATE");
	_param_hn_da_ff = param_find("HN_DA_FF");
	_param_hn_da_werr_fb = param_find("HN_DA_WERR_FB");
	_param_hn_da_wr_tc = param_find("HN_DA_WR_TC");
	_param_hn_da_ar_tc = param_find("HN_DA_AR_TC");
	_param_hn_da_tilt_w = param_find("HN_DA_TILT_W");
	_param_hn_da_unw_f = param_find("HN_DA_UNW_F");
	_param_hn_da_unw_a = param_find("HN_DA_UNW_A");
	_param_hn_yaw_alloc_sign = param_find("HN_YAW_ALLOC_S");
	_param_hn_yaw_effectiveness_scale = param_find("HN_YAW_EFF_S");

	updateParams();
	setFlightPhase(FlightPhase::HOVER_FLIGHT);
}

void ActuatorEffectivenessHnuter::updateParams()
{
	ModuleParams::updateParams();

	if (_param_sim_gz_ec_min1 != PARAM_INVALID) {
		int32_t min_v = 0;

		if (param_get(_param_sim_gz_ec_min1, &min_v) == 0) {
			_sim_min_velocity = (float)min_v;
		}
	}

	if (_param_sim_gz_ec_max1 != PARAM_INVALID) {
		int32_t max_v = 0;

		if (param_get(_param_sim_gz_ec_max1, &max_v) == 0) {
			_sim_max_velocity = (float)max_v;
		}
	}

	if (_param_hn_ctrl_mode != PARAM_INVALID) {
		int32_t ctrl_mode = 0;

		if (param_get(_param_hn_ctrl_mode, &ctrl_mode) == 0) {
			_hn_ctrl_mode = ctrl_mode;
		}
	}

	if (_param_hn_lqri_debug != PARAM_INVALID) {
		int32_t debug = 0;

		if (param_get(_param_hn_lqri_debug, &debug) == 0) {
			_hn_lqri_debug = debug;
		}
	}

	if (_param_hn_servo_tc != PARAM_INVALID) {
		float servo_tc = 0.f;

		if (param_get(_param_hn_servo_tc, &servo_tc) == 0) {
			_hn_servo_time_constant_s = math::constrain(servo_tc, 0.01f, 0.50f);
		}
	}

	if (_param_hn_servo_fb_tc != PARAM_INVALID) {
		float servo_feedback_tc = 0.f;

		if (param_get(_param_hn_servo_fb_tc, &servo_feedback_tc) == 0) {
			_hn_servo_feedback_time_constant_s = math::constrain(servo_feedback_tc, 0.01f, 0.50f);
		}
	}

	if (_param_hn_servo_rate != PARAM_INVALID) {
		float servo_rate = 0.f;

		if (param_get(_param_hn_servo_rate, &servo_rate) == 0) {
			_hn_servo_rate_limit_rad_s = math::constrain(servo_rate, 0.5f, 50.0f);
		}
	}

	if (_param_hn_servo_lead != PARAM_INVALID) {
		float servo_lead = 0.f;

		if (param_get(_param_hn_servo_lead, &servo_lead) == 0) {
			_hn_servo_lead_s = math::constrain(servo_lead, 0.0f, 0.50f);
		}
	}

	if (_param_hn_servo_lag_max != PARAM_INVALID) {
		float servo_lag_limit = 0.f;

		if (param_get(_param_hn_servo_lag_max, &servo_lag_limit) == 0) {
			_hn_servo_lag_limit_rad = math::constrain(servo_lag_limit, 0.0f, 1.57f);
		}
	}

	if (_param_hn_wrate_ff != PARAM_INVALID) {
		float wrench_rate_feedforward = 0.f;

		if (param_get(_param_hn_wrate_ff, &wrench_rate_feedforward) == 0) {
			_hn_wrench_rate_feedforward_scale = math::constrain(wrench_rate_feedforward, 0.0f, 1.0f);
		}
	}

	if (_param_hn_wrate_fb != PARAM_INVALID) {
		float wrench_rate_feedback = 0.f;

		if (param_get(_param_hn_wrate_fb, &wrench_rate_feedback) == 0) {
			_hn_wrench_rate_feedback_scale = math::constrain(wrench_rate_feedback, 0.0f, 2.0f);
		}
	}

	if (_param_hn_fthr_rate != PARAM_INVALID) {
		float front_thrust_rate = 0.f;

		if (param_get(_param_hn_fthr_rate, &front_thrust_rate) == 0) {
			_hn_front_thrust_rate_limit_n_s = math::constrain(front_thrust_rate, 10.f, 1000.f);
		}
	}

	if (_param_hn_tthr_rate != PARAM_INVALID) {
		float tail_thrust_rate = 0.f;

		if (param_get(_param_hn_tthr_rate, &tail_thrust_rate) == 0) {
			_hn_tail_thrust_rate_limit_n_s = math::constrain(tail_thrust_rate, 10.f, 1000.f);
		}
	}

	if (_param_hn_da_ff != PARAM_INVALID) {
		float diff_rate_feedforward = 0.f;

		if (param_get(_param_hn_da_ff, &diff_rate_feedforward) == 0) {
			_hn_diff_rate_feedforward_scale = math::constrain(diff_rate_feedforward, 0.0f, 1.5f);
		}
	}

	if (_param_hn_da_werr_fb != PARAM_INVALID) {
		float diff_wrench_error_feedback = 0.f;

		if (param_get(_param_hn_da_werr_fb, &diff_wrench_error_feedback) == 0) {
			_hn_diff_wrench_error_feedback_s = math::constrain(diff_wrench_error_feedback, 0.0f, 5.0f);
		}
	}

	if (_param_hn_da_wr_tc != PARAM_INVALID) {
		float diff_wrench_rate_tc = 0.f;

		if (param_get(_param_hn_da_wr_tc, &diff_wrench_rate_tc) == 0) {
			_hn_diff_wrench_rate_time_constant_s = math::constrain(diff_wrench_rate_tc, 0.0f, 0.20f);
		}
	}

	if (_param_hn_da_ar_tc != PARAM_INVALID) {
		float diff_actuator_rate_tc = 0.f;

		if (param_get(_param_hn_da_ar_tc, &diff_actuator_rate_tc) == 0) {
			_hn_diff_actuator_rate_time_constant_s = math::constrain(diff_actuator_rate_tc, 0.0f, 0.20f);
		}
	}

	if (_param_hn_da_tilt_w != PARAM_INVALID) {
		float diff_tilt_rate_weight = 0.f;

		if (param_get(_param_hn_da_tilt_w, &diff_tilt_rate_weight) == 0) {
			_hn_diff_tilt_rate_weight = math::constrain(diff_tilt_rate_weight, 0.05f, 20.0f);
		}
	}

	if (_param_hn_da_unw_f != PARAM_INVALID) {
		float diff_unwind_thrust_rate = 0.f;

		if (param_get(_param_hn_da_unw_f, &diff_unwind_thrust_rate) == 0) {
			_hn_diff_unwind_thrust_rate_n_s = math::constrain(diff_unwind_thrust_rate, 0.0f, 500.0f);
		}
	}

	if (_param_hn_da_unw_a != PARAM_INVALID) {
		float diff_unwind_tilt_rate = 0.f;

		if (param_get(_param_hn_da_unw_a, &diff_unwind_tilt_rate) == 0) {
			_hn_diff_unwind_tilt_rate_rad_s = math::constrain(diff_unwind_tilt_rate, 0.0f, 10.0f);
		}
	}

	if (_param_hn_yaw_alloc_sign != PARAM_INVALID) {
		float yaw_allocation_sign = 1.f;

		if (param_get(_param_hn_yaw_alloc_sign, &yaw_allocation_sign) == 0) {
			_hn_yaw_allocation_sign = (yaw_allocation_sign < 0.f) ? -1.f : 1.f;
		}
	}

	if (_param_hn_yaw_effectiveness_scale != PARAM_INVALID) {
		float yaw_effectiveness_scale = 1.f;

		if (param_get(_param_hn_yaw_effectiveness_scale, &yaw_effectiveness_scale) == 0) {
			_hn_yaw_effectiveness_scale = math::constrain(yaw_effectiveness_scale, 0.05f, 2.0f);
		}
	}
}

bool ActuatorEffectivenessHnuter::getEffectivenessMatrix(Configuration &configuration,
			EffectivenessUpdateReason external_update)
{
	if (!_collective_tilt_updated && external_update == EffectivenessUpdateReason::NO_EXTERNAL_UPDATE) {
		return false;
	}

	configuration.selected_matrix = 0;
	_mc_rotors.enableYawByDifferentialThrust(!_tilts.hasYawControl());
	_mc_rotors.enableThreeDimensionalThrust(true);

	const float collective_tilt_control_applied = (external_update == EffectivenessUpdateReason::CONFIGURATION_UPDATE) ?
			-1.f : _last_collective_tilt_control;
	_untiltable_motors = _mc_rotors.updateAxisFromTilts(_tilts, collective_tilt_control_applied)
			     << configuration.num_actuators[(int)ActuatorType::MOTORS];

	const bool mc_rotors_added_successfully = _mc_rotors.addActuators(configuration);
	_motors = _mc_rotors.getMotors();

	_first_tilt_idx = configuration.num_actuators_matrix[configuration.selected_matrix];
	_tilts.updateTorqueSign(_mc_rotors.geometry(), false);
	const bool tilts_added_successfully = _tilts.addActuators(configuration);

	configuration.effectiveness_matrices[0].setZero();

	_collective_tilt_updated = (external_update == EffectivenessUpdateReason::CONFIGURATION_UPDATE);

	return (mc_rotors_added_successfully && tilts_added_successfully);
}

void ActuatorEffectivenessHnuter::allocateAuxilaryControls(const float dt, int matrix_index, ActuatorVector &actuator_sp)
{
}

void ActuatorEffectivenessHnuter::resetPaperDifferentialAllocation()
{
	_paper_last_update = 0;
	_paper_debug_time = 0;
	_paper_actuator_command.setZero();
	_paper_actuator_rate.setZero();
	_paper_static_target.setZero();
	_paper_allocation_initialized = false;
	_paper_inverse_warned = false;
}

bool ActuatorEffectivenessHnuter::updatePaperDifferentialAllocation(
	hrt_abstime now, const matrix::Vector<float, 6> &desired_wrench,
	const matrix::Vector<float, 7> &static_target, ActuatorVector &actuator_sp)
{
	_hnuter_actuator_feedback_sub.update(&_hnuter_actuator_feedback);
	hnuter_wrench_rate_setpoint_s wrench_rate_setpoint{};
	const bool have_wrench_rate = _hnuter_wrench_rate_setpoint_sub.copy(&wrench_rate_setpoint)
				      && wrench_rate_setpoint.timestamp != 0
				      && now >= wrench_rate_setpoint.timestamp
				      && now - wrench_rate_setpoint.timestamp < 200000;
	bool feedback_fresh = _hnuter_actuator_feedback.rotor_valid_mask == 0x1f
			      && _hnuter_actuator_feedback.servo_valid_mask == 0x0f
			      && _hnuter_actuator_feedback.timestamp != 0
			      && now >= _hnuter_actuator_feedback.timestamp
			      && now - _hnuter_actuator_feedback.timestamp < 100000;

	for (int i = 0; i < hnuter::paper::kNumRotors && feedback_fresh; i++) {
		feedback_fresh = PX4_ISFINITE(_hnuter_actuator_feedback.rotor_velocity[i]);
	}

	for (int i = 0; i < hnuter::paper::kNumServos && feedback_fresh; i++) {
		feedback_fresh = PX4_ISFINITE(_hnuter_actuator_feedback.servo_position[i])
				 && PX4_ISFINITE(_hnuter_actuator_feedback.servo_velocity[i]);
	}

	if (!feedback_fresh || !have_wrench_rate) {
		resetPaperDifferentialAllocation();
		return false;
	}

	matrix::Vector<float, hnuter::paper::kNumActuators> measured_state{};

	for (int i = 0; i < 4; i++) {
		measured_state(i) = fabsf(_hnuter_actuator_feedback.rotor_velocity[i]);
	}

	measured_state(4) = _hnuter_actuator_feedback.rotor_velocity[4];

	for (int i = 0; i < hnuter::paper::kNumServos; i++) {
		measured_state(hnuter::paper::kNumRotors + i) = _hnuter_actuator_feedback.servo_position[i];
	}

	hnuter::paper::constrainActuatorState(measured_state);

	matrix::Vector<float, hnuter::paper::kNumActuators> target_state{};
	target_state(0) = sqrtf(math::max(0.5f * static_target(0), 0.f) / hnuter::paper::kMotorConstant);
	target_state(1) = target_state(0);
	target_state(2) = sqrtf(math::max(0.5f * static_target(1), 0.f) / hnuter::paper::kMotorConstant);
	target_state(3) = target_state(2);
	target_state(4) = signedThrustToRotorVelocity(static_target(2));
	target_state(5) = static_target(3);
	target_state(6) = static_target(4);
	target_state(7) = static_target(5);
	target_state(8) = static_target(6);
	hnuter::paper::constrainActuatorState(target_state);

	if (_paper_allocation_initialized) {
		target_state = _paper_static_target;

	} else {
		if (!refinePaperStaticTarget(target_state, desired_wrench, 8)) {
			resetPaperDifferentialAllocation();
			return false;
		}

		_paper_static_target = target_state;
	}

	const matrix::Vector<float, hnuter::paper::kNumActuators> startup_target_state = target_state;

	const int num_rotors = _mc_rotors.geometry().num_rotors;
	const int num_tilts = _tilts.count();

	if (num_rotors < hnuter::paper::kNumRotors || num_tilts < hnuter::paper::kNumServos) {
		resetPaperDifferentialAllocation();
		return false;
	}

	auto write_paper_actuator_setpoint = [&]() {
		for (int i = 0; i < 4; i++) {
			actuator_sp(i) = rotorVelocityToNormalizedControl(
					 _paper_actuator_command(i), _sim_min_velocity, _sim_max_velocity);
		}

		actuator_sp(4) = math::constrain(
					 _paper_actuator_command(4) / math::max(_sim_max_velocity, 1.f), -1.f, 1.f);

		for (int i = 0; i < hnuter::paper::kNumServos; i++) {
			actuator_sp(_first_tilt_idx + i) = math::constrain(
					_paper_actuator_command(hnuter::paper::kNumRotors + i)
					/ hnuter::paper::kMaxServoAngle, -1.f, 1.f);
		}
	};

	float allocation_dt = 0.f;

	if (_paper_last_update != 0 && now > _paper_last_update) {
		allocation_dt = math::constrain((now - _paper_last_update) * 1e-6f, 0.f, 0.05f);
	}

	float front_rotor_speed_sum = 0.f;

	for (int i = 0; i < 4; i++) {
		front_rotor_speed_sum += measured_state(i);
	}

	const float target_front_rotor_speed =
		0.25f * (startup_target_state(0) + startup_target_state(1)
			 + startup_target_state(2) + startup_target_state(3));
	const float spinup_threshold =
		math::max(_sim_min_velocity + 5.f, target_front_rotor_speed * 0.25f);

	if (!_paper_allocation_initialized) {
		_paper_actuator_command = measured_state;

		// Differential allocation is singular at zero rotor speed. Seed the
		// initial static command once, then use only rate integration.
		if (front_rotor_speed_sum < 4.f * spinup_threshold) {
			_paper_actuator_command = startup_target_state;
		}

		_paper_actuator_rate.setZero();
		_paper_allocation_initialized = true;
	}

	if (front_rotor_speed_sum < 4.f * spinup_threshold) {
		_paper_actuator_command = startup_target_state;
		_paper_actuator_rate.setZero();
		write_paper_actuator_setpoint();
		_paper_last_update = now;

		if (_hn_lqri_debug > 0 && now - _paper_debug_time > 500000) {
			matrix::Vector<float, hnuter::paper::kNumServos> command_servo{};

			for (int i = 0; i < hnuter::paper::kNumServos; i++) {
				command_servo(i) = _paper_actuator_command(hnuter::paper::kNumRotors + i);
			}

			const hnuter::paper::ModelState command_model = hnuter::paper::modelState(command_servo);
			const matrix::Vector<float, 6> command_wrench =
				hnuter::paper::actuatorStateToWrench(_paper_actuator_command, command_model);
			PX4_INFO("HN MODE5 spinup rotor fb %.1f %.1f %.1f %.1f | cmd %.1f %.1f %.1f %.1f | thr %.1f",
				 (double)measured_state(0), (double)measured_state(1),
				 (double)measured_state(2), (double)measured_state(3),
				 (double)_paper_actuator_command(0), (double)_paper_actuator_command(1),
				 (double)_paper_actuator_command(2), (double)_paper_actuator_command(3),
				 (double)spinup_threshold);
			PX4_INFO("HN MODE5 spinup tail %.1f servo %.2f %.2f %.2f %.2f | Wz %.2f/%.2f Tz %.2f/%.2f",
				 (double)_paper_actuator_command(4),
				 (double)_paper_actuator_command(5), (double)_paper_actuator_command(6),
				 (double)_paper_actuator_command(7), (double)_paper_actuator_command(8),
				 (double)desired_wrench(2), (double)command_wrench(2),
				 (double)desired_wrench(5), (double)command_wrench(5));
			_paper_debug_time = now;
		}

		return true;
	}

	matrix::Vector<float, 6> requested_wrench_rate{};
	requested_wrench_rate(0) = wrench_rate_setpoint.force_derivative[0];
	requested_wrench_rate(1) = -wrench_rate_setpoint.force_derivative[1];
	requested_wrench_rate(2) = -wrench_rate_setpoint.force_derivative[2];
	requested_wrench_rate(3) = wrench_rate_setpoint.torque_derivative[0];
	requested_wrench_rate(4) = -wrench_rate_setpoint.torque_derivative[1];
	requested_wrench_rate(5) = -_hn_yaw_allocation_sign * wrench_rate_setpoint.torque_derivative[2];

	const matrix::Matrix<float, 6, hnuter::paper::kNumActuators> jacobian =
		hnuter::paper::allocationJacobian(measured_state);
	matrix::Vector<float, 6> row_scale{};
	row_scale(0) = 200.f;
	row_scale(1) = 200.f;
	row_scale(2) = 200.f;
	row_scale(3) = 80.f;
	row_scale(4) = 80.f;
	row_scale(5) = 80.f;
	matrix::Matrix<float, 6, hnuter::paper::kNumActuators> scaled_jacobian{};
	matrix::Vector<float, 6> scaled_wrench_rate{};
	matrix::Vector<float, hnuter::paper::kNumActuators> rate_scale{};

	for (int i = 0; i < hnuter::paper::kNumRotors; i++) {
		rate_scale(i) = hnuter::paper::kMaxRotorAcceleration;
	}

	for (int i = hnuter::paper::kNumRotors; i < hnuter::paper::kNumActuators; i++) {
		rate_scale(i) = hnuter::paper::kMaxServoRate;
	}

	for (int row = 0; row < 6; row++) {
		scaled_wrench_rate(row) = requested_wrench_rate(row) / row_scale(row);

		for (int column = 0; column < hnuter::paper::kNumActuators; column++) {
			scaled_jacobian(row, column) =
				jacobian(row, column) * rate_scale(column) / row_scale(row);
		}
	}

	matrix::Vector<float, hnuter::paper::kNumActuators> optimal_rate{};

	for (int i = 0; i < hnuter::paper::kNumRotors; i++) {
		optimal_rate(i) = rateToward(target_state(i), measured_state(i),
					    hnuter::paper::kUnwindRotorAcceleration);
	}

	for (int i = hnuter::paper::kNumRotors; i < hnuter::paper::kNumActuators; i++) {
		optimal_rate(i) = rateToward(target_state(i), measured_state(i),
					    hnuter::paper::kUnwindServoRate);
	}

	hnuter::paper::constrainActuatorRate(optimal_rate);
	matrix::Vector<float, hnuter::paper::kNumActuators> normalized_optimal_rate{};

	for (int i = 0; i < hnuter::paper::kNumActuators; i++) {
		normalized_optimal_rate(i) = optimal_rate(i) / rate_scale(i);
	}

	const matrix::Vector<float, 6> residual =
		scaled_wrench_rate - scaled_jacobian * normalized_optimal_rate;
	matrix::Matrix<float, hnuter::paper::kNumActuators, 6> weighted_transpose{};

	for (int actuator = 0; actuator < hnuter::paper::kNumActuators; actuator++) {
		const float inverse_weight = (actuator < hnuter::paper::kNumRotors)
					     ? 1.f : 1.f / hnuter::paper::kAllocationServoWeight;

		for (int row = 0; row < 6; row++) {
			weighted_transpose(actuator, row) =
				inverse_weight * scaled_jacobian(row, actuator);
		}
	}

	matrix::Matrix<float, 6, 6> normal_matrix = scaled_jacobian * weighted_transpose;

	for (int row = 0; row < 6; row++) {
		normal_matrix(row, row) += 1e-6f;
	}

	matrix::Matrix<float, 6, 6> normal_inverse{};
	matrix::Vector<float, hnuter::paper::kNumActuators> rate_correction{};
	bool inverse_ok = geninv(normal_matrix, normal_inverse);

	if (inverse_ok) {
		rate_correction = weighted_transpose * normal_inverse * residual;

	} else {
		matrix::Matrix<float, hnuter::paper::kNumActuators, 6> direct_inverse{};
		inverse_ok = geninv(scaled_jacobian, direct_inverse);

		if (inverse_ok) {
			rate_correction = direct_inverse * residual;
		}
	}

	if (inverse_ok) {
		_paper_inverse_warned = false;
		const matrix::Vector<float, hnuter::paper::kNumActuators> normalized_rate =
			normalized_optimal_rate + rate_correction;

		for (int i = 0; i < hnuter::paper::kNumActuators; i++) {
			_paper_actuator_rate(i) = normalized_rate(i) * rate_scale(i);
		}

		hnuter::paper::constrainActuatorRate(_paper_actuator_rate);

		if (allocation_dt > 0.f) {
			// The differential model and Jacobian are evaluated at the measured
			// actuator state. Generate the next position command from that same
			// state so servo lag cannot accumulate in a separate command integrator.
			_paper_actuator_command = measured_state + _paper_actuator_rate * allocation_dt;
			hnuter::paper::constrainActuatorState(_paper_actuator_command);
		}

	} else {
		_paper_actuator_rate.setZero();

		if (!_paper_inverse_warned) {
			PX4_WARN("HNUTER mode 5 allocation singular, holding integrated command");
			_paper_inverse_warned = true;
		}
	}

	write_paper_actuator_setpoint();

	if (_hn_lqri_debug > 0 && now - _paper_debug_time > 1000000) {
		matrix::Vector<float, hnuter::paper::kNumServos> measured_servo{};

		for (int i = 0; i < hnuter::paper::kNumServos; i++) {
			measured_servo(i) = measured_state(hnuter::paper::kNumRotors + i);
		}

		const hnuter::paper::ModelState model = hnuter::paper::modelState(measured_servo);
		const matrix::Vector<float, 6> measured_wrench =
			hnuter::paper::actuatorStateToWrench(measured_state, model);
		const matrix::Vector<float, 6> allocated_wrench_rate = jacobian * _paper_actuator_rate;
		const matrix::Vector<float, 6> rate_error = requested_wrench_rate - allocated_wrench_rate;
		const float feedback_age_ms = (now - _hnuter_actuator_feedback.timestamp) * 1e-3f;
		const float wrench_rate_age_ms = (now - wrench_rate_setpoint.timestamp) * 1e-3f;

		PX4_INFO("HN MODE5 feedback rotor %.1f %.1f %.1f %.1f %.1f | age %.1fms",
			 (double)measured_state(0), (double)measured_state(1), (double)measured_state(2),
			 (double)measured_state(3), (double)measured_state(4), (double)feedback_age_ms);
		PX4_INFO("HN MODE5 command rotor %.1f %.1f %.1f %.1f %.1f",
			 (double)_paper_actuator_command(0), (double)_paper_actuator_command(1),
			 (double)_paper_actuator_command(2), (double)_paper_actuator_command(3),
			 (double)_paper_actuator_command(4));
		PX4_INFO("HN MODE5 servo measured %.3f %.3f %.3f %.3f | command %.3f %.3f %.3f %.3f",
			 (double)measured_state(5), (double)measured_state(6),
			 (double)measured_state(7), (double)measured_state(8),
			 (double)_paper_actuator_command(5), (double)_paper_actuator_command(6),
			 (double)_paper_actuator_command(7), (double)_paper_actuator_command(8));
		PX4_INFO("HN MODE5 rate rotor %.1f %.1f %.1f %.1f %.1f | servo %.2f %.2f %.2f %.2f",
			 (double)_paper_actuator_rate(0), (double)_paper_actuator_rate(1),
			 (double)_paper_actuator_rate(2), (double)_paper_actuator_rate(3),
			 (double)_paper_actuator_rate(4), (double)_paper_actuator_rate(5),
			 (double)_paper_actuator_rate(6), (double)_paper_actuator_rate(7),
			 (double)_paper_actuator_rate(8));
		PX4_INFO("HN MODE5 Wdot req %.2f %.2f %.2f %.2f %.2f %.2f | age %.1fms inv %d",
			 (double)requested_wrench_rate(0), (double)requested_wrench_rate(1),
			 (double)requested_wrench_rate(2), (double)requested_wrench_rate(3),
			 (double)requested_wrench_rate(4), (double)requested_wrench_rate(5),
			 (double)wrench_rate_age_ms, (int)inverse_ok);
		PX4_INFO("HN MODE5 Wdot err %.2f %.2f %.2f %.2f %.2f %.2f | Wz des/meas %.2f %.2f",
			 (double)rate_error(0), (double)rate_error(1), (double)rate_error(2),
			 (double)rate_error(3), (double)rate_error(4), (double)rate_error(5),
			 (double)desired_wrench(2), (double)measured_wrench(2));
		PX4_INFO("HN MODE5 W force des %.2f %.2f %.2f | meas %.2f %.2f %.2f",
			 (double)desired_wrench(0), (double)desired_wrench(1), (double)desired_wrench(2),
			 (double)measured_wrench(0), (double)measured_wrench(1), (double)measured_wrench(2));
		PX4_INFO("HN MODE5 W torque des %.2f %.2f %.2f | meas %.2f %.2f %.2f",
			 (double)desired_wrench(3), (double)desired_wrench(4), (double)desired_wrench(5),
			 (double)measured_wrench(3), (double)measured_wrench(4), (double)measured_wrench(5));
		_paper_debug_time = now;
	}

	_paper_last_update = now;
	return true;
}

void ActuatorEffectivenessHnuter::updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp,
			int matrix_index, ActuatorVector &actuator_sp, const ActuatorVector &actuator_min, const ActuatorVector &actuator_max)
{
	if (matrix_index != 0) {
		return;
	}

	vehicle_control_mode_s vehicle_control_mode{};

	if (_vehicle_control_mode_sub.update(&vehicle_control_mode)) {
		_armed = vehicle_control_mode.flag_armed;
		_offboard_enabled = vehicle_control_mode.flag_control_offboard_enabled;
	}

	const hrt_abstime now = hrt_absolute_time();

	if (_armed && !_prev_armed) {
		_armed_time = now;
	}

	_prev_armed = _armed;

	vehicle_land_detected_s land_detected{};

	if (_vehicle_land_detected_sub.update(&land_detected)) {
		_landed = land_detected.landed;
	}

	if (!_armed) {
		const int num_tilts = _tilts.count();

		const int num_rotors = _mc_rotors.geometry().num_rotors;

		for (int i = 0; i < num_rotors; i++) {
			actuator_sp(i) = 0.f;
		}

		if (num_tilts >= 4) {
			actuator_sp(_first_tilt_idx + 0) = 0.0f;
			actuator_sp(_first_tilt_idx + 1) = 0.0f;
			actuator_sp(_first_tilt_idx + 2) = 0.0f;
			actuator_sp(_first_tilt_idx + 3) = 0.0f;
		}

		_last_servo_update = 0;
		_last_servo_sp.setZero();
		_hnuter_servo_command_angle.setZero();
		_hnuter_servo_estimated_angle.setZero();
		_hnuter_servo_rate_command.setZero();
		_last_hnuter_servo_feedback_sample = 0;
		_hnuter_servo_delay_initialized = false;
		_hnuter_wrench_rate_mode_prev = false;
		_last_differential_update = 0;
		_differential_debug_time = 0;
		_prev_desired_wrench_time = 0;
		_differential_allocation_state.setZero();
		_prev_desired_wrench.setZero();
		_desired_wrench_rate_estimate.setZero();
		_hn_diff_wrench_rate_filt.setZero();
		_hn_diff_state_rate_filt.setZero();
		_differential_allocation_initialized = false;
		_hn_diff_wrench_rate_filter_initialized = false;
		_hn_diff_state_rate_filter_initialized = false;
		_differential_allocation_inverse_warned = false;
		resetPaperDifferentialAllocation();
		_armed_time = 0;
		_prev_armed = false;
		return;
	}

	updateParams();

	const float takeoff_tilt_suppress_time_s = 1.f;
	const float takeoff_xy_lock_time_s = 3.f;
	const float time_since_armed_s = (_armed_time != 0) ? math::constrain(((now - _armed_time) * 1e-6f), 0.f, 100.f) : 100.f;
	const bool takeoff_tilt_suppress_active = time_since_armed_s < takeoff_tilt_suppress_time_s;
	const bool takeoff_xy_lock_active = (time_since_armed_s >= takeoff_tilt_suppress_time_s)
					    && (time_since_armed_s < takeoff_xy_lock_time_s);

	const hnuter::ModelParams model = hnuter::modelParams();

	const float fx =  control_sp(3) * model.max_front_thrust;
	const float fy = -control_sp(4) * model.max_front_thrust;
	const float fz = -control_sp(5) * (model.mass * model.gravity * 2.0f);
	const float tx =  control_sp(0) * (model.max_front_thrust * model.l1);
	const float ty =  control_sp(1) * (model.max_tail_thrust * model.l2);
	const float tz = -_hn_yaw_allocation_sign * control_sp(2) * (model.max_front_thrust * model.l1);
	const float yaw_effective_arm = model.l1 * math::max(_hn_yaw_effectiveness_scale, 0.05f);

	float W[6] {fx, fy, fz, tx, ty, tz};

	if (takeoff_tilt_suppress_active) {
		W[0] = 0.f;
		W[1] = 0.f;
	}

	float u1 = W[0] / 2.0f - W[5] / (2.0f * yaw_effective_arm);
	float u4 = W[0] / 2.0f + W[5] / (2.0f * yaw_effective_arm);

	float Ty_parasitic = model.r_z * W[0] - model.r_x * W[2];
	float Ty_comp = W[4] - Ty_parasitic;
	float F3 = Ty_comp / (model.r_x + model.l2);

	float Fz_front = W[2] - F3;

	float Tx_parasitic = - model.r_z * W[1];
	float Tx_comp = W[3] - Tx_parasitic;

	float u2 = Fz_front / 2.0f + Tx_comp / (2.0f * model.l1);
	float u5 = Fz_front / 2.0f - Tx_comp / (2.0f * model.l1);

	float u3 = -W[1] / 2.0f;
	float u6 = -W[1] / 2.0f;

	float F1 = sqrtf(u1*u1 + u2*u2 + u3*u3);
	float F2 = sqrtf(u4*u4 + u5*u5 + u6*u6);

	const float eps = 1e-8f;
	float F1_safe = fmaxf(F1, eps);
	float F2_safe = fmaxf(F2, eps);

	float alpha1 = atan2f(u1, u2);
	float alpha2 = atan2f(u4, u5);
	float theta1 = asinf(math::constrain(u3 / F1_safe, -0.99f, 0.99f));
	float theta2 = asinf(math::constrain(u6 / F2_safe, -0.99f, 0.99f));

	F1 = math::constrain(F1, 0.0f, model.max_allocated_front_thrust);
	F2 = math::constrain(F2, 0.0f, model.max_allocated_front_thrust);
	F3 = math::constrain(F3, -model.max_allocated_tail_thrust, model.max_allocated_tail_thrust);

	float alpha_limit = math::radians(60.0f);
	float theta_limit = math::radians(45.0f);

	if (takeoff_tilt_suppress_active) {
		alpha_limit = math::radians(20.0f);
		theta_limit = math::radians(20.0f);

	} else if (takeoff_xy_lock_active) {
		alpha_limit = math::radians(30.0f);
		theta_limit = math::radians(30.0f);
	}

	alpha1 = math::constrain(alpha1, -alpha_limit, alpha_limit);
	alpha2 = math::constrain(alpha2, -alpha_limit, alpha_limit);
	theta1 = math::constrain(theta1, -theta_limit, theta_limit);
	theta2 = math::constrain(theta2, -theta_limit, theta_limit);

	matrix::Vector<float, 7> paper_static_target{};
	paper_static_target(0) = F2;
	paper_static_target(1) = F1;
	paper_static_target(2) = F3;
	paper_static_target(3) = alpha2;
	paper_static_target(4) = alpha1;
	paper_static_target(5) = theta2;
	paper_static_target(6) = theta1;
	const matrix::Vector<float, 6> paper_desired_wrench{W};

	if (_hn_ctrl_mode == 5) {
		if (updatePaperDifferentialAllocation(now, paper_desired_wrench, paper_static_target, actuator_sp)) {
			return;
		}

	} else if (_paper_allocation_initialized) {
		resetPaperDifferentialAllocation();
	}

	hnuter_wrench_rate_setpoint_s wrench_rate_sp{};
	const bool pure_wrench_rate_allocation_active = _hn_ctrl_mode == 4;
	const bool wrench_rate_allocation_active = _hn_ctrl_mode == 3 || pure_wrench_rate_allocation_active;
	bool have_wrench_rate_sp = false;

	if (wrench_rate_allocation_active && _hnuter_wrench_rate_setpoint_sub.copy(&wrench_rate_sp)) {
		have_wrench_rate_sp = (wrench_rate_sp.timestamp != 0)
				       && (now >= wrench_rate_sp.timestamp)
				       && (now - wrench_rate_sp.timestamp < 200000);
	}

	const bool differential_allocation_active = _hn_ctrl_mode == 2 || _hn_ctrl_mode == 3 || pure_wrench_rate_allocation_active;
	_hnuter_servo_feedback_sub.update(&_hnuter_servo_feedback);
	bool servo_feedback_fresh = wrench_rate_allocation_active
				    && _hnuter_servo_feedback.valid_mask == 0x0f
				    && _hnuter_servo_feedback.timestamp != 0
				    && now >= _hnuter_servo_feedback.timestamp
				    && now - _hnuter_servo_feedback.timestamp < 100000;

	for (int i = 0; i < 4 && servo_feedback_fresh; i++) {
		servo_feedback_fresh = PX4_ISFINITE(_hnuter_servo_feedback.position[i])
				       && PX4_ISFINITE(_hnuter_servo_feedback.velocity[i]);
	}

	const float servo_command_rate_limit_rad_s = wrench_rate_allocation_active ?
			_hn_servo_rate_limit_rad_s : model.servo_rate_limit_rad_s;
	hnuter::ModelParams actuator_rate_model = model;

	if (wrench_rate_allocation_active) {
		actuator_rate_model.front_thrust_rate_limit_n_s = _hn_front_thrust_rate_limit_n_s;
		actuator_rate_model.tail_thrust_rate_limit_n_s = _hn_tail_thrust_rate_limit_n_s;
		actuator_rate_model.servo_rate_limit_rad_s = servo_command_rate_limit_rad_s;
	}

	if (!wrench_rate_allocation_active && _hnuter_wrench_rate_mode_prev) {
		_hnuter_servo_command_angle.setZero();
		_hnuter_servo_estimated_angle.setZero();
		_hnuter_servo_rate_command.setZero();
		_last_hnuter_servo_feedback_sample = 0;
		_hnuter_servo_delay_initialized = false;
		_hn_diff_wrench_rate_filt.setZero();
		_hn_diff_state_rate_filt.setZero();
		_hn_diff_wrench_rate_filter_initialized = false;
		_hn_diff_state_rate_filter_initialized = false;
	}

	_hnuter_wrench_rate_mode_prev = wrench_rate_allocation_active;

	if (differential_allocation_active) {
		matrix::Vector<float, 7> actuator_target{};
		actuator_target(0) = F2;
		actuator_target(1) = F1;
		actuator_target(2) = F3;
		actuator_target(3) = alpha2;
		actuator_target(4) = alpha1;
		actuator_target(5) = theta2;
		actuator_target(6) = theta1;

		const matrix::Vector<float, 6> desired_wrench{W};
		matrix::Vector<float, 6> current_wrench{};
		matrix::Vector<float, 6> wrench_error{};
		bool inverse_ok = true;
		float differential_dt = 0.f;
		bool using_wrench_rate_allocation = false;
		matrix::Vector<float, 6> commanded_wrench_rate{};
		matrix::Vector<float, 7> allocated_state_rate{};
		matrix::Vector<float, 7> allocation_reference_state{};

		if (_last_differential_update != 0) {
			differential_dt = math::constrain((now - _last_differential_update) / 1e6f, 0.f, 0.2f);
		}

		if (_prev_desired_wrench_time != 0 && now > _prev_desired_wrench_time) {
			const float desired_wrench_dt = math::constrain((now - _prev_desired_wrench_time) * 1e-6f, 1e-4f, 0.2f);
			_desired_wrench_rate_estimate = (desired_wrench - _prev_desired_wrench) / desired_wrench_dt;

		} else {
			_desired_wrench_rate_estimate.setZero();
		}

		_prev_desired_wrench = desired_wrench;
		_prev_desired_wrench_time = now;

		if (wrench_rate_allocation_active) {
			if (!_hnuter_servo_delay_initialized || !_differential_allocation_initialized || differential_dt <= 0.f) {
				_hnuter_servo_command_angle(0) = actuator_target(3);
				_hnuter_servo_command_angle(1) = actuator_target(4);
				_hnuter_servo_command_angle(2) = actuator_target(5);
				_hnuter_servo_command_angle(3) = actuator_target(6);

				if (servo_feedback_fresh) {
					for (int i = 0; i < 4; i++) {
						_hnuter_servo_estimated_angle(i) = _hnuter_servo_feedback.position[i];
					}

					_last_hnuter_servo_feedback_sample = _hnuter_servo_feedback.timestamp_sample;

				} else {
					_hnuter_servo_estimated_angle = _hnuter_servo_command_angle;
				}
				_hnuter_servo_rate_command.setZero();
				_hn_diff_wrench_rate_filt.setZero();
				_hn_diff_state_rate_filt.setZero();
				_hn_diff_wrench_rate_filter_initialized = false;
				_hn_diff_state_rate_filter_initialized = false;
				_hnuter_servo_delay_initialized = true;

			} else {
				const float servo_alpha = 1.f - expf(-differential_dt / _hn_servo_time_constant_s);

				for (int i = 0; i < 4; i++) {
					const float first_order_estimate = _hnuter_servo_estimated_angle(i)
						+ (_hnuter_servo_command_angle(i) - _hnuter_servo_estimated_angle(i)) * servo_alpha;
					_hnuter_servo_estimated_angle(i) = slewToward(_hnuter_servo_estimated_angle(i),
									       first_order_estimate,
									       _hn_servo_rate_limit_rad_s,
									       differential_dt);
				}

				const hrt_abstime feedback_sample = _hnuter_servo_feedback.timestamp_sample;

				if (servo_feedback_fresh && feedback_sample != 0
				    && feedback_sample != _last_hnuter_servo_feedback_sample) {
					float feedback_dt = differential_dt;

					if (_last_hnuter_servo_feedback_sample != 0
					    && feedback_sample > _last_hnuter_servo_feedback_sample) {
						feedback_dt = math::constrain((feedback_sample - _last_hnuter_servo_feedback_sample) * 1e-6f,
									      1e-4f, 0.1f);
					}

					const float feedback_alpha = 1.f - expf(-feedback_dt / _hn_servo_feedback_time_constant_s);

					for (int i = 0; i < 4; i++) {
						_hnuter_servo_estimated_angle(i) +=
							(_hnuter_servo_feedback.position[i] - _hnuter_servo_estimated_angle(i)) * feedback_alpha;
					}

					_last_hnuter_servo_feedback_sample = feedback_sample;
				}
			}
		}

		if (!_differential_allocation_initialized || differential_dt <= 0.f) {
			_differential_allocation_state = actuator_target;
			_differential_allocation_initialized = true;
			current_wrench = actuatorStateToWrench(_differential_allocation_state, model, _hn_yaw_effectiveness_scale);
			wrench_error = desired_wrench - current_wrench;

		} else {
			allocation_reference_state = _differential_allocation_state;

			if (wrench_rate_allocation_active && _hnuter_servo_delay_initialized) {
				allocation_reference_state(3) = _hnuter_servo_estimated_angle(0);
				allocation_reference_state(4) = _hnuter_servo_estimated_angle(1);
				allocation_reference_state(5) = _hnuter_servo_estimated_angle(2);
				allocation_reference_state(6) = _hnuter_servo_estimated_angle(3);
			}

			current_wrench = actuatorStateToWrench(allocation_reference_state, model, _hn_yaw_effectiveness_scale);
			wrench_error = desired_wrench - current_wrench;
			const matrix::Matrix<float, 6, 7> jacobian =
				numericalAllocationJacobian(allocation_reference_state, model, alpha_limit, theta_limit,
							    _hn_yaw_effectiveness_scale);

			matrix::Vector<float, 6> wrench_scale{};
			wrench_scale(0) = model.max_front_thrust;
			wrench_scale(1) = model.max_front_thrust;
			wrench_scale(2) = model.mass * model.gravity * 2.f;
			wrench_scale(3) = model.max_front_thrust * model.l1;
			wrench_scale(4) = model.max_tail_thrust * model.l2;
			wrench_scale(5) = model.max_front_thrust * yaw_effective_arm;

			matrix::Matrix<float, 13, 7> augmented{};
			matrix::Vector<float, 13> augmented_error{};
			matrix::Vector<float, 13> rate_augmented_error{};

			if (wrench_rate_allocation_active && have_wrench_rate_sp) {
				using_wrench_rate_allocation = true;

				// Convert body-frame FRD derivatives into the allocator's internal W convention below:
				// W = [fx, -fy, -fz, tx, -ty, -tz].
				commanded_wrench_rate(0) = wrench_rate_sp.force_derivative[0];
				commanded_wrench_rate(1) = -wrench_rate_sp.force_derivative[1];
				commanded_wrench_rate(2) = -wrench_rate_sp.force_derivative[2];
				commanded_wrench_rate(3) = wrench_rate_sp.torque_derivative[0];
				commanded_wrench_rate(4) = -wrench_rate_sp.torque_derivative[1];
				commanded_wrench_rate(5) = -_hn_yaw_allocation_sign * wrench_rate_sp.torque_derivative[2];

				for (int row = 0; row < 6; row++) {
					const float max_wrench_rate = math::max(wrench_scale(row) * 2.f, 1.f);
					commanded_wrench_rate(row) = math::constrain(commanded_wrench_rate(row),
									  -max_wrench_rate, max_wrench_rate);
				}
			}

			for (int row = 0; row < 6; row++) {
				const float scale = math::max(wrench_scale(row), 1.f);
				augmented_error(row) = wrench_error(row) / scale;
				rate_augmented_error(row) = commanded_wrench_rate(row) / scale;

				for (int col = 0; col < 7; col++) {
					augmented(row, col) = jacobian(row, col) / scale;
				}
			}

			const float damping = math::max(model.differential_allocation_damping, 0.f);

			for (int i = 0; i < 7; i++) {
				augmented(i + 6, i) = damping;
				augmented_error(i + 6) = damping * (actuator_target(i) - _differential_allocation_state(i));
			}

			matrix::Vector<float, 7> proposed_state = actuator_target;

			if (pure_wrench_rate_allocation_active) {
				proposed_state = _differential_allocation_state;

				for (int row = 0; row < 6; row++) {
					const float max_wrench_rate = math::max(wrench_scale(row) * 4.f, 1.f);
					commanded_wrench_rate(row) =
						math::constrain(commanded_wrench_rate(row) * _hn_diff_rate_feedforward_scale
								+ wrench_error(row) * _hn_diff_wrench_error_feedback_s,
								-max_wrench_rate, max_wrench_rate);
				}

				if (_hn_diff_wrench_rate_time_constant_s > 1e-4f && differential_dt > 1e-4f) {
					const float filter_alpha = differential_dt / (_hn_diff_wrench_rate_time_constant_s + differential_dt);

					if (!_hn_diff_wrench_rate_filter_initialized) {
						_hn_diff_wrench_rate_filt = commanded_wrench_rate;
						_hn_diff_wrench_rate_filter_initialized = true;

					} else {
						_hn_diff_wrench_rate_filt += (commanded_wrench_rate - _hn_diff_wrench_rate_filt) * filter_alpha;
					}

					commanded_wrench_rate = _hn_diff_wrench_rate_filt;

				} else {
					_hn_diff_wrench_rate_filt = commanded_wrench_rate;
					_hn_diff_wrench_rate_filter_initialized = true;
				}

				matrix::Vector<float, 7> state_rate_star{};
				state_rate_star(0) = signedUnwindRate(actuator_target(0), _differential_allocation_state(0),
						       _hn_diff_unwind_thrust_rate_n_s);
				state_rate_star(1) = signedUnwindRate(actuator_target(1), _differential_allocation_state(1),
						       _hn_diff_unwind_thrust_rate_n_s);
				state_rate_star(2) = signedUnwindRate(actuator_target(2), _differential_allocation_state(2),
						       math::min(_hn_diff_unwind_thrust_rate_n_s, _hn_tail_thrust_rate_limit_n_s));

				for (int i = 3; i < 7; i++) {
					state_rate_star(i) = signedUnwindRate(actuator_target(i), allocation_reference_state(i),
									      _hn_diff_unwind_tilt_rate_rad_s);
				}

				constrainDifferentialAllocationStateRate(state_rate_star, actuator_rate_model);

				matrix::Vector<float, 7> state_rate_scale{};
				state_rate_scale(0) = math::max(actuator_rate_model.front_thrust_rate_limit_n_s, 1.f);
				state_rate_scale(1) = math::max(actuator_rate_model.front_thrust_rate_limit_n_s, 1.f);
				state_rate_scale(2) = math::max(actuator_rate_model.tail_thrust_rate_limit_n_s, 1.f);

				for (int i = 3; i < 7; i++) {
					state_rate_scale(i) = math::max(actuator_rate_model.servo_rate_limit_rad_s
									/ math::max(_hn_diff_tilt_rate_weight, 0.05f), 0.05f);
				}

				const matrix::Vector<float, 6> star_wrench_rate = jacobian * state_rate_star;
				matrix::Matrix<float, 6, 7> weighted_jacobian{};
				matrix::Vector<float, 6> weighted_rate_error{};

				for (int row = 0; row < 6; row++) {
					const float scale = math::max(wrench_scale(row), 1.f);
					weighted_rate_error(row) = (commanded_wrench_rate(row) - star_wrench_rate(row)) / scale;

					for (int col = 0; col < 7; col++) {
						weighted_jacobian(row, col) = jacobian(row, col) * state_rate_scale(col) / scale;
					}
				}

				matrix::Matrix<float, 7, 6> weighted_inverse{};
				inverse_ok = geninv(weighted_jacobian, weighted_inverse);

				if (inverse_ok) {
					_differential_allocation_inverse_warned = false;
					const matrix::Vector<float, 7> normalized_rate_correction = weighted_inverse * weighted_rate_error;
					allocated_state_rate = state_rate_star;

					for (int i = 0; i < 7; i++) {
						allocated_state_rate(i) += state_rate_scale(i) * normalized_rate_correction(i);
					}

					constrainDifferentialAllocationStateRate(allocated_state_rate, actuator_rate_model);

					if (_hn_diff_actuator_rate_time_constant_s > 1e-4f && differential_dt > 1e-4f) {
						const float filter_alpha =
							differential_dt / (_hn_diff_actuator_rate_time_constant_s + differential_dt);

						if (!_hn_diff_state_rate_filter_initialized) {
							_hn_diff_state_rate_filt = allocated_state_rate;
							_hn_diff_state_rate_filter_initialized = true;

						} else {
							_hn_diff_state_rate_filt +=
								(allocated_state_rate - _hn_diff_state_rate_filt) * filter_alpha;
						}

						allocated_state_rate = _hn_diff_state_rate_filt;
						constrainDifferentialAllocationStateRate(allocated_state_rate, actuator_rate_model);

					} else {
						_hn_diff_state_rate_filt = allocated_state_rate;
						_hn_diff_state_rate_filter_initialized = true;
					}

					for (int i = 0; i < 3; i++) {
						proposed_state(i) += allocated_state_rate(i) * differential_dt;
					}

					for (int i = 3; i < 7; i++) {
						proposed_state(i) = _hnuter_servo_estimated_angle(i - 3)
								  + allocated_state_rate(i) * _hn_servo_time_constant_s;
					}

					using_wrench_rate_allocation = have_wrench_rate_sp;
					_hnuter_servo_rate_command(0) = allocated_state_rate(3);
					_hnuter_servo_rate_command(1) = allocated_state_rate(4);
					_hnuter_servo_rate_command(2) = allocated_state_rate(5);
					_hnuter_servo_rate_command(3) = allocated_state_rate(6);

				} else {
					_hnuter_servo_rate_command.setZero();
					_hn_diff_state_rate_filter_initialized = false;
				}

			} else {
				_hn_diff_wrench_rate_filter_initialized = false;
				_hn_diff_state_rate_filter_initialized = false;
				matrix::Matrix<float, 7, 13> augmented_inverse{};
				inverse_ok = geninv(augmented, augmented_inverse);

				if (inverse_ok) {
					_differential_allocation_inverse_warned = false;
					const matrix::Vector<float, 7> allocation_solution = augmented_inverse * augmented_error;
					const float correction_gain = wrench_rate_allocation_active ?
								      _hn_wrench_rate_feedback_scale :
								      math::constrain(model.differential_allocation_gain, 0.f, 2.f);
					const matrix::Vector<float, 7> delta_state =
						allocation_solution * correction_gain;
					proposed_state = _differential_allocation_state + delta_state;

					if (using_wrench_rate_allocation) {
						allocated_state_rate = (augmented_inverse * rate_augmented_error) * _hn_wrench_rate_feedforward_scale;

						constrainDifferentialAllocationStateRate(allocated_state_rate, actuator_rate_model);

						for (int i = 0; i < 3; i++) {
							proposed_state(i) += allocated_state_rate(i) * differential_dt;
						}

						for (int i = 3; i < 7; i++) {
							proposed_state(i) += allocated_state_rate(i) * _hn_servo_lead_s;
						}

						_hnuter_servo_rate_command(0) = allocated_state_rate(3);
						_hnuter_servo_rate_command(1) = allocated_state_rate(4);
						_hnuter_servo_rate_command(2) = allocated_state_rate(5);
						_hnuter_servo_rate_command(3) = allocated_state_rate(6);

					} else {
						_hnuter_servo_rate_command.setZero();
					}

				} else {
					_hnuter_servo_rate_command.setZero();
				}
			}

			if (!inverse_ok && !_differential_allocation_inverse_warned) {
				PX4_WARN("HNUTER differential allocation inverse failed, holding integrated state");
				_differential_allocation_inverse_warned = true;
			}

			if (!inverse_ok) {
				_hnuter_servo_rate_command.setZero();
				_hn_diff_state_rate_filter_initialized = false;
			}

			constrainDifferentialAllocationState(proposed_state, model, alpha_limit, theta_limit);

			if (wrench_rate_allocation_active && _hnuter_servo_delay_initialized) {
				const float servo_command_lead_limit = pure_wrench_rate_allocation_active ?
						math::max(_hn_servo_time_constant_s * _hn_servo_rate_limit_rad_s, 0.01f) :
						_hn_servo_lag_limit_rad;

				for (int i = 3; i < 7; i++) {
					const float estimated_servo_angle = _hnuter_servo_estimated_angle(i - 3);
					proposed_state(i) = math::constrain(proposed_state(i),
									    estimated_servo_angle - servo_command_lead_limit,
									    estimated_servo_angle + servo_command_lead_limit);
				}
			}

			_differential_allocation_state(0) = slewToward(_differential_allocation_state(0), proposed_state(0),
							  actuator_rate_model.front_thrust_rate_limit_n_s, differential_dt);
			_differential_allocation_state(1) = slewToward(_differential_allocation_state(1), proposed_state(1),
							  actuator_rate_model.front_thrust_rate_limit_n_s, differential_dt);
			_differential_allocation_state(2) = slewToward(_differential_allocation_state(2), proposed_state(2),
							  actuator_rate_model.tail_thrust_rate_limit_n_s, differential_dt);

			for (int i = 3; i < 7; i++) {
				if (pure_wrench_rate_allocation_active) {
					_differential_allocation_state(i) = proposed_state(i);

				} else {
					_differential_allocation_state(i) = slewToward(_differential_allocation_state(i), proposed_state(i),
										      actuator_rate_model.servo_rate_limit_rad_s, differential_dt);
				}
			}

			constrainDifferentialAllocationState(_differential_allocation_state, model, alpha_limit, theta_limit);
		}

		_last_differential_update = now;

		if (_hn_lqri_debug > 0 && now - _differential_debug_time > 1000000) {
			matrix::Vector<float, 7> debug_output_state = _differential_allocation_state;

			if (wrench_rate_allocation_active && _hnuter_servo_delay_initialized) {
				debug_output_state(3) = _hnuter_servo_estimated_angle(0);
				debug_output_state(4) = _hnuter_servo_estimated_angle(1);
				debug_output_state(5) = _hnuter_servo_estimated_angle(2);
				debug_output_state(6) = _hnuter_servo_estimated_angle(3);
			}

			const matrix::Vector<float, 6> output_wrench =
				actuatorStateToWrench(debug_output_state, model, _hn_yaw_effectiveness_scale);
			const matrix::Vector<float, 6> output_error = desired_wrench - output_wrench;

			PX4_INFO("HN DIFF force des/out/err x %.2f %.2f %.2f | y %.2f %.2f %.2f | z %.2f %.2f %.2f",
				 (double)desired_wrench(0), (double)output_wrench(0), (double)output_error(0),
				 (double)desired_wrench(1), (double)output_wrench(1), (double)output_error(1),
				 (double)desired_wrench(2), (double)output_wrench(2), (double)output_error(2));
			PX4_INFO("HN DIFF torque des/out/err x %.2f %.2f %.2f | y %.2f %.2f %.2f | z %.2f %.2f %.2f | inv %d",
				 (double)desired_wrench(3), (double)output_wrench(3), (double)output_error(3),
				 (double)desired_wrench(4), (double)output_wrench(4), (double)output_error(4),
				 (double)desired_wrench(5), (double)output_wrench(5), (double)output_error(5), (int)inverse_ok);
			PX4_INFO("HN YAW body tau des/out/err %.3f %.3f %.3f | sign %.0f eff %.2f",
				 (double)(-_hn_yaw_allocation_sign * desired_wrench(5)),
				 (double)(-_hn_yaw_allocation_sign * output_wrench(5)),
				 (double)(-_hn_yaw_allocation_sign * output_error(5)),
				 (double)_hn_yaw_allocation_sign,
				 (double)_hn_yaw_effectiveness_scale);
			PX4_INFO("HN DIFF state F2/F1/F3 %.2f %.2f %.2f | a2/a1 %.2f %.2f | t2/t1 %.2f %.2f",
				 (double)_differential_allocation_state(0), (double)_differential_allocation_state(1),
				 (double)_differential_allocation_state(2), (double)_differential_allocation_state(3),
				 (double)_differential_allocation_state(4), (double)_differential_allocation_state(5),
				 (double)_differential_allocation_state(6));

			if (wrench_rate_allocation_active) {
				const float wrench_rate_age_ms = have_wrench_rate_sp ? (now - wrench_rate_sp.timestamp) * 1e-3f : -1.f;
				const float servo_feedback_age_ms = servo_feedback_fresh ?
						(now - _hnuter_servo_feedback.timestamp) * 1e-3f : -1.f;
				PX4_INFO("HN RATE Wdot f %.2f %.2f %.2f | t %.2f %.2f %.2f | fresh %d age %.1fms",
					 (double)commanded_wrench_rate(0), (double)commanded_wrench_rate(1), (double)commanded_wrench_rate(2),
					 (double)commanded_wrench_rate(3), (double)commanded_wrench_rate(4), (double)commanded_wrench_rate(5),
					 (int)have_wrench_rate_sp, (double)wrench_rate_age_ms);
				PX4_INFO("HN RATE desired dWdt f %.2f %.2f %.2f | t %.2f %.2f %.2f",
					 (double)_desired_wrench_rate_estimate(0), (double)_desired_wrench_rate_estimate(1),
					 (double)_desired_wrench_rate_estimate(2), (double)_desired_wrench_rate_estimate(3),
					 (double)_desired_wrench_rate_estimate(4), (double)_desired_wrench_rate_estimate(5));
				PX4_INFO("HN RATE actuator F2/F1/F3 %.1f %.1f %.1f | a2/a1 %.2f %.2f | t2/t1 %.2f %.2f | alloc %d",
					 (double)allocated_state_rate(0), (double)allocated_state_rate(1), (double)allocated_state_rate(2),
					 (double)allocated_state_rate(3), (double)allocated_state_rate(4),
					 (double)allocated_state_rate(5), (double)allocated_state_rate(6),
					 (int)using_wrench_rate_allocation);
				PX4_INFO("HN SERVO cmd/est/err a2 %.2f %.2f %.2f | a1 %.2f %.2f %.2f",
					 (double)_hnuter_servo_command_angle(0), (double)_hnuter_servo_estimated_angle(0),
					 (double)(_hnuter_servo_command_angle(0) - _hnuter_servo_estimated_angle(0)),
					 (double)_hnuter_servo_command_angle(1), (double)_hnuter_servo_estimated_angle(1),
					 (double)(_hnuter_servo_command_angle(1) - _hnuter_servo_estimated_angle(1)));
				PX4_INFO("HN SERVO cmd/est/err t2 %.2f %.2f %.2f | t1 %.2f %.2f %.2f",
					 (double)_hnuter_servo_command_angle(2), (double)_hnuter_servo_estimated_angle(2),
					 (double)(_hnuter_servo_command_angle(2) - _hnuter_servo_estimated_angle(2)),
					 (double)_hnuter_servo_command_angle(3), (double)_hnuter_servo_estimated_angle(3),
					 (double)(_hnuter_servo_command_angle(3) - _hnuter_servo_estimated_angle(3)));
				PX4_INFO("HN SERVO rate a2/a1/t2/t1 %.2f %.2f %.2f %.2f | mode %d tc %.2f lead %.2f lag %.2f ff %.2f fb %.2f",
					 (double)_hnuter_servo_rate_command(0), (double)_hnuter_servo_rate_command(1),
					 (double)_hnuter_servo_rate_command(2), (double)_hnuter_servo_rate_command(3),
					 pure_wrench_rate_allocation_active ? 4 : 3,
					 (double)_hn_servo_time_constant_s, (double)_hn_servo_lead_s,
					 (double)_hn_servo_lag_limit_rad,
					 (double)_hn_wrench_rate_feedforward_scale,
					 (double)_hn_wrench_rate_feedback_scale);
				PX4_INFO("HN SERVO feedback observer %s age %.1fms tc %.2f pos %.2f %.2f %.2f %.2f",
					 servo_feedback_fresh ? "measured" : "missing", (double)servo_feedback_age_ms,
					 (double)_hn_servo_feedback_time_constant_s,
					 (double)_hnuter_servo_feedback.position[0], (double)_hnuter_servo_feedback.position[1],
					 (double)_hnuter_servo_feedback.position[2], (double)_hnuter_servo_feedback.position[3]);
				PX4_INFO("HN SERVO feedback velocity %.2f %.2f %.2f %.2f",
					 (double)_hnuter_servo_feedback.velocity[0], (double)_hnuter_servo_feedback.velocity[1],
					 (double)_hnuter_servo_feedback.velocity[2], (double)_hnuter_servo_feedback.velocity[3]);
				PX4_INFO("HN MODE4 params ff %.2f werr %.2f wr_tc %.2f ar_tc %.2f tilt_w %.2f unw_f %.1f unw_a %.2f",
					 (double)_hn_diff_rate_feedforward_scale,
					 (double)_hn_diff_wrench_error_feedback_s,
					 (double)_hn_diff_wrench_rate_time_constant_s,
					 (double)_hn_diff_actuator_rate_time_constant_s,
					 (double)_hn_diff_tilt_rate_weight,
					 (double)_hn_diff_unwind_thrust_rate_n_s,
					 (double)_hn_diff_unwind_tilt_rate_rad_s);
				PX4_INFO("HN RATE limits front %.1f tail %.1f servo %.1f",
					 (double)actuator_rate_model.front_thrust_rate_limit_n_s,
					 (double)actuator_rate_model.tail_thrust_rate_limit_n_s,
					 (double)actuator_rate_model.servo_rate_limit_rad_s);
			}

			_differential_debug_time = now;
		}

		F2 = _differential_allocation_state(0);
		F1 = _differential_allocation_state(1);
		F3 = _differential_allocation_state(2);
		alpha2 = _differential_allocation_state(3);
		alpha1 = _differential_allocation_state(4);
		theta2 = _differential_allocation_state(5);
		theta1 = _differential_allocation_state(6);

	} else {
		_last_differential_update = 0;
		_differential_allocation_state.setZero();
		_prev_desired_wrench_time = 0;
		_prev_desired_wrench.setZero();
		_desired_wrench_rate_estimate.setZero();
		_differential_allocation_initialized = false;
		_hnuter_servo_command_angle.setZero();
		_hnuter_servo_estimated_angle.setZero();
		_hnuter_servo_rate_command.setZero();
		_last_hnuter_servo_feedback_sample = 0;
		_hnuter_servo_delay_initialized = false;
		_hnuter_wrench_rate_mode_prev = false;
	}

	const int num_rotors = _mc_rotors.geometry().num_rotors;
	const int num_tilts = _tilts.count();

	if (num_rotors >= 4) {
		const float right_single = 0.5f * F2;
		const float left_single = 0.5f * F1;

		const float norm_right = thrustToNormalizedMotorControl(right_single, _motor_constant, _sim_min_velocity, _sim_max_velocity);
		const float norm_left = thrustToNormalizedMotorControl(left_single, _motor_constant, _sim_min_velocity, _sim_max_velocity);
		const float norm_tail = thrustToNormalizedBidirectionalMotorControl(F3, _motor_constant, _sim_max_velocity);

		actuator_sp(0) = norm_right;
		actuator_sp(1) = norm_right;
		actuator_sp(2) = norm_left;
		actuator_sp(3) = norm_left;

		if (num_rotors >= 5) {
			actuator_sp(4) = norm_tail;
		}
	}

	const float angle_max = model.max_tilt_angle_rad;
	float dt = 0.f;

	if (_last_servo_update != 0) {
		dt = math::constrain((now - _last_servo_update) / 1e6f, 0.f, 0.2f);
	}

	if (num_tilts >= 4) {
		matrix::Vector<float, 4> servo_sp;
		servo_sp(0) = math::constrain(alpha2 / angle_max, -1.0f, 1.0f);
		servo_sp(1) = math::constrain(alpha1 / angle_max, -1.0f, 1.0f);
		servo_sp(2) = math::constrain(theta2 / angle_max, -1.0f, 1.0f);
		servo_sp(3) = math::constrain(theta1 / angle_max, -1.0f, 1.0f);

		if (!pure_wrench_rate_allocation_active && _last_servo_update != 0 && dt > 0.f) {
			const float max_delta = (servo_command_rate_limit_rad_s * dt) / angle_max;

			for (int i = 0; i < 4; i++) {
				servo_sp(i) = math::constrain(servo_sp(i), _last_servo_sp(i) - max_delta, _last_servo_sp(i) + max_delta);
			}
		}

		actuator_sp(_first_tilt_idx + 0) = servo_sp(0);
		actuator_sp(_first_tilt_idx + 1) = servo_sp(1);
		actuator_sp(_first_tilt_idx + 2) = servo_sp(2);
		actuator_sp(_first_tilt_idx + 3) = servo_sp(3);

		_last_servo_sp = servo_sp;
		_last_servo_update = now;

		if (wrench_rate_allocation_active) {
			for (int i = 0; i < 4; i++) {
				_hnuter_servo_command_angle(i) = servo_sp(i) * angle_max;
			}
		}
	}
}

void ActuatorEffectivenessHnuter::setFlightPhase(const FlightPhase &flight_phase)
{
	if (_flight_phase == flight_phase) {
		return;
	}

	ActuatorEffectiveness::setFlightPhase(flight_phase);
	_stopped_motors_mask = 0;
}

const char *ActuatorEffectivenessHnuter::name() const
{
	return "Hnuter Tiltrotor";
}

void ActuatorEffectivenessHnuter::getDesiredAllocationMethod(AllocationMethod allocation_method_out[MAX_NUM_MATRICES]) const
{
	for (int i = 0; i < MAX_NUM_MATRICES; i++) {
		allocation_method_out[i] = AllocationMethod::NONE;
	}

	allocation_method_out[0] = AllocationMethod::SEQUENTIAL_DESATURATION;
}

void ActuatorEffectivenessHnuter::getNormalizeRPY(bool normalize[MAX_NUM_MATRICES]) const
{
	for (int i = 0; i < MAX_NUM_MATRICES; i++) {
		normalize[i] = false;
	}

	normalize[0] = true;
}

void ActuatorEffectivenessHnuter::getUnallocatedControl(int matrix_index, control_allocator_status_s &status)
{
	if (matrix_index != 0) {
		return;
	}

	status.unallocated_torque[0] = 0.f;
	status.unallocated_torque[1] = 0.f;
	status.unallocated_torque[2] = 0.f;
	status.unallocated_thrust[0] = 0.f;
	status.unallocated_thrust[1] = 0.f;
	status.unallocated_thrust[2] = 0.f;
}
